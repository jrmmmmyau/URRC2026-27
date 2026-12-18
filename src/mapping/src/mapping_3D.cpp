#include "mapping/mapping_3D.hpp"
#include "visualization_msgs/msg/marker.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <stdexcept>

#include "cv_bridge/cv_bridge.hpp"
#include "opencv2/core.hpp"
#include "rclcpp/qos.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace mapping {

Mapping::Mapping()
: Node("mapping_3D"),
  fx_(0.0),
  fy_(0.0),
  cx_(0.0),
  cy_(0.0),
  resolution_(0.05),
  max_range_(8.0),
  width_(200),
  height_(200),
  depth_(60),
  origin_x_(-5.0),
  origin_y_(-5.0),
  origin_z_(-1.5),
  max_confidence_(20.0),
  pixel_step_(4)
{
    const auto sensor_qos = rclcpp::SensorDataQoS();
    pose_frame_ = declare_parameter<std::string>("pose_frame", "camera_link");
    tf_child_frame_ = declare_parameter<std::string>("tf_child_frame", "camera_link");
    if (pose_frame_.empty() || tf_child_frame_.empty() || tf_child_frame_ == "map") {
        throw std::invalid_argument("Set nonempty pose_frame and tf_child_frame; child cannot be map.");
    }
    if (tf_child_frame_ != pose_frame_) {
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/camera/depth/image_rect_raw", sensor_qos,
        std::bind(&Mapping::depth_callback, this, std::placeholders::_1));

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera/camera/depth/camera_info", sensor_qos,
        std::bind(&Mapping::camera_info_callback, this, std::placeholders::_1));

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/tag_pose", 10,
        std::bind(&Mapping::pose_callback, this, std::placeholders::_1));

    grid_pub_ = create_publisher<visualization_msgs::msg::Marker>(
        "/voxel_map", rclcpp::QoS(1).transient_local());

    map_to_base_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    map_.resize(width_ * height_ * depth_); // All voxels start at danger=-1, confidence=0

    // Publish RViz visualization at 2 Hz, independent of camera frame rate.
    visualization_timer_ = create_wall_timer(
        std::chrono::milliseconds(500),
        std::bind(&Mapping::publish_grid, this));

    // ===== Future Full Map Publisher =====
    // Create a publisher with a suitable custom 3D map message.
    // Include width/height/depth, resolution, origin, frame_id,
    // and every voxel's exact danger and confidence (including Unknown=-1).
    // Set its own publish frequency; do not call it for every depth frame.
    // Possible later upgrade: snapshot + incremental changed-voxel updates.
    // =====================================

    RCLCPP_INFO(get_logger(), "3D Mapping node started.");
}

void Mapping::camera_info_callback(
    const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
    fx_ = msg->k[0];
    fy_ = msg->k[4];
    cx_ = msg->k[2];
    cy_ = msg->k[5];
}

void Mapping::pose_callback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
    if (msg->header.frame_id != "map") {
        return;
    }
    const auto & p = msg->pose.pose.position;
    const auto & q = msg->pose.pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(q.x) || !std::isfinite(q.y) ||
        !std::isfinite(q.z) || !std::isfinite(q.w)) {
        return;
    }
    tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
    if (!std::isfinite(rotation.length2()) || rotation.length2() < 1e-12) {
        return;
    }
    const rclcpp::Time stamp(msg->header.stamp);
    if (stamp.nanoseconds() == 0 || (has_pose_ && stamp < pose_stamp_)) {
        return;
    }
    rotation.normalize();
    map_to_base_.setOrigin(tf2::Vector3(p.x, p.y, p.z));
    map_to_base_.setRotation(rotation);
    pose_stamp_ = stamp;
    has_pose_ = true;

    // The robot model already parents camera_link under base_link. Publish the
    // localized robot root in simulation, while mapping still uses camera pose.
    tf2::Transform map_to_child = map_to_base_;
    if (tf_buffer_) {
        try {
            const auto mount = tf_buffer_->lookupTransform(
                pose_frame_, tf_child_frame_, stamp);
            tf2::Transform pose_to_child;
            tf2::fromMsg(mount.transform, pose_to_child);
            map_to_child *= pose_to_child;
        } catch (const tf2::TransformException & error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "Waiting for camera mount TF: %s", error.what());
            return;
        }
    }
    geometry_msgs::msg::TransformStamped map_to_base_tf;
    map_to_base_tf.header.stamp = msg->header.stamp;
    map_to_base_tf.header.frame_id = "map";
    map_to_base_tf.child_frame_id = tf_child_frame_;
    map_to_base_tf.transform = tf2::toMsg(map_to_child);
    map_to_base_broadcaster_->sendTransform(map_to_base_tf);
}

void Mapping::depth_callback(const sensor_msgs::msg::Image::SharedPtr msg)
{
    if (fx_ <= 0.0 || fy_ <= 0.0) {
        return;
    }

    if (!has_pose_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for /tag_pose.");
        return;
    }
    const rclcpp::Time image_stamp(msg->header.stamp);
    if (image_stamp.nanoseconds() == 0 ||
        std::abs((image_stamp - pose_stamp_).seconds()) > 0.2) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Pose and depth timestamps differ by more than 0.2 s, or depth stamp is zero.");
        return;
    }

    // Test assumption: depth camera origin coincides with base_link.
    const tf2::Vector3 camera_origin = map_to_base_.getOrigin();
    if (camera_origin.x() < origin_x_ || camera_origin.x() >= origin_x_ + width_ * resolution_ ||
        camera_origin.y() < origin_y_ || camera_origin.y() >= origin_y_ + height_ * resolution_ ||
        camera_origin.z() < origin_z_ || camera_origin.z() >= origin_z_ + depth_ * resolution_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Camera outside map bounds: %.2f %.2f %.2f",
            camera_origin.x(), camera_origin.y(), camera_origin.z());
        return;
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvShare(msg, msg->encoding);
    }
    catch (const cv_bridge::Exception & e) {
        RCLCPP_ERROR(get_logger(), "Depth conversion failed: %s", e.what());
        return;
    }

    const cv::Mat & depth_image = cv_ptr->image;
    if (depth_image.empty() || depth_image.channels() != 1) {
        return;
    }

    if (depth_image.type() != CV_16UC1 && depth_image.type() != CV_32FC1) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000, "Unsupported depth image format.");
        return;
    }

    for (int v = 0; v < depth_image.rows; v += pixel_step_) {
        for (int u = 0; u < depth_image.cols; u += pixel_step_) {
            double z;
            if (depth_image.type() == CV_16UC1) {
                z = depth_image.at<uint16_t>(v, u) / 1000.0;
            }
            else {
                z = depth_image.at<float>(v, u);
            }

            if (!std::isfinite(z) || z <= 0.0 || z > max_range_) {
                continue;
            }

            // Optical axes -> base_link axes (forward, left, up).
            const double x = z;
            const double y = -(u - cx_) * z / fx_;
            const double height = -(v - cy_) * z / fy_;
            const tf2::Vector3 global_point = map_to_base_ * tf2::Vector3(x, y, height);
            trace_ray(camera_origin.x(), camera_origin.y(), camera_origin.z(),
                      global_point.x(), global_point.y(), global_point.z());
        }
    }
    // Do not publish visualization here; visualization_timer_ handles it.
    
}

void Mapping::fuse_cell(int x, int y, int z, double observed_danger)
{
    // X -> width, Y -> height, Z -> depth.
    if (x < 0 || x >= width_ || y < 0 || y >= height_ || z < 0 || z >= depth_) {
        return;
    }

    const int index = (z * height_ + y) * width_ + x;
    MapCell & cell = map_[index];
    cell.danger =
        (cell.confidence * cell.danger + observed_danger) / (cell.confidence + 1.0);
    cell.confidence = std::min(cell.confidence + 1.0, max_confidence_);
}

void Mapping::trace_ray(double start_x, double start_y, double start_z,
                        double end_x, double end_y, double end_z)
{
    if (!std::isfinite(start_x) || !std::isfinite(start_y) || !std::isfinite(start_z) ||
        !std::isfinite(end_x) ||
        !std::isfinite(end_y) ||
        !std::isfinite(end_z)) {
        return;
    }

    int x = static_cast<int>(std::floor((start_x - origin_x_) / resolution_));
    int y = static_cast<int>(std::floor((start_y - origin_y_) / resolution_));
    int z = static_cast<int>(std::floor((start_z - origin_z_) / resolution_));

    const int endX = static_cast<int>(
        std::floor((end_x - origin_x_) / resolution_));
    const int endY = static_cast<int>(
        std::floor((end_y - origin_y_) / resolution_));
    const int endZ = static_cast<int>(
        std::floor((end_z - origin_z_) / resolution_));

    const bool endpoint_inside =
        endX >= 0 && endX < width_ &&
        endY >= 0 && endY < height_ &&
        endZ >= 0 && endZ < depth_;

    const double dx = end_x - start_x;
    const double dy = end_y - start_y;
    const double dz = end_z - start_z;

    const int stepX = (dx > 0) - (dx < 0);
    const int stepY = (dy > 0) - (dy < 0);
    const int stepZ = (dz > 0) - (dz < 0);

    const double inf = std::numeric_limits<double>::infinity();

    const double tDeltaX = stepX == 0 ? inf :
        resolution_ / std::abs(dx);
    const double tDeltaY = stepY == 0 ? inf :
        resolution_ / std::abs(dy);
    const double tDeltaZ = stepZ == 0 ? inf :
        resolution_ / std::abs(dz);

    const double boundaryX =
        origin_x_ + (x + (stepX > 0)) * resolution_;
    const double boundaryY =
        origin_y_ + (y + (stepY > 0)) * resolution_;
    const double boundaryZ =
        origin_z_ + (z + (stepZ > 0)) * resolution_;

    double tMaxX = stepX == 0 ? inf : (boundaryX - start_x) / dx;
    double tMaxY = stepY == 0 ? inf : (boundaryY - start_y) / dy;
    double tMaxZ = stepZ == 0 ? inf : (boundaryZ - start_z) / dz;

    while (x >= 0 && x < width_ &&
           y >= 0 && y < height_ &&
           z >= 0 && z < depth_) {

        if (endpoint_inside &&
            x == endX && y == endY && z == endZ) {
            fuse_cell(x, y, z, 100.0);
            break;
        }

        fuse_cell(x, y, z, 0.0);

        const double tNext = std::min({tMaxX, tMaxY, tMaxZ});
        if (tNext >= 1.0 - 1e-12) {
            if (endpoint_inside) {
                fuse_cell(endX, endY, endZ, 100.0);
            }
            break;
        }

        const double epsilon = 1e-12;
        if (tMaxX <= tNext + epsilon) {
            x += stepX;
            tMaxX += tDeltaX;
        }
        if (tMaxY <= tNext + epsilon) {
            y += stepY;
            tMaxY += tDeltaY;
        }
        if (tMaxZ <= tNext + epsilon) {
            z += stepZ;
            tMaxZ += tDeltaZ;
        }
    }
}

void Mapping::publish_grid()
{
    visualization_msgs::msg::Marker marker;

    marker.header.stamp = now();
    marker.header.frame_id = "map"; // Global frame used by tag_pose.

    marker.ns = "voxel_map";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.pose.orientation.w = 1.0;
    marker.scale.x = resolution_;
    marker.scale.y = resolution_;
    marker.scale.z = resolution_;

    // Overall Marker alpha is required for RViz; per-cube RGB is in marker.colors.
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 1.0;

    const double gray = 125.0 / 255.0;
    const double red[3] = {245.0 / 255.0, 52.0 / 255.0, 43.0 / 255.0};
    const double yellow[3] = {255.0 / 255.0, 220.0 / 255.0, 45.0 / 255.0};

    for (int z = 0; z < depth_; ++z) {
        for (int y = 0; y < height_; ++y) {
            for (int x = 0; x < width_; ++x) {
                const int index = (z * height_ + y) * width_ + x;
                const MapCell & cell = map_[index];

                // Visualization Gate only: keep all values in map_.
                if (cell.danger < 40.0 || cell.confidence < 3.0) {
                    continue;
                }

                geometry_msgs::msg::Point point;
                point.x = origin_x_ + (x + 0.5) * resolution_;
                point.y = origin_y_ + (y + 0.5) * resolution_;
                point.z = origin_z_ + (z + 0.5) * resolution_;
                marker.points.push_back(point);

                // Use FULL ranges (0..100 and 0..20), not gate-relative ranges.
                const double d = std::max(0.0, std::min(1.0, cell.danger / 100.0));
                const double c = std::max(0.0, std::min(1.0, cell.confidence / max_confidence_));
                const double total = d + c;
                const double strength = std::min(1.0, total / 1.5);

                std_msgs::msg::ColorRGBA color;
                color.r = static_cast<float>(gray);
                color.g = static_cast<float>(gray);
                color.b = static_cast<float>(gray);
                color.a = 1.0f;

                if (total > 0.0) {
                    const double target_r = (d * red[0] + c * yellow[0]) / total;
                    const double target_g = (d * red[1] + c * yellow[1]) / total;
                    const double target_b = (d * red[2] + c * yellow[2]) / total;
                    color.r = static_cast<float>((1.0 - strength) * gray + strength * target_r);
                    color.g = static_cast<float>((1.0 - strength) * gray + strength * target_g);
                    color.b = static_cast<float>((1.0 - strength) * gray + strength * target_b);
                }
                marker.colors.push_back(color);
            }
        }
    }

    grid_pub_->publish(marker);
}

// ===== Future Full Map Publisher =====
// void Mapping::publish_full_map()
// {
//     // Create a full 3D map snapshot message (custom message type TBD).
//     // Copy map metadata: frame_id, origin, resolution, width, height, depth.
//     // Copy all voxel danger/confidence values, including unknown (-1, 0).
//     // Publish to a separate topic for navigation / other mapping consumers.
//     // This publisher has its own timer, independent of RViz's 2 Hz timer.
//     // Later, consider a full snapshot + incremental updates if needed.
// }
// =====================================

}  // namespace mapping

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<mapping::Mapping>());
    rclcpp::shutdown();
    return 0;
}
