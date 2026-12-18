#pragma once

#include <utility>
#include <vector>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace mapping {

struct MapCell {
    double danger = -1.0;     // -1 = Unknown
    double confidence = 0.0; // 0 = Never observed
};

class Mapping : public rclcpp::Node {
public:
    Mapping();

private:
    void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
    void depth_callback(const sensor_msgs::msg::Image::SharedPtr msg);
    void pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
    void trace_ray(double start_x, double start_y, double start_z,
                   double end_x, double end_y, double end_z);
    void fuse_cell(int x, int y, int z, double observed_danger);
    void publish_grid();

    // Future: publish a full 3D map snapshot for other ROS nodes.
    // void publish_full_map();

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr grid_pub_;
    rclcpp::TimerBase::SharedPtr visualization_timer_; // RViz: 2 Hz
    std::unique_ptr<tf2_ros::TransformBroadcaster> map_to_base_broadcaster_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::string pose_frame_;
    std::string tf_child_frame_;

    // Future full-map publisher (message format / publish rate TBD):
    // rclcpp::Publisher<YOUR_3D_MAP_MSG>::SharedPtr full_map_pub_;
    // rclcpp::TimerBase::SharedPtr full_map_timer_;

    tf2::Transform map_to_base_;
    rclcpp::Time pose_stamp_{0, 0, RCL_ROS_TIME};
    bool has_pose_ = false;

    double fx_;
    double fy_;
    double cx_;
    double cy_;

    double resolution_;
    double max_range_;

    int width_;
    int height_;
    int depth_;

    double origin_x_;
    double origin_y_;
    double origin_z_;

    double max_confidence_;
    int pixel_step_;

    std::vector<MapCell> map_;
};

}  // namespace mapping
