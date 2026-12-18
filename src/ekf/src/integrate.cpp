#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "ekf/ekf.hpp"

// Integrator: turns the fused speed (v, w) into a location (x, y, theta).
// Prediction only, Table 7.2 lines 2 to 7, with u_t = (v, w) from speed_ekf.
//
//   Input : /odometry/speed  (TwistWithCovarianceStamped)
//   Output: /odometry/local  (Odometry: location + uncertainty)
//   TF    : odom -> base_link   (the ONLY node that publishes this)

class Integrator : public rclcpp::Node
{
public:
  Integrator() : Node("integrator")
  {
    // Start at (0, 0, 0), fairly sure about it
    pose_.Sigma = Ekf::Mat::Identity(3, 3) * 1e-4;

    sub_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/odometry/speed", 10,
      [this](const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg) {
        on_speed(*msg);
      });

    pub_ = create_publisher<nav_msgs::msg::Odometry>("/odometry/local", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

private:
  void on_speed(const geometry_msgs::msg::TwistWithCovarianceStamped & msg)
  {
    // ===== Time step =====
    rclcpp::Time t(msg.header.stamp, RCL_ROS_TIME);
    if (t.nanoseconds() == 0) {
      t = now();
    }
    if (!has_last_) {
      last_ = t;
      has_last_ = true;
      return;
    }
    const double dt = (t - last_).seconds();
    last_ = t;
    if (dt <= 0.0 || dt > 0.5) {
      return;
    }

    // ===== Controls u_t = (v_t, w_t): the FUSED speed =====
    const double v = msg.twist.twist.linear.x;
    const double w = msg.twist.twist.angular.z;

    // ===== Line 2: theta =====
    const double th = pose_.mu(2);
    const double c = std::cos(th);
    const double s = std::sin(th);

    // ===== Line 3: G_t =====
    Ekf::Mat G = Ekf::Mat::Identity(3, 3);
    G(0, 2) = -v * dt * s;
    G(1, 2) =  v * dt * c;

    // ===== Line 4: V_t =====
    Ekf::Mat V(3, 2);
    V << dt * c, 0.0,
         dt * s, 0.0,
         0.0,    dt;

    // ===== Line 5: M_t = uncertainty of (v, w), from speed_ekf =====
    const auto & cov = msg.twist.covariance;
    Ekf::Mat M(2, 2);
    M << cov[0],  cov[5],
         cov[30], cov[35];

    // ===== Line 6: the change in location =====
    Ekf::Vec motion(3);
    motion << v * dt * c,
              v * dt * s,
              w * dt;

    // ===== Lines 6 and 7: predict =====
    pose_.predict(motion, G, V * M * V.transpose());

    publish(t, msg);
  }

  void publish(const rclcpp::Time & t,
               const geometry_msgs::msg::TwistWithCovarianceStamped & speed)
  {
    const double x = pose_.mu(0);
    const double y = pose_.mu(1);
    const double qz = std::sin(pose_.mu(2) / 2.0);   // yaw to quaternion
    const double qw = std::cos(pose_.mu(2) / 2.0);

    // ===== /odometry/local: location + uncertainty =====
    nav_msgs::msg::Odometry out;
    out.header.stamp = t;
    out.header.frame_id = "odom";
    out.child_frame_id = "base_link";
    out.pose.pose.position.x = x;
    out.pose.pose.position.y = y;
    out.pose.pose.orientation.z = qz;
    out.pose.pose.orientation.w = qw;

    const int idx[3] = {0, 1, 5};                    // x, y, yaw in the 6x6 grid
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        out.pose.covariance[idx[i] * 6 + idx[j]] = pose_.Sigma(i, j);
      }
    }
    out.pose.covariance[2 * 6 + 2] = 1e6;            // z, roll, pitch: not estimated
    out.pose.covariance[3 * 6 + 3] = 1e6;
    out.pose.covariance[4 * 6 + 4] = 1e6;

    out.twist = speed.twist;                         // pass the fused speed through
    pub_->publish(out);

    // ===== TF odom -> base_link =====
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = t;
    tf.header.frame_id = "odom";
    tf.child_frame_id = "base_link";
    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.rotation.z = qz;
    tf.transform.rotation.w = qw;
    tf_->sendTransform(tf);
  }

  Ekf pose_{3, 2};                                   // (x, y, theta), theta at index 2
  rclcpp::Time last_;
  bool has_last_ = false;

  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Integrator>());
  rclcpp::shutdown();
  return 0;
}