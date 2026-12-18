#include <algorithm>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "ekf/ekf.hpp"

// Local EKF (option B): one node for wheels + IMU.
//
//   State : (x, y, theta, w)   location, heading, turn rate
//   Step 1: weigh velocity      wheel v  vs  IMU v (= v_last + a dt)
//   Step 2: EKF predict         u = (v, w_wheel)       Table 7.2 lines 2 to 7
//   Step 3: EKF update          z = gyro w             Table 7.2 lines 14 to 17
//   Output: /odometry/local  and  TF odom -> base_link
//
//   Inputs: /imu_data           (drives each step)
//           /wheel_odom/twist   (saved, used while fresh)

class LocalEkf : public rclcpp::Node
{
public:
  LocalEkf() : Node("local_ekf")
  {
    // Wheel data older than this (seconds) is not used
    wheel_timeout_ = declare_parameter<double>("wheel_timeout", 0.2);
    v_change_ = declare_parameter<double>("v_change_per_sec", 0.5);

    // Start at (0, 0, 0), still (w = 0), fairly sure
    pose_.Sigma = Ekf::Mat::Identity(4, 4) * 1e-4;

    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu_data", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) { on_imu(*msg); });

    sub_wheel_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/wheel_odom/twist", 10,
      [this](const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg) {
        on_wheel(*msg);
      });

    pub_ = create_publisher<nav_msgs::msg::Odometry>("/odometry/local", 10);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

private:
  // ===== Wheels: just save the latest values =====
  void on_wheel(const geometry_msgs::msg::TwistWithCovarianceStamped & msg)
  {
    const auto & cov = msg.twist.covariance;
    wheel_v_ = msg.twist.twist.linear.x;
    wheel_w_ = msg.twist.twist.angular.z;
    wheel_var_v_ = std::max(cov[0],  1e-4);
    wheel_var_w_ = std::max(cov[35], 1e-4);

    rclcpp::Time t(msg.header.stamp, RCL_ROS_TIME);
    wheel_time_ = (t.nanoseconds() == 0) ? now() : t;
    has_wheel_ = true;
  }

  // ===== IMU: one full step =====
  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    // Time step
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

    // Is the saved wheel data recent enough to use?
    const bool wheel_fresh = has_wheel_ &&
      std::abs((t - wheel_time_).seconds()) < wheel_timeout_;

    // IMU readings and their noise
    const double a = msg.linear_acceleration.x;
    const double var_a = std::max(msg.linear_acceleration_covariance[0], 1e-4);
    const double gyro_w = msg.angular_velocity.z;
    const double var_gyro = std::max(msg.angular_velocity_covariance[8], 1e-6);

    // ===== STEP 1: weigh velocity (wheels vs IMU) =====
    // IMU velocity: last combined speed + this step's acceleration only
    const double v_imu = v_ + a * dt;
    double var_imu = var_v_ + dt * dt * var_a;
    var_imu += v_change_ * dt;            // speed may change in ways the IMU misses

    double v, var_v;
    if (wheel_fresh) {
      // Weighted average: more certain = more weight
      const double w_imu = 1.0 / var_imu;
      const double w_whl = 1.0 / wheel_var_v_;
      v = (v_imu * w_imu + wheel_v_ * w_whl) / (w_imu + w_whl);
      var_v = 1.0 / (w_imu + w_whl);
    } else {
      v = v_imu;               // no recent wheel data: IMU alone
      var_v = var_imu;
    }

    // Turn rate control: wheels if fresh, otherwise the gyro
    // (if the gyro is the control, it is not used again in step 3)
    const double w_ctrl = wheel_fresh ? wheel_w_ : gyro_w;
    const double var_w_ctrl = wheel_fresh ? wheel_var_w_ : var_gyro;

    // ===== STEP 2: EKF predict (Table 7.2 lines 2 to 7) =====
    const double th = pose_.mu(2);          // line 2: theta
    const double w  = pose_.mu(3);          // current turn rate
    const double c = std::cos(th);
    const double s = std::sin(th);

    // Line 6: change in state
    //   x += v cos(th) dt,  y += v sin(th) dt,  th += w dt,  w becomes w_ctrl
    Ekf::Vec motion(4);
    motion << v * c * dt,
              v * s * dt,
              w * dt,
              w_ctrl - w;

    // Line 3: G = d(new state) / d(old state)
    Ekf::Mat G = Ekf::Mat::Identity(4, 4);
    G(0, 2) = -v * s * dt;
    G(1, 2) =  v * c * dt;
    G(2, 3) =  dt;           // new theta depends on old w
    G(3, 3) =  0.0;          // new w comes from the wheels, not old w

    // Line 4: V = d(new state) / d(controls v, w_ctrl)
    Ekf::Mat V = Ekf::Mat::Zero(4, 2);
    V(0, 0) = c * dt;
    V(1, 0) = s * dt;
    V(3, 1) = 1.0;

    // Line 5: M = noise of the controls
    Ekf::Mat M = Ekf::Mat::Zero(2, 2);
    M(0, 0) = var_v;
    M(1, 1) = var_w_ctrl;

    // Lines 6 and 7
    pose_.predict(motion, G, V * M * V.transpose());

    // ===== STEP 3: EKF update with the gyro (Table 7.2 lines 14 to 17) =====
    if (wheel_fresh) {
      Ekf::Vec z(1);
      z << gyro_w;                          // measured turn rate

      Ekf::Vec z_hat(1);
      z_hat << pose_.mu(3);                 // line 12: expected = current w

      Ekf::Mat H = Ekf::Mat::Zero(1, 4);    // line 13: the gyro sees only w
      H(0, 3) = 1.0;

      Ekf::Mat Q(1, 1);                     // line 8: gyro noise
      Q(0, 0) = var_gyro;

      pose_.update(z, z_hat, H, Q);
    }

    // Save the combined speed for the next step's IMU velocity
    v_ = v;
    var_v_ = var_v;

    publish(t);
  }

  // ===== Publish location, speeds, uncertainty, and TF =====
  void publish(const rclcpp::Time & t)
  {
    const double x = pose_.mu(0);
    const double y = pose_.mu(1);
    const double qz = std::sin(pose_.mu(2) / 2.0);
    const double qw = std::cos(pose_.mu(2) / 2.0);

    nav_msgs::msg::Odometry out;
    out.header.stamp = t;
    out.header.frame_id = "odom";
    out.child_frame_id = "base_link";

    // Location (x, y, theta) and its uncertainty
    out.pose.pose.position.x = x;
    out.pose.pose.position.y = y;
    out.pose.pose.orientation.z = qz;
    out.pose.pose.orientation.w = qw;

    const int idx[3] = {0, 1, 5};           // x, y, yaw in the 6x6 grid
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        out.pose.covariance[idx[i] * 6 + idx[j]] = pose_.Sigma(i, j);
      }
    }
    out.pose.covariance[2 * 6 + 2] = 1e6;   // z, roll, pitch: not estimated
    out.pose.covariance[3 * 6 + 3] = 1e6;
    out.pose.covariance[4 * 6 + 4] = 1e6;

    // Speeds: combined v, and the EKF's w
    out.twist.twist.linear.x = v_;
    out.twist.twist.angular.z = pose_.mu(3);
    out.twist.covariance[0]  = var_v_;
    out.twist.covariance[35] = pose_.Sigma(3, 3);

    pub_->publish(out);

    // TF odom -> base_link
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

  // ===== Memory =====
  Ekf pose_{4, 2};                 // (x, y, theta, w), theta at index 2

  double v_ = 0.0;                 // last combined speed
  double var_v_ = 1e-4;            // and its variance

  double wheel_v_ = 0.0, wheel_w_ = 0.0;
  double wheel_var_v_ = 1e-4, wheel_var_w_ = 1e-4;
  rclcpp::Time wheel_time_;
  bool has_wheel_ = false;

  double wheel_timeout_;
  double v_change_;
  rclcpp::Time last_;
  bool has_last_ = false;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr sub_wheel_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalEkf>());
  rclcpp::shutdown();
  return 0;
}