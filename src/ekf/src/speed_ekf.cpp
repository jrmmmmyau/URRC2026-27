#include <algorithm>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "ekf/ekf.hpp"

// Speed EKF: combines the IMU and the wheels into one best (v, w).
//
//   State : (v, w)  forward speed (m/s), turn rate (rad/s)
//   Inputs: /imu_data           acceleration a (control u_t)
//                               gyro w (measurement z_t)
//           /wheel_odom/twist   wheel v and w (measurement z_t)
//   Output: /odometry/speed     (TwistWithCovarianceStamped)

class SpeedEkf : public rclcpp::Node
{
public:
  SpeedEkf() : Node("speed_ekf")
  {
    // How much w may change per second on its own (variance per second).
    // Nothing predicts w, so its uncertainty must grow between measurements.
    w_change_ = declare_parameter<double>("w_change_per_sec", 0.5);

    // Robot starts still: v = 0, w = 0, fairly sure
    speed_.Sigma = Ekf::Mat::Identity(2, 2) * 1e-4;

    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu_data", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) { on_imu(*msg); });

    sub_wheel_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/wheel_odom/twist", 10,
      [this](const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg) {
        on_wheel(*msg);
      });

    pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/odometry/speed", 10);
  }

private:
  // ===== IMU: predict with acceleration, then update with the gyro =====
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

    // ===== PREDICT =====
    const double a = msg.linear_acceleration.x;    // control: forward acceleration

    Ekf::Vec motion(2);
    motion << a * dt, 0.0;                          // v += a dt, w unchanged

    const Ekf::Mat G = Ekf::Mat::Identity(2, 2);    // old values carry over

    Ekf::Mat V(2, 1);
    V << dt, 0.0;                                   // a affects only v
    Ekf::Mat M(1, 1);
    M(0, 0) = std::max(msg.linear_acceleration_covariance[0], 1e-4);

    Ekf::Mat R = V * M * V.transpose();             // noise from a
    R(1, 1) += w_change_ * dt;                      // w may have changed

    speed_.predict(motion, G, R);

    // ===== UPDATE with the gyro =====
    Ekf::Vec z(1);
    z << msg.angular_velocity.z;                    // measured w

    Ekf::Vec z_hat(1);
    z_hat << speed_.mu(1);                          // expected w

    Ekf::Mat H(1, 2);
    H << 0.0, 1.0;                                  // the gyro sees only w

    Ekf::Mat Q(1, 1);
    Q(0, 0) = std::max(msg.angular_velocity_covariance[8], 1e-6);

    speed_.update(z, z_hat, H, Q);

    publish(t);
  }

  // ===== Wheels: update with measured v and w =====
  void on_wheel(const geometry_msgs::msg::TwistWithCovarianceStamped & msg)
  {
    Ekf::Vec z(2);
    z << msg.twist.twist.linear.x,                  // measured v
         msg.twist.twist.angular.z;                 // measured w

    const Ekf::Vec z_hat = speed_.mu;               // expected (v, w)

    const Ekf::Mat H = Ekf::Mat::Identity(2, 2);    // the wheels see both

    const auto & cov = msg.twist.covariance;        // index 0 = v, 35 = w
    Ekf::Mat Q = Ekf::Mat::Zero(2, 2);
    Q(0, 0) = std::max(cov[0],  1e-4);
    Q(1, 1) = std::max(cov[35], 1e-4);

    speed_.update(z, z_hat, H, Q);

    rclcpp::Time t(msg.header.stamp, RCL_ROS_TIME);
    publish(t.nanoseconds() == 0 ? now() : t);
  }

  // ===== Publish the best (v, w) and how sure we are =====
  void publish(const rclcpp::Time & t)
  {
    geometry_msgs::msg::TwistWithCovarianceStamped out;
    out.header.stamp = t;
    out.header.frame_id = "base_link";

    out.twist.twist.linear.x = speed_.mu(0);        // v
    out.twist.twist.angular.z = speed_.mu(1);       // w

    // 6x6 order: vx, vy, vz, wx, wy, wz.  v = index 0, w = index 5.
    auto & c = out.twist.covariance;
    c[0 * 6 + 0] = speed_.Sigma(0, 0);
    c[0 * 6 + 5] = speed_.Sigma(0, 1);
    c[5 * 6 + 0] = speed_.Sigma(1, 0);
    c[5 * 6 + 5] = speed_.Sigma(1, 1);
    c[1 * 6 + 1] = 1e6;                             // not estimated
    c[2 * 6 + 2] = 1e6;
    c[3 * 6 + 3] = 1e6;
    c[4 * 6 + 4] = 1e6;

    pub_->publish(out);
  }

  Ekf speed_{2};                                    // this node's EKF: (v, w)
  double w_change_;
  rclcpp::Time last_;
  bool has_last_ = false;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr sub_wheel_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SpeedEkf>());
  rclcpp::shutdown();
  return 0;
}