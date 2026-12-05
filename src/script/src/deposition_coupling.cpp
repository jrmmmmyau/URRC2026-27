// Copyright 2026 URRC
// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>

#include "script/deposition_kinematics.hpp"

class DepositionCoupling : public rclcpp::Node
{
public:
  DepositionCoupling()
  : Node("deposition_coupling"), last_update_(now())
  {
    const std::array<std::string, 4> names = {"door", "base", "extension", "tip"};
    for (std::size_t i = 0; i < names.size(); ++i) {
      publishers_[i] = create_publisher<std_msgs::msg::Float64>(
        "/deposition/position/" + names[i], 10);
    }
    command_ = create_subscription<std_msgs::msg::Float64>(
      "/cmd_pos/deposition_extension", 10,
      [this](const std_msgs::msg::Float64 & message) {
        if (!std::isfinite(message.data)) {
          RCLCPP_WARN(get_logger(), "Ignoring nonfinite deposition extension");
          return;
        }
        target_ = std::clamp(message.data, 0.0, deposition::kMaximumExtension);
        have_command_ = true;
        if (target_ != message.data) {
          RCLCPP_WARN(get_logger(), "Clamped deposition extension to %.3f m", target_);
        }
      });
    states_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::JointState & message) {
        if (initialized_) {
          return;
        }
        for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i) {
          if (message.name[i] == "deposition_extension_joint" &&
            std::isfinite(message.position[i]))
          {
            current_ = std::clamp(message.position[i], 0.0, deposition::kMaximumExtension);
            if (!have_command_) {
              target_ = current_;
            }
            last_update_ = now();
            initialized_ = true;
            break;
          }
        }
      });
    // Use simulated elapsed time for travel, even though polling uses a wall timer.
    // Pausing Gazebo therefore freezes the motion; time resets wait for fresh state.
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {update();});
    RCLCPP_INFO(get_logger(), "Deposition uses simulated position coupling, not a physical linkage");
  }

private:
  void update()
  {
    const auto time = now();
    const double dt = (time - last_update_).seconds();
    last_update_ = time;
    if (dt < 0.0) {
      initialized_ = false;
      have_command_ = false;
      return;
    }
    if (!initialized_ || dt <= 0.0) {
      return;
    }
    current_ = deposition::advance_extension(current_, target_, dt);
    const auto pose = deposition::pose_for_extension(current_);
    const std::array<double, 4> positions = {pose.door, pose.base, pose.extension, pose.tip};
    for (std::size_t i = 0; i < positions.size(); ++i) {
      std_msgs::msg::Float64 message;
      message.data = positions[i];
      publishers_[i]->publish(message);
    }
  }

  rclcpp::Time last_update_;
  double current_{0.0};
  double target_{0.0};
  bool initialized_{false};
  bool have_command_{false};
  std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 4> publishers_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr command_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr states_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DepositionCoupling>());
  rclcpp::shutdown();
  return 0;
}
