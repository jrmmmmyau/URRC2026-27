#pragma once

#include <cstddef>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/bool.hpp"
#include "geometry_msgs/msg/twist.hpp"

namespace navigation_server {
namespace control {

class CmdVelPublisher : public rclcpp::Node
{
    enum class ControllerState
    {
        DRIVING,
        TURNING,
        FINAL_TURN,
        GOAL_REACHED
    };

public:
    CmdVelPublisher();

private:
    bool PURE_PURSUIT;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscriber_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr waypoint_subscriber_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr path_planning_subscriber_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;

    nav_msgs::msg::Odometry current_odom_;
    nav_msgs::msg::Path current_path_;
    nav_msgs::msg::Path current_waypoints_;

    bool path_planning_ = false;
    bool have_odom_ = false;
    bool have_path_ = false;
    bool have_waypoints_ = false;
    bool have_path_planning_ = false;
    bool goal_reached_ = false;
    int previous_closest_index_ = 0;
    size_t current_waypoint_index_ = 1;
    float target_heading_ = 0.0;
    float current_speed_ = 0.0;
    ControllerState state_ = ControllerState::DRIVING;

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void path_callback(const nav_msgs::msg::Path::SharedPtr msg);
    void waypoint_callback(const nav_msgs::msg::Path::SharedPtr msg);
    void path_planning_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void control_loop();
    void pure_pursuit_controller();
    void waypoint_controller();
};

}  // namespace control
}  // namespace navigation_server
