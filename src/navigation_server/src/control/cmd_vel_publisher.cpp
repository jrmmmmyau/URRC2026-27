#include "navigation_server/control/cmd_vel_publisher.hpp"
#include "navigation_server/control/controller_constants.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

namespace navigation_server {
namespace control {

CmdVelPublisher::CmdVelPublisher() : Node("cmd_vel_publisher")
{
    declare_parameter("pure_pursuit", true);
    PURE_PURSUIT = this->get_parameter("pure_pursuit").as_bool();
    odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>("/odom", 10, std::bind(&CmdVelPublisher::odom_callback, this, std::placeholders::_1));
    path_subscriber_ = this->create_subscription<nav_msgs::msg::Path>("/plan", 10, std::bind(&CmdVelPublisher::path_callback, this, std::placeholders::_1));
    waypoint_subscriber_ = this->create_subscription<nav_msgs::msg::Path>("/waypoints", 10, std::bind(&CmdVelPublisher::waypoint_callback, this, std::placeholders::_1));
    path_planning_subscriber_ = this->create_subscription<std_msgs::msg::Bool>("/path_planning", 10, std::bind(&CmdVelPublisher::path_planning_callback, this, std::placeholders::_1));
    cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    timer_ = this->create_wall_timer(std::chrono::milliseconds(1000 / CONTROL_FREQUENCY), std::bind(&CmdVelPublisher::control_loop, this));
}

void CmdVelPublisher::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    current_odom_ = *msg;
    have_odom_ = true;
}

void CmdVelPublisher::path_callback(const nav_msgs::msg::Path::SharedPtr msg)
{
    current_path_ = *msg;
    have_path_ = true;
    previous_closest_index_ = 0;
}

void CmdVelPublisher::waypoint_callback(const nav_msgs::msg::Path::SharedPtr msg)
{
    current_waypoints_ = *msg;
    have_waypoints_ = true;
    current_waypoint_index_ = 1;
    goal_reached_ = false;
    state_ = ControllerState::DRIVING;
    RCLCPP_INFO(this->get_logger(),"recieved %zu waypoints", msg->poses.size());
}

void CmdVelPublisher::path_planning_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    path_planning_ = msg->data;
    have_path_planning_ = true;
}

void CmdVelPublisher::control_loop() {
    if (PURE_PURSUIT){
        pure_pursuit_controller();
    } else {
        waypoint_controller();
    }
}

}  // namespace control
}  // namespace navigation_server
