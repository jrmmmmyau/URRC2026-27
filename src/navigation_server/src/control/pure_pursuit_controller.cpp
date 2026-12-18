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

void CmdVelPublisher::pure_pursuit_controller() {
    // Implement the pure pursuit controller logic here
    float closest_distance = std::numeric_limits<float>::max();
    int closest_index = -1;
    int increasing_count = 0;

    float desired_speed = MAX_SPEED;


    if (path_planning_ ||
        !have_odom_ ||
        !have_path_ ||
        !have_path_planning_ ||
        !have_waypoints_ ||
        current_waypoints_.poses.empty() ||
        current_path_.poses.empty() ||
        current_waypoints_.poses.size() < 2){
        geometry_msgs::msg::Twist cmd_vel;
        cmd_vel.linear.x = 0.0;
        cmd_vel.angular.z = 0.0;
        cmd_vel_publisher_->publish(cmd_vel);
        return;
    }

    if (state_ == ControllerState::GOAL_REACHED)
    {
        geometry_msgs::msg::Twist cmd_vel;

        cmd_vel.linear.x = 0.0;
        cmd_vel.angular.z = 0.0;

        cmd_vel_publisher_->publish(cmd_vel);

        return;
    }

    float robot_x = current_odom_.pose.pose.position.x;
    float robot_y = current_odom_.pose.pose.position.y;

    for (size_t i = previous_closest_index_; i < current_path_.poses.size(); i++)
    {
        float path_x = current_path_.poses[i].pose.position.x;
        float path_y = current_path_.poses[i].pose.position.y;
        float indexed_distance = std::sqrt(std::pow((robot_x - path_x),2) + std::pow((robot_y - path_y),2));
        if (indexed_distance < closest_distance) {
            closest_distance = indexed_distance;
            closest_index = i;
            increasing_count = 0;
        } else if (indexed_distance > closest_distance) {
            increasing_count++;
        }
        if (increasing_count >= DISTANCE_INCREASE_LIMIT) {
            break;
        }

    }

    int lookahead_index = closest_index + LOOKAHEAD_POINTS;
    if (lookahead_index >= static_cast<int>(current_path_.poses.size())) {
        lookahead_index = current_path_.poses.size() - 1;
    }

    float target_x = current_path_.poses[lookahead_index].pose.position.x;
    float target_y = current_path_.poses[lookahead_index].pose.position.y;

    float goal_x = current_path_.poses.back().pose.position.x;
    float goal_y = current_path_.poses.back().pose.position.y;

    float distance_to_goal = std::sqrt(std::pow((goal_x - robot_x), 2) + std::pow((goal_y - robot_y), 2));

    auto orientation = current_odom_.pose.pose.orientation;

    tf2::Quaternion q(orientation.x, orientation.y, orientation.z, orientation.w);

    double roll;
    double pitch;
    double yaw;

    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    if (distance_to_goal <= GOAL_DISTANCE_THRESHOLD) {
        current_speed_ = 0.0;

        const auto& final_orientation = current_path_.poses.back().pose.orientation;

        tf2::Quaternion q_goal(
            final_orientation.x,
            final_orientation.y,
            final_orientation.z,
            final_orientation.w
        );

        double goal_roll, goal_pitch, goal_yaw;
        tf2::Matrix3x3(q_goal).getRPY(goal_roll, goal_pitch, goal_yaw);
        float angle_error = goal_yaw - yaw;
        while (angle_error > M_PI) {
            angle_error -= 2 * M_PI;
        }
        while (angle_error < -M_PI) {
            angle_error += 2 * M_PI;
        }

        geometry_msgs::msg::Twist cmd_vel;
        if (std::abs(angle_error) <= TURN_THRESHOLD) {
            cmd_vel.linear.x = 0.0;
            cmd_vel.angular.z = 0.0;
            state_ = ControllerState::GOAL_REACHED;
            goal_reached_ = true;
            RCLCPP_INFO(
                this->get_logger(),
                "Goal reached with final heading: %.2f rad",
                yaw
            );
        } else {
            cmd_vel.linear.x = 0.0;
            if (angle_error > 0) {
                cmd_vel.angular.z = TURN_SPEED;
            } else {
                cmd_vel.angular.z = -TURN_SPEED;
            }
        }
        cmd_vel_publisher_->publish(cmd_vel);
        return;
    }

    float target_angle = std::atan2(target_y - robot_y, target_x - robot_x);

    float alpha = target_angle - yaw;
    while (alpha > M_PI) {
        alpha -= 2 * M_PI;
    }
    while (alpha < -M_PI) {
        alpha += 2 * M_PI;
    }

    float lookahead_distance = std::sqrt(std::pow((target_x - robot_x), 2) + std::pow((target_y - robot_y), 2));
    float curvature = (2 * std::sin(alpha)) / lookahead_distance;

    desired_speed = MAX_SPEED / (1.0 + 2.0 * std::abs(curvature));

    float goal_speed = MAX_SPEED * (distance_to_goal / GOAL_SLOWDOWN_DISTANCE);

    if (goal_speed > MAX_SPEED) {
        goal_speed = MAX_SPEED;
    }

    if (desired_speed > goal_speed) {
        desired_speed = goal_speed;
    }

    float dt = 1.0 / CONTROL_FREQUENCY;

    if (desired_speed > current_speed_) {
        float speed_change_a = MAX_ACCELERATION * dt;
        if (speed_change_a < desired_speed - current_speed_) {
            current_speed_ += speed_change_a;
        } else {
            current_speed_ = desired_speed;
        }
    } else if (desired_speed < current_speed_) {
        float speed_change_d = MAX_DECELERATION * dt;
        if (speed_change_d < current_speed_ - desired_speed) {
            current_speed_ -= speed_change_d;
        } else {
            current_speed_ = desired_speed;
        }
    }

    float angular_velocity = curvature * current_speed_;

    geometry_msgs::msg::Twist cmd_vel;
    cmd_vel.linear.x = current_speed_;
    cmd_vel.angular.z = angular_velocity;

    cmd_vel_publisher_->publish(cmd_vel);

}

}  // namespace control
}  // namespace navigation_server
