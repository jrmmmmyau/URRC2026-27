#pragma once

namespace navigation_server {
namespace control {

const int CONTROL_FREQUENCY = 10;  // Hz
const int DISTANCE_INCREASE_LIMIT = 10;
const int LOOKAHEAD_POINTS = 20;
const float TURN_THRESHOLD = 0.1;  // radians
const float TURN_SPEED = 0.5;  // rad/s
const float DRIVE_SPEED = 5; // m/s
const float MAX_SPEED = 5; // m/s
const float MAX_ACCELERATION = 2.5; // m/s^2
const float MAX_DECELERATION = 2.0; // m/s^2
const float MIN_START_SPEED = 0.1; // m/s
const float WAYPOINT_DISTANCE_THRESHOLD = 1; // meters
const float GOAL_SLOWDOWN_DISTANCE = 10.0; // meters
const float GOAL_DISTANCE_THRESHOLD = 0.1; // meters

}  // namespace control
}  // namespace navigation_server
