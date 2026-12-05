# wheel_odom

Estimates robot body velocity from steering feedback and commanded wheel speeds.
The package and executable are both named `wheel_odom` (not `wheel_localization`).

## Program

`src/wheel_odom.cpp` builds the `wheel_odom` executable. On each `/joint_states`
message it matches the four steering joint names, projects each wheel's rolling
speed onto body X/Y, and estimates yaw rate from module positions. It publishes
body-frame velocity and covariance; it does not integrate a position or publish TF.

| Direction | Topic | Type / content |
| --- | --- | --- |
| Input | `/joint_states` | `sensor_msgs/msg/JointState`: positions of the four `*_steering_joint` names |
| Input | `/cmd_vel/fl_wheel`, `/cmd_vel/fr_wheel`, `/cmd_vel/rl_wheel`, `/cmd_vel/rr_wheel` | `std_msgs/msg/Float64`: commanded wheel speeds in rad/s |
| Output | `/wheel_odom/twist` | `geometry_msgs/msg/TwistWithCovarianceStamped`: body `linear.x`, `linear.y` (m/s), `angular.z` (rad/s), frame `base_link` |

The source uses wheel radius 0.09 m and module positions (+/-0.32, +/-0.24) m.
Wheel speeds come from command topics, **not measured wheel velocities**, so
slip, stalled wheels and tracking errors are not directly measured. Steering
angles and speeds are cached; there is no stale-input timeout.

Linear standard deviation is `0.05 + 0.3 * planar_speed`; yaw-rate standard
deviation is `0.1 + 0.3 * abs(yaw_rate)`. Their squares fill the measured
covariance entries. Unmeasured Z, roll rate and pitch rate receive covariance
`1e6`. Output timestamps use the node clock at publication.

## Build and run

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to wheel_odom
source install/setup.bash
ros2 run wheel_odom wheel_odom --ros-args -p use_sim_time:=true
```

For wall-time hardware use, omit `use_sim_time:=true`. An existing driver and
Gazebo/hardware joint feedback must supply the input topics. The package has
no launch file, and `start/sim.launch.py` does not start it automatically.

```bash
ros2 topic echo /wheel_odom/twist --once
ros2 topic hz /wheel_odom/twist
```

A state estimator can consume this twist together with IMU or localization data.
It is not a replacement for the `nav_msgs/msg/Odometry` `/odom` input required
by navigation; an integration/fusion node would need to produce that separately.
