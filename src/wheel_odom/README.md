# wheel_odom

## Program

`wheel_odom` estimates body velocity with covariance from steering feedback and commanded wheel speeds.

## Build and run

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to wheel_odom
source install/setup.bash
ros2 run wheel_odom wheel_odom --ros-args -p use_sim_time:=true
```

## Topics

| Direction | Topic | Type / units |
| --- | --- | --- |
| Input | `/joint_states` | `sensor_msgs/msg/JointState`; steering positions |
| Input | `/cmd_vel/fl_wheel`, `/cmd_vel/fr_wheel`, `/cmd_vel/rl_wheel`, `/cmd_vel/rr_wheel` | `std_msgs/msg/Float64`, rad/s |
| Output | `/wheel_odom/twist` | `geometry_msgs/msg/TwistWithCovarianceStamped`; body m/s and rad/s, frame `base_link` |

## Notes

- Package and executable are `wheel_odom`, not `wheel_localization`.
- Uses commanded wheel speeds, not measured wheel velocities.
- Publishes velocity only: no position, `/odom`, or TF.
- Requires existing drive commands and joint feedback; the simulation launch does not start it automatically.
- Omit `use_sim_time:=true` for wall-time sensors.
