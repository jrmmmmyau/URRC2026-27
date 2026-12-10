# imu_driver

## Program

`imu_odom` estimates odometry from IMU measurements and publishes the robot's odometry transform.

## Build and run

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to imu_driver
source install/setup.bash
ros2 run imu_driver imu_odom --ros-args -p use_sim_time:=true
```

## Topics

| Direction | Topic | Type / frame |
| --- | --- | --- |
| Input | `/imu_data` | `sensor_msgs/msg/Imu` |
| Output | `/odom` | `nav_msgs/msg/Odometry`; `odom` → `base_link` |
| Output | `/tf` | `odom` → `base_link` |

## Notes

- `start/sim.launch.py` already starts this node; do not start a duplicate.
- Use `use_sim_time:=true` for Gazebo; omit it for wall-time sensors.
- Initial position is hard-coded to (10, 10, 0) m.
- This is IMU-only odometry and will drift; it does not fuse other sensors.
- Do not run another publisher of the same `/odom` and TF alongside it.
