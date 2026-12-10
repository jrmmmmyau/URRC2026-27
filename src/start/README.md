# start

## Launch files

| Launch file | What it does | Run |
| --- | --- | --- |
| `sim.launch.py` | Starts the empty Gazebo world, robot, bridges, optional teleop driver and IMU odometry. | `ros2 launch start sim.launch.py` |
| `terrain_teleop.launch.py` | Starts a selected terrain world with the robot, bridges and optional teleop driver. | `ros2 launch start terrain_teleop.launch.py world:=1` |
| `apriltag_test.launch.py` | Starts simulation plus a physical RealSense, tag detection, tag observation and localization. | `ros2 launch start apriltag_test.launch.py` |
| `nav_odom.py` | Starts simulation and navigation with IMU odometry, map/odom TF and RViz. | `ros2 launch start nav_odom.py` |

## Build

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to start navigation_server script wheel_odom
source install/setup.bash
```

Source ROS and the workspace in every terminal. Install the external ROS/Gazebo,
RealSense, AprilTag, image processing and RViz packages needed by your launch.

## Main topics

| Direction | Topic | Type / purpose |
| --- | --- | --- |
| Driver input | `/cmd_vel` | `geometry_msgs/msg/Twist` robot velocity |
| ROS → Gazebo | `/cmd_pos/{fl,fr,rl,rr}_steering` | `std_msgs/msg/Float64`, radians |
| ROS → Gazebo | `/cmd_vel/{fl,fr,rl,rr}_wheel` | `Float64`, rad/s |
| ROS → Gazebo | `/cmd_pos/deposition_extension` | `Float64`, metres |
| ROS → Gazebo | `/cmd_vel/extraction_extension`, `/cmd_vel/extraction_chain` | `Float64`, m/s and rad/s respectively |
| Gazebo → ROS | `/joint_states`, `/extraction/extension/state` | `sensor_msgs/msg/JointState` |
| Gazebo → ROS | `/top_camera/image`, `/top_camera/depth_image`, `/top_camera/camera_info` | `Image`, `Image`, `CameraInfo` |
| Gazebo → ROS | `/clock` | `rosgraph_msgs/msg/Clock` |
| Empty-world launch only | `/imu_data` → `/odom`, `/tf` | IMU input and IMU odometry outputs |
| AprilTag test | `/camera/top_camera/color/...` → `/detections`, `/perception/tag/observations`, `/tag_pose` | Physical-camera detection and localization |
| Navigation | `/map`, `/goal`, `/odom` → `/plan`, `/waypoints`, `/cmd_vel` | See [navigation_server](../navigation_server/README.md) |

## Notes

- `sim` and terrain accept `enable_teleop:=false` for direct joint tests; default is true.
- Terrain `world` accepts `1`–`6` or `large`; it does not start IMU odometry or bridge `/imu`.
- The driver needs an external `/cmd_vel` source, e.g. `ros2 run teleop_twist_keyboard teleop_twist_keyboard`.
- Run [script](../script/README.md) and [wheel_odom](../wheel_odom/README.md) separately when needed.
- AprilTag test needs a physical camera; arguments are `base_frame=base_link`, `observations_topic=/perception/tag/observations`, `color_profile=848x480x30`.
- For navigation, run `ros2 run navigation_server test_map_publisher` in another terminal and enter `help` for map/goal commands.
- `nav_odom.py` currently forces `pure_pursuit=false` despite declaring an argument; launch navigation separately to choose it.
- Do not run combined launches together: several include the same simulation.
- Terrain files are located relative to the workspace; navigation RViz paths assume the current repository layout.
- The combined AprilTag test mixes simulation and physical-camera clocks; check TF timing if observations are missing.
