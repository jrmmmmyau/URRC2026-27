# description

For the camera/AprilTag/voxel simulation, run `ros2 launch mapping apriltag_mapping_gazebo.launch.py`; see [mapping](../mapping/README.md#gazebo-test). It uses this robot's fixed `base_link` → `camera_link` mount. Xacro arguments `camera_width`, `camera_height`, `camera_rate` and `camera_noise` customize the RGB-D sensor; defaults are 640×480, 10 Hz and 0.007 noise. `camera_world_sensor_system:=true` uses the Sensors plugin from the test world instead of adding another one from the model.

## Model files

This package has no standalone executable; [start](../start/README.md) loads the robot into Gazebo and RViz.

| File | What it does |
| --- | --- |
| `urdf/basic_robot.urdf` | Defines the chassis, wheels, sensor mounts and Gazebo controllers. |
| `urdf/extraction.xacro` | Defines the extraction slide, linear actuator and chain sprocket. |
| `urdf/deposition.xacro` | Defines the hopper, linear actuator and vertically moving floor. |
| `urdf/camera.xacro` | Defines the forward-facing RGB/depth camera. |

## Build and run

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to start
source install/setup.bash
ros2 launch start sim.launch.py enable_teleop:=false
```

Use `enable_teleop:=false` for direct wheel tests so the driver does not overwrite your commands.

## Command topics

All command topics use `std_msgs/msg/Float64`.

| Joint | Topic | Command |
| --- | --- | --- |
| `deposition_extension_joint` | `/cmd_pos/deposition_extension` | Position: 0 m floor up, 0.18 m floor down |
| `extraction_extension_joint` | `/cmd_vel/extraction_extension` | Velocity: negative lowers, positive raises, zero stops; +/-0.03 m/s |
| `extraction_chain_joint` | `/cmd_vel/extraction_chain` | Sprocket velocity in rad/s; zero stops, negative reverses; URDF limit 20 rad/s |
| `front_left_steering_joint` | `/cmd_pos/fl_steering` | Target angle in radians |
| `front_right_steering_joint` | `/cmd_pos/fr_steering` | Target angle in radians |
| `rear_left_steering_joint` | `/cmd_pos/rl_steering` | Target angle in radians |
| `rear_right_steering_joint` | `/cmd_pos/rr_steering` | Target angle in radians |
| `front_left_wheel_spin_joint` | `/cmd_vel/fl_wheel` | Wheel velocity in rad/s |
| `front_right_wheel_spin_joint` | `/cmd_vel/fr_wheel` | Wheel velocity in rad/s |
| `rear_left_wheel_spin_joint` | `/cmd_vel/rl_wheel` | Wheel velocity in rad/s |
| `rear_right_wheel_spin_joint` | `/cmd_vel/rr_wheel` | Wheel velocity in rad/s |

Call any topic using this format, replacing the topic and value:

```bash
# Lower extraction at 1 cm/s.
ros2 topic pub --once /cmd_vel/extraction_extension std_msgs/msg/Float64 '{data: -0.01}'
# Send separately to stop.
ros2 topic pub --once /cmd_vel/extraction_extension std_msgs/msg/Float64 '{data: 0.0}'
# Lower the deposition floor.
ros2 topic pub --once /cmd_pos/deposition_extension std_msgs/msg/Float64 '{data: 0.18}'
```

## Feedback and camera topics

| Topic | Type / meaning |
| --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState`; measured positions/velocities for all moving joints |
| `/extraction/extension/state` | `sensor_msgs/msg/JointState`; `position[0]`: top 0 m, bottom -0.20 m; `velocity[0]` in m/s |
| `/camera/image` | `sensor_msgs/msg/Image`; simulated colour image |
| `/camera/depth_image` | `sensor_msgs/msg/Image`; simulated depth image |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo`; simulated calibration |

```bash
ros2 topic echo /extraction/extension/state --field position
ros2 run rqt_image_view rqt_image_view
```

Choose `/camera/image` in the image viewer. For the robot model, run RViz,
set Fixed Frame to `base_link`, and add RobotModel using `/robot_description`.

## Notes

- Extraction spawns at the top (0 m); extending raises it and retracting lowers it to -0.20 m.
- Deposition moves straight down/up with its actuator; it has no hinge or pivot.
- Steering zero points forward; steering limits are -6.28–6.28 rad.
- Wheel/chain velocity commands persist until replaced; explicitly send zero to stop.
- Fixed mounting joints have no command topics.
- Chain strips are stationary visuals; only the marked sprocket rotates.
- The camera faces forward and shows simulated objects; a physical RealSense needs its own driver.
- [script](../script/README.md) provides optional activate/deactivate commands; do not run competing direct motor publishers.
- Rebuild `description` and restart Gazebo after changing the model or controllers.
