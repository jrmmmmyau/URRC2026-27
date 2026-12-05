# start

Launch entry points connecting robot description, Gazebo, ROS bridges, drivers
and perception/localization. This package has no compiled robot-control program;
its programs are the launch descriptions below.

## Launch files

| File / command | What it starts | What you provide separately |
| --- | --- | --- |
| `ros2 launch start sim.launch.py` | Empty Gazebo world, `melbot` robot at (10, 10, 0.01), Xacro + `robot_state_publisher`, joint/sensor/clock bridges, optional `driver/teleop_driver_node`, and `imu_driver/imu_odom` | A `/cmd_vel` source and any extraction/deposition scripts |
| `ros2 launch start terrain_teleop.launch.py world:=1` | Terrain world, robot, state publisher, joint/camera/clock bridges and optional teleop driver | Keyboard/navigation command source; odometry if needed (this launch does not start IMU odometry or bridge `/imu`) |
| `ros2 launch start apriltag_test.launch.py` | Includes the empty-world simulation, physical RealSense colour driver, rectifier/detector, robot-relative tag observer and tag localization | A connected RealSense and printed/configured tag |
| `ros2 launch start nav_odom.py` | Includes the empty-world simulation plus navigation with `/odom`, identity `map` → `odom` TF and RViz | `navigation_server/test_map_publisher` in an interactive terminal to supply map/goal |

Do not run these combined entry points together: some include `sim.launch.py`
and would duplicate Gazebo, the robot, driver or odometry nodes.

## Build and common setup

From the repository root on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to start navigation_server script wheel_odom
source install/setup.bash
```

Source ROS and the workspace in every subsequent terminal. External launch
packages such as `ros_gz_sim`, `ros_gz_bridge`, `realsense2_camera`, `apriltag_ros`,
`image_proc`, RViz and `teleop_twist_keyboard` must be installed for the selected
workflow. `start/package.xml` does not declare every cross-package reference;
build navigation explicitly when using `nav_odom.py`.

### Empty world and keyboard driving

```bash
ros2 launch start sim.launch.py
```

In another sourced terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

The simulation starts the driver, not the keyboard publisher. The teleop driver
supports forward/backward and spin-in-place, rather than full lateral swerve.
To command individual wheel joints, disable it:

```bash
ros2 launch start sim.launch.py enable_teleop:=false
```

This disables only the drive node; IMU odometry and robot bridges still start.
Extraction/deposition are operated separately using the [script package](../script/README.md)
or direct [joint commands](../description/README.md). `wheel_odom` is also not
started by these launch files.

### Terrain

```bash
ros2 launch start terrain_teleop.launch.py world:=large
```

`world` accepts `1`–`6` or `large`; default is `1`. `enable_teleop` defaults to
`true`. Small worlds spawn at (1.0, 0.75, 0.75), and `large` at approximately
(7.2674, 7.5, 1.65). Files come from repository `map/worlds`, located relative
to the installed package directory; keep the expected workspace layout. Terrain
launch explicitly selects the Ogre render engine. It bridges `/clock` but does
not set `use_sim_time` on its state publisher/driver; the empty-world launch does.

### AprilTag integration test

```bash
ros2 launch start apriltag_test.launch.py color_profile:=848x480x30
```

Arguments: `base_frame=base_link`,
`observations_topic=/perception/tag/observations`, `color_profile=848x480x30`.
The camera runs under namespace/name `camera/top_camera`; depth is disabled.
Detection consumes the physical camera's `/camera/top_camera/color/...` topics,
not Gazebo's `/top_camera/...` images. The observer needs matching robot-camera TF.
The included simulation uses simulated time; camera/perception/localization
launches default to wall time, so clock/TF alignment needs checking for this mixed
setup. For detection without Gazebo, use [perception's separate commands](../perception/README.md).

### Navigation with IMU odometry

```bash
# Terminal 1:
ros2 launch start nav_odom.py

# Terminal 2:
ros2 run navigation_server test_map_publisher
```

Type `help` in terminal 2, then a command such as `map1 200 200` to publish that
map and a goal in map metres. The navigation launch expects `/odom` in the same
XY coordinates as the map. `nav_odom.py` declares `pure_pursuit`, but currently
passes a hard-coded `false` to navigation; changing the outer argument does not
change the included controller. To select a mode explicitly, launch simulation
and `navigation_server/nav_test_with_odom.launch.py` separately. See
[navigation_server](../navigation_server/README.md) for details and RViz paths.

## ROS/Gazebo bridge interfaces

Both simulation launches bridge these commands ROS → Gazebo:

- `/cmd_pos/{fl,fr,rl,rr}_steering`: `std_msgs/msg/Float64`, radians.
- `/cmd_vel/{fl,fr,rl,rr}_wheel`: `std_msgs/msg/Float64`, rad/s.
- `/cmd_pos/deposition_extension`: `Float64`, metres.
- `/cmd_vel/extraction_extension`: `Float64`, m/s; positive raises.
- `/cmd_vel/extraction_chain`: `Float64`, rad/s.

Feedback bridges run Gazebo → ROS:

| ROS topic | Message | Notes |
| --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | All movable joints, remapped from the chosen world's robot joint-state topic |
| `/extraction/extension/state` | `sensor_msgs/msg/JointState` | Extraction slide only; position 0 top, -0.20 m bottom |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation time |
| `/top_camera/image`, `/top_camera/depth_image` | `sensor_msgs/msg/Image` | Simulated RGB/depth images |
| `/top_camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Simulated calibration |
| `/imu_data` | `sensor_msgs/msg/Imu` | Empty-world launch only; remapped from Gazebo `/imu` |

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /extraction/extension/state --once
ros2 topic hz /top_camera/image
```

Joint command topics are targets, not measured motion. Controllers are embedded
in the [description URDF](../description/README.md). Rebuild `description` and
restart the simulation after changing them. These launch descriptions are
source-inspected; successful execution depends on the target ROS installation,
sensors, world paths and clock setup.
