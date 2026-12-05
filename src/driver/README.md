# driver

Converts robot velocity requests into steering angles and wheel speeds for the
four swerve modules. This package sends commands; it does not implement the
Gazebo joint controllers, hardware motor interfaces, or odometry.

## Programs

| Executable | Implementation | What it does |
| --- | --- | --- |
| `driver_node` | `src/driver_node.cpp`, `src/driver/driver.cpp` | Full swerve kinematics for forward/backward motion, sideways translation and simultaneous rotation. Chooses equivalent steering angles and reverses wheel direction when that reduces steering travel. |
| `teleop_driver_node` | `src/teleop_driver_node.cpp`, `src/driver/teleop_driver.cpp` | Simpler forward/backward and spin-in-place controller used by the simulation launches. Ignores `linear.y`; when a turn is requested above its threshold, it selects spin-in-place rather than curved driving. |

The `*_node.cpp` files initialize ROS and spin the corresponding class. Class
interfaces and state are in `include/driver/driver.hpp` and
`include/driver/teleop_driver.hpp`.

Both drivers publish at 50 Hz and use braking → steering → driving transitions.
They command zero wheel speed while changing steering and when required joint
feedback is missing or older than 500 ms. The teleop variant also waits for
steering velocity to settle for 0.2 s before driving. Wheel radius (0.09 m),
module offsets (+/-0.32 m, +/-0.24 m), tolerances and timing are source constants,
not ROS parameters.

## ROS interface

| Direction | Topic | Type / units |
| --- | --- | --- |
| Input | `/cmd_vel` | `geometry_msgs/msg/Twist`: `linear.x`, `linear.y` in m/s; `angular.z` in rad/s; teleop uses only x and yaw |
| Input | `/joint_states` | `sensor_msgs/msg/JointState`: four steering positions and four wheel velocities; teleop also requires steering velocities |
| Output | `/cmd_pos/fl_steering`, `/cmd_pos/fr_steering`, `/cmd_pos/rl_steering`, `/cmd_pos/rr_steering` | `std_msgs/msg/Float64`, target radians |
| Output | `/cmd_vel/fl_wheel`, `/cmd_vel/fr_wheel`, `/cmd_vel/rl_wheel`, `/cmd_vel/rr_wheel` | `std_msgs/msg/Float64`, target rad/s |
| Legacy output | `/cmd_vel/camera` | Teleop publishes `Float64` value 1; the current fixed camera has no controller consuming it |

In the current `driver_node` source, `publish_commands()` also calls the legacy
`camera_vel_pub_`, but its constructor never initializes that publisher. That
can crash the full-swerve variant when its timer runs. Initialize or remove that
legacy publication before using `driver_node`; the teleop variant does initialize
its camera publisher. The commands below identify the entry points and do not
claim that this source issue is fixed.

Joint names must match the [robot description](../description/README.md).
`fl`, `fr`, `rl`, and `rr` mean front-left, front-right, rear-left, and rear-right.

## Build and run

From the repository root, with ROS 2 Jazzy installed:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to driver
source install/setup.bash
```

The normal [simulation launch](../start/README.md) already starts
`teleop_driver_node`. After resolving the source issue above, to use full swerve
instead, disable that instance first:

```bash
# Terminal 1, after building start and its dependencies:
ros2 launch start sim.launch.py enable_teleop:=false

# Terminal 2, sourced for this workspace:
ros2 run driver driver_node --ros-args -p use_sim_time:=true
```

To start the simpler driver manually, use `ros2 run driver teleop_driver_node`.
Run one driver at a time: both write the same joint command topics.

In another sourced terminal, send a command after joint feedback is available:

```bash
# Full swerve: move forward at 0.1 m/s.
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}}'
```

Stop that publisher with Ctrl+C, then explicitly send zero:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

Ctrl+C stops the terminal publisher, but these drivers do not have a `/cmd_vel`
message timeout: a previously received request can remain active while joint
feedback is fresh. For keyboard control, use an external publisher such as
`ros2 run teleop_twist_keyboard teleop_twist_keyboard`.

## Checks

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /cmd_pos/fl_steering --once
ros2 topic echo /cmd_vel/fl_wheel --once
```

If wheel commands remain zero, check feedback names, freshness, wheel stopping
and steering alignment before increasing the requested speed. These programs
require Gazebo or hardware controllers to turn their outputs into movement.
