# driver

## Programs

| Program | What it does | Run |
| --- | --- | --- |
| `driver_node` | Converts forward, sideways and rotation requests into commands for all four swerve modules. | `ros2 run driver driver_node` |
| `teleop_driver_node` | Converts forward/backward and spin-in-place requests into wheel commands. | `ros2 run driver teleop_driver_node` |

## Build

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to driver
source install/setup.bash
```

## Topics

| Direction | Topic | Type / units |
| --- | --- | --- |
| Input | `/cmd_vel` | `geometry_msgs/msg/Twist`: linear m/s, angular rad/s |
| Input | `/joint_states` | `sensor_msgs/msg/JointState` |
| Output | `/cmd_pos/fl_steering`, `/cmd_pos/fr_steering`, `/cmd_pos/rl_steering`, `/cmd_pos/rr_steering` | `std_msgs/msg/Float64`, radians |
| Output | `/cmd_vel/fl_wheel`, `/cmd_vel/fr_wheel`, `/cmd_vel/rl_wheel`, `/cmd_vel/rr_wheel` | `std_msgs/msg/Float64`, rad/s |
| Legacy output | `/cmd_vel/camera` | `Float64`; teleop publishes 1, but the fixed camera does not use it |

## Notes

- Run one driver at a time; `start/sim.launch.py` already starts the teleop driver.
- Teleop ignores sideways requests and chooses spin-in-place when turning.
- Joint feedback is required; stale/missing feedback keeps wheel commands at zero.
- Send a zero `/cmd_vel` to stop; stopping the publisher alone does not clear the last request.
- `driver_node` currently publishes through an uninitialized legacy camera publisher and can crash; that source issue needs fixing before using this variant.
