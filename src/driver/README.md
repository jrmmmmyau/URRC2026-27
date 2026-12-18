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
- Teleop requires steering **positions** and wheel-spin **velocities**; steering velocity fields may be absent or noisy.
- When changing straight/turn modes, it stops the wheels, steers, then waits for each steering position to settle for 0.2 s before driving.
- Steering enters the ready range within 0.075 rad of target, leaves it beyond 0.15 rad, and must move no more than 0.02 rad during the settling window; these constants are in `include/driver/steering_settler.hpp`.
- The turn-command deadband is separately set to 0.01 rad/s; changing steering tolerances does not change it.
- If teleop waits, its logs report `missing/stale joint feedback`, `wheels to stop`, or `steering positions to settle`, with maximum angle error and wheel speed.
- Send a zero `/cmd_vel` to stop; stopping the publisher alone does not clear the last request.
- `driver_node` currently publishes through an uninitialized legacy camera publisher and can crash; that source issue needs fixing before using this variant.

## Test the transition change

Rebuild and restart the simulation on the ROS computer:

```bash
colcon build --packages-select driver
source install/setup.bash
ros2 launch start sim.launch.py
```

Use the keyboard publisher to switch forward → turn → forward several times.
Watch for `Drive transition: driving` after each steering change. If it stays
stopped, keep the `Waiting for ...` log so we can identify the remaining blocker.
The change is in `teleop_driver_node`, which the default simulation launch uses.

The position-settling regression tests can also run without ROS:

```bash
c++ -std=c++17 -I src/driver/include src/driver/test/steering_settler_test.cpp -o /tmp/steering_settler_test
/tmp/steering_settler_test
```

Or use `colcon test --packages-select driver` and `colcon test-result --verbose`
after building with testing enabled. These tests cover the steering decision;
live Gazebo behavior still needs checking on the ROS computer.
