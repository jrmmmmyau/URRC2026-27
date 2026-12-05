# script

ROS command translators for extraction and deposition. They publish the actuator
and chain commands consumed by the Gazebo controllers in
[description](../description/README.md). They do not create joints or directly
operate hardware motor drivers.

## Programs

| Executable | Source | What it does |
| --- | --- | --- |
| `deposition` | `src/deposition.cpp` | Converts string states into floor actuator positions: `activate` lowers to 0.18 m; `deactivate` raises to 0 m. |
| `extraction` | `src/extraction.cpp` | Chooses slide velocity and chain speed from an extraction state and measured slide position. Negative slide velocity lowers; positive raises. Feedback starts the chain when an active extraction reaches the digging threshold. |

Neither executable is started automatically by the current `start` launches.
Run them separately after starting the robot simulation and bridges.

## Build and run

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to script
source install/setup.bash
```

Run each needed program in a separate sourced terminal:

```bash
ros2 run script deposition
```

```bash
ros2 run script extraction
```

The source uses `rclcpp`, `std_msgs` and `sensor_msgs`; CMake also currently finds
`geometry_msgs`. These dependencies must be installed. The current package
manifest still lists only the build tool/test dependencies, so `rosdep` may not
install all runtime/build dependencies from this package alone. The package
metadata's placeholder description does not reflect the completed nodes.

## Deposition commands

| Direction | Topic | Message |
| --- | --- | --- |
| Input | `/depo_state` | `std_msgs/msg/String`: `activate` or `deactivate` |
| Output | `/cmd_pos/deposition_extension` | `std_msgs/msg/Float64`: position in metres |

```bash
# Lower the floor.
ros2 topic pub --once /depo_state std_msgs/msg/String '{data: activate}'

# Raise it when ready.
ros2 topic pub --once /depo_state std_msgs/msg/String '{data: deactivate}'
```

These are separate actions, not a timed sequence. The node sends each position
once, and the downstream position controller continues toward it. Other strings
log a warning without publishing a new position. There is no deposition `stop`
state, completion message, position subscription or automatic open/close cycle.

## Extraction commands and feedback

| Direction | Topic | Message / units |
| --- | --- | --- |
| Input | `/extraction_state` | `std_msgs/msg/String`: `activate`, `deactivate`, `stop` |
| Input | `/extraction/extension/state` | `sensor_msgs/msg/JointState`: uses `position[0]`, metres |
| Output | `/cmd_vel/extraction_extension` | `std_msgs/msg/Float64`: slide velocity, m/s |
| Output | `/cmd_vel/extraction_chain` | `std_msgs/msg/Float64`: chain sprocket velocity, rad/s |

Feedback zero is the **top**, and -0.20 m is the **bottom**. The actuator extends
to raise and retracts to lower. `position` initializes to zero before feedback;
wait for real state messages before issuing motion commands.

### State decisions

On receipt of each `/extraction_state` message:

| State and position | Slide request | Chain request |
| --- | --- | --- |
| `activate`, above -0.10 m | -0.05 m/s (fast lowering) | 0 rad/s |
| `activate`, from -0.10 down to above -0.20 m | -0.01 m/s (digging) | 2 rad/s |
| `activate`, at/below -0.20 m | 0 m/s | 2 rad/s |
| `deactivate`, below 0 m | +0.05 m/s (raising) | 0 rad/s |
| `deactivate`, at/above 0 m | 0 m/s | 0 rad/s |
| `stop` | 0 m/s | 0 rad/s |

The source constants are `highest=0`, `lowest=-0.20`, `ground=-0.10`,
`extend_speed=0.05`, `digging_speed=0.01`, `chain_speed=2`. These are compiled
values, not ROS parameters. **The current transit request is 0.05 m/s, while the
URDF declares a 0.03 m/s slide limit**; requested and measured speed can differ.
The two definitions should be reconciled before treating transit timing as fixed.

The feedback callback stores position and, while the stored state is `activate`,
starts the chain when position reaches/below -0.10 m. It does not recalculate
slide speed or stop the slide. To have the existing state callback reconsider
speed/endpoint decisions as position changes, keep publishing the requested
state; a single state message will not do that continuously:

```bash
# In a command terminal: lower and dig; leave this publisher running.
ros2 topic pub -r 10 /extraction_state std_msgs/msg/String '{data: activate}'
```

Stop that publisher with Ctrl+C before starting the next action:

```bash
# Raise and switch off the chain; leave running until raised.
ros2 topic pub -r 10 /extraction_state std_msgs/msg/String '{data: deactivate}'
```

After stopping the state publisher, explicitly stop both outputs:

```bash
ros2 topic pub --once /extraction_state std_msgs/msg/String '{data: stop}'
```

The downstream velocity controller retains the last command: stopping a ROS
publisher does not itself send zero. Invalid state strings warn, set the stored
state to that string, and republish the previous output values. Endpoint tests
use exact comparisons rather than a tolerance, so tiny simulation errors near
zero can affect a boundary decision. No timeout or stop-on-feedback-loss is
implemented in this script.

## Inspect behavior

```bash
ros2 topic echo /extraction/extension/state
ros2 topic echo /cmd_vel/extraction_extension
ros2 topic echo /cmd_vel/extraction_chain
ros2 topic echo /cmd_pos/deposition_extension
```

Use one command source per actuator topic. Direct CLI motor commands and these
scripts can overwrite each other. A command value shows the requested target;
check measured joint state to confirm actual movement. For real hardware, supply
an appropriate motor controller and measured feedback on the same interfaces.
