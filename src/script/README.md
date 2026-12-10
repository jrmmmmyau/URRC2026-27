# script

## Programs

| Program | What it does | Run |
| --- | --- | --- |
| `deposition` | Converts activate/deactivate requests into deposition floor position commands. | `ros2 run script deposition` |
| `extraction` | Uses extraction state and position feedback to command the slide and chain motor. | `ros2 run script extraction` |

## Build and run

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to script
source install/setup.bash
```

Start the robot simulation first, then run each needed program in a separate
sourced terminal using the commands above.

## Topics

| Program | Direction | Topic | Type / units |
| --- | --- | --- | --- |
| Deposition | Input | `/depo_state` | `std_msgs/msg/String`: `activate`, `deactivate` |
| Deposition | Output | `/cmd_pos/deposition_extension` | `std_msgs/msg/Float64`, metres |
| Extraction | Input | `/extraction_state` | `std_msgs/msg/String`: `activate`, `deactivate`, `stop` |
| Extraction | Input | `/extraction/extension/state` | `sensor_msgs/msg/JointState`; `position[0]` in metres |
| Extraction | Output | `/cmd_vel/extraction_extension` | `std_msgs/msg/Float64`, m/s |
| Extraction | Output | `/cmd_vel/extraction_chain` | `std_msgs/msg/Float64`, rad/s |

## Commands

Deposition activates at 0.18 m and deactivates at 0 m:

```bash
ros2 topic pub --once /depo_state std_msgs/msg/String '{data: activate}'
# Send separately when ready to close:
ros2 topic pub --once /depo_state std_msgs/msg/String '{data: deactivate}'
```

Extraction lowers/digs on `activate`, raises on `deactivate`, and stops both
motors on `stop`. Keep publishing the requested state to update speed/endpoint
choices; stop that publisher before sending another state:

```bash
ros2 topic pub -r 10 /extraction_state std_msgs/msg/String '{data: activate}'
# After Ctrl+C, use deactivate to raise, or stop:
ros2 topic pub --once /extraction_state std_msgs/msg/String '{data: stop}'
```

## Notes

- Extraction coordinates: top 0 m, bottom -0.20 m; digging threshold -0.10 m.
- Current script speeds: transit 0.05 m/s, digging 0.01 m/s, chain 2 rad/s; the transit request exceeds the URDF's declared 0.03 m/s limit.
- Feedback starts the chain below the digging threshold but does not independently switch slide speed or stop it; those decisions run on state messages.
- Stopping a publisher does not clear a velocity request; explicitly send `stop`.
- Neither script starts automatically in the simulation launches; avoid competing direct commands to the same motors.
- Deposition has no `stop` state or completion feedback; extraction has no feedback-loss timeout.
- The package manifest omits dependencies found by CMake (`rclcpp`, `std_msgs`, `sensor_msgs`, `geometry_msgs`); ensure they are installed.
