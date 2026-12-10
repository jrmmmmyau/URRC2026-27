# navigation_server

## Programs

| Program | What it does | Run |
| --- | --- | --- |
| `navsrv` | Plans a path through an occupancy map using A*. | `ros2 run navigation_server navsrv` |
| `map_verifier_server` | Requests plans for goals and replans when map changes block the remaining path. | `ros2 run navigation_server map_verifier_server` |
| `cmd_vel_publisher` | Follows the planned path by publishing robot velocity commands. | `ros2 run navigation_server cmd_vel_publisher` |
| `cmd_vel_test_publisher` | Simulates robot odometry from velocity commands without Gazebo. | `ros2 run navigation_server cmd_vel_test_publisher` |
| `test_map_publisher` | Loads a selected PGM map and publishes a goal entered in the terminal. | `ros2 run navigation_server test_map_publisher` |
| `map_publisher` | Repeatedly publishes one fixed map from a hard-coded file path. | `ros2 run navigation_server map_publisher` |
| `plan_client` | Requests one path using four start/goal coordinates. | `ros2 run navigation_server plan_client 15.5 15.5 200 200` |

## Launch files

| Launch file | What it does | Run |
| --- | --- | --- |
| `navigation.launch.py` | Starts planner, verifier and path follower. | `ros2 launch navigation_server navigation.launch.py` |
| `navigation_no_cmdvel.launch.py` | Starts planner and verifier without driving commands. | `ros2 launch navigation_server navigation_no_cmdvel.launch.py` |
| `nav_test.launch.py` | Starts navigation with fake odometry, map/odom TF and RViz. | `ros2 launch navigation_server nav_test.launch.py` |
| `nav_test_with_odom.launch.py` | Starts navigation and RViz using an existing odometry source. | `ros2 launch navigation_server nav_test_with_odom.launch.py pure_pursuit:=false` |

## Build and quick test

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to navigation_server
source install/setup.bash
```

In separate sourced terminals, for a test without Gazebo:

```bash
ros2 launch navigation_server navigation.launch.py
ros2 run navigation_server cmd_vel_test_publisher
ros2 run navigation_server test_map_publisher
```

In the map publisher terminal, enter `help`, then e.g. `map1 200 200` to load
`map1.pgm` and send goal (200, 200) m; choose a valid goal within the selected map.

## Inputs and outputs

| Program | Input | Output |
| --- | --- | --- |
| `navsrv` | `/plan_path` service: `Pose2D` start/goal and `OccupancyGrid` map | `/plan`, `/waypoints` (`nav_msgs/msg/Path`), `/path_planning` (`std_msgs/msg/Bool`); service returns paths |
| `map_verifier_server` | `/map` (`OccupancyGrid`), `/goal` (`Pose2D`), `/odom` (`Odometry`), `/plan` (`Path`) | Requests to `/plan_path` (`navigation_server/srv/PlanPath`) |
| `cmd_vel_publisher` | `/odom`, `/plan`, `/waypoints`, `/path_planning` | `/cmd_vel` (`geometry_msgs/msg/Twist`) |
| `cmd_vel_test_publisher` | `/cmd_vel` | `/odom` (`nav_msgs/msg/Odometry`) |
| `test_map_publisher` | Terminal map name and goal coordinates | `/map`, `/goal` (`geometry_msgs/msg/Pose2D`), `/goal_marker` (`visualization_msgs/msg/Marker`) |
| `map_publisher` | Hard-coded PGM file | `/map` (`nav_msgs/msg/OccupancyGrid`) |
| `plan_client` | CLI coordinates, `/map`, `/plan_path` response | `/plan`, `/start` and `/goal` (`geometry_msgs/msg/PoseStamped`) |

## Notes

- Supply map, goal and odometry separately; the ordinary navigation launches do not start a map publisher.
- Use fake odometry **or** Gazebo/hardware odometry, not both on `/odom`.
- `pure_pursuit` defaults true on the follower and with-odom launch; false selects the older turn/drive controller.
- `nav_test.launch.py` references missing `config/navigation_test.rviz`; with-odom uses `~/URRC2026-27/rviz/nav_odom.rviz`.
- `plan_client` publishes `/goal` as `PoseStamped`, whereas the verifier expects `Pose2D`; use it as a separate service test.
- Map/goal/odometry coordinates must agree; test launches assume identity `map` → `odom`.
- `map_publisher` uses a developer-specific path; `test_map_publisher` loads installed maps and is the portable option.
- Defaults are test-scale: robot radius 2.5 m, follower maximum speed 5 m/s; review before using with the actual robot.
- Fake robot parameters: `robot_x=15.5`, `robot_y=15.5`, `yaw_degrees=0`.
- `maps/pgm_map_editor.py` and `maps/map_generator.py` are standalone Tkinter map tools; run with `python3`.
- Python files under `scripts/` are older alternatives, not installed executables; C++ files under `new stuff temp folder/` are unbuilt experiments.
