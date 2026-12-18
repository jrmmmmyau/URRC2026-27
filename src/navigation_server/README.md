# navigation_server

A* planning, map verification/replanning, and path following for the rover.
The package name, executable names, topics, and `PlanPath` service are preserved.

## Layout

```text
include/navigation_server/
  planning/                 ROS-independent A* and costmap; ROS parameter loader
  control/                  Controller declaration and existing tuning constants
src/
  planning/                 Planning service and map verifier nodes
  control/                  Node callbacks, pure pursuit, and waypoint controller
  tools/                    Standalone map publisher and service client
  testing/                  Interactive test-map publisher and fake robot
srv/                        PlanPath.srv
launch/                     Core launch plus compatible test entry points
config/                     Installed RViz configuration
maps/                       PGM map assets
tools/                     Tkinter map editor and generator
test/                      Automated ROS-independent planning checks
docs/                      Architecture, controller, and limitations
legacy/                    Retained earlier C++/Python implementations; not built
```

## Build and test

From the workspace root, after sourcing ROS 2:

```bash
colcon build --packages-up-to navigation_server
source install/setup.bash
colcon test --packages-select navigation_server
colcon test-result --verbose
```

The planning test can also run without ROS:

```bash
c++ -std=c++17 -I src/navigation_server/include \
  src/navigation_server/test/test_planning.cpp -o /tmp/test_navigation_planning
/tmp/test_navigation_planning
```

## Launch entry points

| Launch file | Starts |
| --- | --- |
| `navigation.launch.py` | Planner, verifier, controller |
| `navigation_no_cmdvel.launch.py` | Planner and verifier |
| `nav_test.launch.py` | Navigation, fake robot odometry, identity map-to-odom TF, RViz |
| `nav_test_with_odom.launch.py` | Navigation, identity map-to-odom TF, RViz; uses external odometry |

All entries that start the controller accept `pure_pursuit:=false` to select the
existing stop-and-turn waypoint controller. The default remains `true`.
`navigation.launch.py` also accepts `publish_cmd_vel:=false`.
Both test launch files accept `rviz_config:=/absolute/path/to/config.rviz`.

For the existing Gazebo/IMU workflow, run each command in a separate terminal:

```bash
ros2 launch start sim.launch.py
ros2 launch navigation_server nav_test_with_odom.launch.py pure_pursuit:=false
ros2 run navigation_server test_map_publisher
```

Enter `map1 200 200` in the test-map publisher terminal to select the map and goal.
The interactive publisher stays separate so it can read terminal input. Use
`nav_test.launch.py` for fake-robot testing without Gazebo or an external odometry
publisher. The external-odometry test keeps RViz on simulation time, as before.

## Nodes and tools

| Executable | Role |
| --- | --- |
| `navsrv` | Provides `/plan_path`; publishes `/plan`, `/waypoints`, `/path_planning` |
| `map_verifier_server` | Watches `/map`, `/goal`, `/odom`, and `/plan`; requests planning/replanning |
| `cmd_vel_publisher` | Follows the path using the selected controller; publishes `/cmd_vel` |
| `test_map_publisher` | Interactive map/goal selection and `/goal_marker` publishing |
| `cmd_vel_test_publisher` | Fake robot that integrates velocity commands into `/odom` |
| `map_publisher` | Simple standalone PGM publisher; defaults to installed `maps/map2.pgm` |
| `plan_client` | Standalone planning-service client; see its command-line usage |

Override the standalone map path with:

```bash
ros2 run navigation_server map_publisher --ros-args -p map_file:=/absolute/path/map.pgm
```

For the interactive map workflow, use `test_map_publisher`: it supports the custom
map encoding described in [the architecture notes](docs/navigation_server_notes.md).
The simple map publisher and older service client retain their previous behavior.
The client publishes a PoseStamped `/goal`; the verifier expects Pose2D, so use
these as separate workflows rather than running both goal publishers together.

Map editing tools run directly from the source checkout:

```bash
python3 src/navigation_server/tools/pgm_map_editor.py
python3 src/navigation_server/tools/map_generator.py
```

They require Python with Tkinter and are also installed under the package share
folder's `tools/` directory. Map assets and their contents are unchanged.

See [controller notes](docs/controller.md), [limitations](docs/limitations.md), and
[retained older implementations](legacy/README.md) for further details.
