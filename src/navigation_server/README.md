# navigation_server

Custom occupancy-grid navigation: builds a clearance costmap, plans with A*,
checks whether map changes block the remaining path, and converts a path into
robot velocity requests. This is not a Nav2 configuration or a live mapping node.

## Installed programs

| Executable | Source | What it does |
| --- | --- | --- |
| `navsrv` | `src/navigation_server.cpp` | Provides `/plan_path`. Builds a costmap from the map in each request, runs 8-connected A* with turn penalties, and publishes the dense `/plan`, corner `/waypoints`, and `/path_planning` status. Publishes empty paths on planning failure. |
| `map_verifier_server` | `src/map_verifier_server.cpp` | Watches `/map`, `/goal`, `/odom` and `/plan`; requests a plan for a goal, and replans when enough map changes affect the remaining path. Keeps one request in flight and queues another when needed. |
| `cmd_vel_publisher` | `src/cmd_vel_publisher.cpp` | Runs a 10 Hz path follower using odometry, plan, waypoints and planner status. Publishes `/cmd_vel`; parameter `pure_pursuit=true` selects curvature following, false selects the older turn/drive waypoint state machine. |
| `cmd_vel_test_publisher` | `src/cmd_vel_test_publisher.cpp` | Despite its name, this is a fake robot: integrates received `/cmd_vel` into synthetic `/odom` at 10 Hz for navigation tests without Gazebo. |
| `test_map_publisher` | `src/test_map_publisher.cpp` | Interactive terminal tool: loads a named PGM from installed `maps/`, then publishes `/map`, a `Pose2D` `/goal` and `/goal_marker`. Accepts `help` and `quit`. |
| `map_publisher` | `src/map_publisher.cpp` | Publishes a fixed PGM map every second. Currently opens a hard-coded developer path; use `test_map_publisher` for a portable map source. |
| `plan_client` | `src/plan_client.cpp` | One-shot CLI service client taking four coordinates. Waits for `/map` and `/plan_path`, sends the request, and republishes the returned `/plan`, plus `/start` and `/goal` as `PoseStamped`. |

Only the seven executables above are installed as ROS programs. Supporting code:

| File | Purpose |
| --- | --- |
| `include/costmap.hpp` | ROS-independent clearance, inflation, gray-cell and unknown-space costs |
| `include/costmap_params.hpp` | Declares the same costmap parameters on planner and verifier |
| `include/astar.hpp` | A* search, nearest-free start snapping and corner waypoint extraction |
| `srv/PlanPath.srv` | Planning request/response interface |
| `maps/pgm_map_editor.py` | Tkinter PGM editor with UR_MAP_V2 free/occupied/unknown values; run directly with Python |
| `maps/map_generator.py` | Older Tkinter grayscale map painter/generator |
| `scripts/map_publisher.py`, `scripts/plan_client.py` | Older Python counterparts; not installed as `ros2 run` executables; map publisher requires Pillow and a developer-specific file path |
| `new stuff temp folder/*.cpp` | Old planner/verifier and costmap experiments; not built by CMake |

## Interfaces

| Topic / service | Type | Producer → consumer |
| --- | --- | --- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Map source → verifier/client; included in planning request |
| `/goal` | `geometry_msgs/msg/Pose2D` in the interactive workflow | Test map publisher → verifier |
| `/odom` | `nav_msgs/msg/Odometry` | Fake robot or external odometry → verifier/follower |
| `/plan_path` service | `navigation_server/srv/PlanPath` | Verifier/client → `navsrv` |
| `/plan`, `/waypoints` | `nav_msgs/msg/Path` | Planner → verifier/follower/RViz |
| `/path_planning` | `std_msgs/msg/Bool` | Planner → follower |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Follower → fake robot or swerve driver |
| `/goal_marker` | `visualization_msgs/msg/Marker` | Test map publisher → RViz |

The service request contains `start` and `goal` (`Pose2D`) plus the complete
`OccupancyGrid`; response contains `plan` and `waypoints` (`Path`). Coordinates
are metres, headings radians. The planner uses XY map origin and resolution;
it does not transform a rotated map or reconcile `/odom` with `/map` through TF.
Provide odometry and goals in compatible coordinates. Test launches use an
identity `map` → `odom` transform as a visualization assumption.

`plan_client` publishes `/goal` as **PoseStamped**, while the verifier's `/goal`
input is **Pose2D**. Treat it as a separate service test; do not rely on its goal
publication to drive the interactive verifier workflow.

## Build

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to navigation_server
source install/setup.bash
```

Source ROS and the workspace in every terminal. RViz and `tf2_ros` must also be
installed for the visualization launch files.

## Test without Gazebo

In separate terminals:

```bash
# Planner, verifier and path follower.
ros2 launch navigation_server navigation.launch.py
```

```bash
# Synthetic robot odometry; do not run with another /odom source.
ros2 run navigation_server cmd_vel_test_publisher
```

```bash
# Interactive map/goal entry.
ros2 run navigation_server test_map_publisher
```

In the map publisher's terminal, enter `help`, then a command such as:

```text
map1 200 200
```

This loads `map1.pgm` and sends goal (200, 200) metres. Choose coordinates inside
the selected map and outside inflated obstacles. Maps use 1 m/cell in the current
loader; `UR_MAP_V2` encoding reserves 255 for unknown and 254 for free. The map
publisher uses reliable transient-local QoS so late compatible subscribers can
receive its map and goal. Rebuild after editing source maps, because it loads
from the installed share directory.

Fake robot parameters are `robot_x=15.5`, `robot_y=15.5`, `yaw_degrees=0.0`:

```bash
ros2 run navigation_server cmd_vel_test_publisher --ros-args \
  -p robot_x:=10.0 -p robot_y:=10.0 -p yaw_degrees:=0.0
```

## Launch choices and Gazebo odometry

| Launch file | Components / assumptions |
| --- | --- |
| `navigation.launch.py` | Planner + verifier + follower; requires external `/map`, `/goal`, `/odom` |
| `navigation_no_cmdvel.launch.py` | Planner + verifier only, for planning tests without motion requests |
| `nav_test.launch.py` | Navigation + fake robot + identity map/odom TF + RViz; RViz path points to missing/uninstalled `config/navigation_test.rviz` |
| `nav_test_with_odom.launch.py` | Navigation + identity map/odom TF + RViz, using external `/odom`; `pure_pursuit` argument defaults true |

For Gazebo, build `start`, then run `ros2 launch start sim.launch.py` and
`ros2 launch navigation_server nav_test_with_odom.launch.py pure_pursuit:=false`
in separate terminals, plus `test_map_publisher`. Do not start the fake robot
on the same `/odom`. The with-odom launch opens
`~/URRC2026-27/rviz/nav_odom.rviz`; adjust that source path if your checkout lives
elsewhere. `start/nav_odom.py` combines these but currently hard-codes the older
controller (`pure_pursuit=false`) regardless of its outer argument.

For a direct planner service test, use separate terminals and a running map
source:

```bash
ros2 run navigation_server navsrv
```

```bash
ros2 run navigation_server plan_client 15.5 15.5 200 200
```

The standalone client prints an outdated Python usage string on invalid args,
but the installed executable is the C++ `plan_client` command above. Its raw
argument count expects exactly four numbers.

## Settings and limits

Planner/verifier costmap parameters must agree:

| Parameter | Default |
| --- | --- |
| `robot_radius`, `safety_margin` | 2.5 m, 0.1 m |
| `inflation_radius`, `inflation_scale`, `cost_decay` | 1.5 m, 10.0, 3.0 |
| `occupied_threshold`, `gray_weight` | 65, 2.0 |
| `allow_unknown`, `unknown_cost` | true, 3.0 |

Planner-only parameters: `turn_cost=10.0`, `max_start_snap_cells=40`.
Verifier parameters: `start_heading=0.0`, `goal_heading=0.0`. The verifier checks
changes after at least 20 cells differ by at least 30 occupancy units (or change
between known/unknown). These thresholds are source constants.

The 2.5 m default radius is a test-map setting, much larger than the robot URDF.
The follower also has compiled test constants including 5 m/s maximum speed,
0.5 rad/s turn speed and 0.1 m goal-distance threshold. Review them against the
actual robot/map scale before treating the launch as a hardware navigation setup.
There is no live depth-to-map component supplied by this package.

```bash
ros2 service type /plan_path
ros2 topic echo /path_planning --once
ros2 topic echo /plan --once
ros2 topic echo /cmd_vel --once
```

A stationary follower needs valid odometry, nonempty plan/waypoints and planner
status. Planning failure deliberately clears paths. Existing source notes in
`docs/` describe older experiments; the executable list and interfaces here are
based on the current CMake and sources.
