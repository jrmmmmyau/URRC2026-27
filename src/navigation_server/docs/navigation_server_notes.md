# Planning and map verification

## Data flow

```text
/map + /goal + /odom
         |
         v
map_verifier_server -- PlanPath request --> navsrv
         ^                                  |
         |                                  v
         +----------- /plan       /plan + /waypoints + /path_planning
                                            |
                                            v
                                     cmd_vel_publisher
                                            |
                                         /cmd_vel
```

`navsrv` provides `plan_path`. Requests contain the occupancy grid and start/goal
Pose2D values; responses contain the path and corner waypoints. Planning also
publishes `/plan`, `/waypoints`, and the `/path_planning` flag. Failed planning
publishes empty paths so a previous plan is not followed indefinitely.

The verifier watches maps, goals, odometry, and the current plan. It requests a
new plan when needed and checks the existing path against the shared costmap.
It is primarily a subscriber and planning-service client, so an absence of
outgoing topic arrows in a graph is expected.

## Source map

- `src/planning/navigation_server.cpp`: ROS planning service and path publication.
- `src/planning/map_verifier_server.cpp`: validation and replanning decisions.
- `include/navigation_server/planning/astar.hpp`: eight-connected A*, turn penalty,
  start-cell snapping, and corner-waypoint extraction.
- `include/navigation_server/planning/costmap.hpp`: obstacle clearance, grayscale
  cost, unknown-space policy, and inflation costs. No ROS dependency.
- `include/navigation_server/planning/costmap_params.hpp`: shared ROS parameter
  declarations for planner and verifier.

Planner/verifier costmap parameters must match. Their existing defaults remain
in `costmap::Params`; A* defaults remain in `astar::Params`.

## Custom map encoding

The interactive PGM tools use `0` for occupied, `254` for free, `255` for unknown,
and `1..253` for intermediate grayscale. `test_map_publisher` converts this into
the custom grid byte encoding consumed by the costmap: `0` free, `254` occupied,
and `-1` unknown, with other bytes representing intermediate occupancy. Signed
int8 storage wraps bytes above 127; the shared costmap decodes them explicitly.
This differs from the standard ROS OccupancyGrid 0..100 convention.
