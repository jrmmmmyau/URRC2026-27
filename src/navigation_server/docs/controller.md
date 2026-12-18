# Path-following controller

`cmd_vel_publisher` subscribes to `/odom`, `/plan`, `/waypoints`, and
`/path_planning`, and publishes `/cmd_vel`.

## Source map

- `include/navigation_server/control/cmd_vel_publisher.hpp`: class declaration,
  subscriptions, publishers, path state, and controller state.
- `include/navigation_server/control/controller_constants.hpp`: existing tuning
  constants, including speed, acceleration, lookahead, and heading thresholds.
- `src/control/cmd_vel_publisher.cpp`: constructor, callbacks, controller selection.
- `src/control/pure_pursuit_controller.cpp`: `pure_pursuit_controller()`.
- `src/control/waypoint_controller.cpp`: `waypoint_controller()`, the existing
  waypoint/stop-and-turn implementation.
- `src/control/cmd_vel_publisher_node.cpp`: executable entry point.

The `pure_pursuit` parameter selects pure pursuit when true (default) and the
waypoint controller when false. Both implementations stop their command output
when planning is active or required inputs are missing. The waypoint controller
also handles corner turns and final goal heading.

This reorganization moves method bodies without changing their calculations,
thresholds, timer behavior, or state transitions. In particular, the existing
progress-based startup speed, corrective-turn speed reset, and fixed controller
timestep remain. Steering alignment and wheel commands belong to the separate
`driver` package; there is currently no driver-ready feedback connection here.
