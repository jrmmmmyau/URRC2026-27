# apriltag_localization

Estimates robot pose in a known field frame from robot-relative AprilTag
observations. It does not process camera images or run the AprilTag detector.

## Program and data flow

`src/tag_localizer.cpp` builds `tag_localizer`:

```text
perception/tag_observer → /perception/tag/observations
    + known map-to-tag poses from YAML
    → tag_localizer → /tag_pose
```

For each known observed tag it computes
`map_to_base = map_to_tag * inverse(base_to_tag)` and publishes a pose. Multiple
tags can produce multiple messages per observation array; estimates are not
averaged or fused. Unknown tag IDs are ignored, and arrays whose header frame
differs from the configured `base_frame` are rejected.

| Direction | Topic | Type / frame |
| --- | --- | --- |
| Launch input | `/perception/tag/observations` | `perception/msg/TagObservationArray`; default header frame `base_link` |
| Output | `/tag_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped`; default header frame `map` |

The node's unremapped input is `tag/observations`; the launch remaps it to the
public observation topic above. Output keeps the measurement timestamp. This
node does **not** broadcast `map` → `odom`, integrate odometry or fuse IMU data.

## Build and launch

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to apriltag_localization
source install/setup.bash
ros2 launch apriltag_localization apriltag.launch.py
```

The launch starts only `tag_localizer`. Camera, detector, robot mounting TF and
[perception's tag observer](../perception/README.md) must already be running.
For a combined physical-camera/simulation test, build `start` and use
`ros2 launch start apriltag_test.launch.py` instead of launching duplicates.

| Launch argument | Default |
| --- | --- |
| `base_frame` | `base_link` |
| `observations_topic` | `/perception/tag/observations` |
| `use_sim_time` | `false` |

Example with simulated measurements and TF:

```bash
ros2 launch apriltag_localization apriltag.launch.py use_sim_time:=true
```

## Known tag map and filtering

Edit `config/localization.yaml` before building/installing the package:

| Parameter | Current value / purpose |
| --- | --- |
| `map_frame`, `base_frame` | `map`, `base_link` |
| `position_stddev`, `angle_stddev` | Both 0.05; squared to fill diagonal position/angular covariance |
| `move_threshold` | 0.1 m; suppresses publication of jumps larger than this between candidate translations |
| `tag_ids` | `[0]` |
| `tag_x`, `tag_y`, `tag_z` | `[0.0]` for the known tag's field position in metres |
| `tag_roll`, `tag_pitch`, `tag_yaw` | `[-1.5708]`, `[0.0]`, `[-1.5708]`, in radians |

All `tag_*` arrays must have the same length or startup fails. Replace the
example tag pose with your measured field coordinates. The jump filter still
updates its internal reference to a rejected candidate; it is a simple rejection
rule, not a persistent outlier filter. Orientation jumps are not thresholded.

```bash
ros2 topic echo /perception/tag/observations --once
ros2 topic echo /tag_pose --once
```

`apriltag.m` is an offline MATLAB plotting helper for logged pose CSV files. It
is not built or installed as a ROS node. Keep log file paths in that script
consistent with your own recordings. `/tag_pose` is a measurement source; another
component must consume it if you want a fused navigation pose.
