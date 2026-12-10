# apriltag_localization

## Programs

| Program / file | What it does | Run |
| --- | --- | --- |
| `tag_localizer` | Estimates the robot's field pose from tag observations and known tag positions. | Started by the launch below. |
| `apriltag.launch.py` | Loads localization settings and starts `tag_localizer`. | `ros2 launch apriltag_localization apriltag.launch.py` |
| `apriltag.m` | Plots recorded pose CSV data offline. | Open and run in MATLAB. |

## Build

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to apriltag_localization
source install/setup.bash
```

## Topics

| Direction | Topic | Type / frame |
| --- | --- | --- |
| Input | `/perception/tag/observations` | `perception/msg/TagObservationArray`; default `base_link` |
| Output | `/tag_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped`; default `map` |

## Notes

- Start camera, detection and [tag observation](../perception/README.md) separately, or use `start/apriltag_test.launch.py` for the combined setup.
- Set actual field tag positions in `config/localization.yaml`; all `tag_*` lists must have equal length.
- Launch arguments: `base_frame=base_link`, `observations_topic=/perception/tag/observations`, `use_sim_time=false`.
- The node's direct input name is `tag/observations`; the launch remaps it to the topic above.
- Does not publish localization TF or fuse odometry; the translation jump threshold defaults to 0.1 m.
