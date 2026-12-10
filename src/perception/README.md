# perception

## Programs and launch files

| Program / launch | What it does | Run |
| --- | --- | --- |
| `apriltag_detection.launch.py` | Starts image rectification and AprilTag detection with camera-to-tag TF. | `ros2 launch perception apriltag_detection.launch.py` |
| `tag_observer` | Publishes each detected tag's pose relative to the robot. | Started by the launch below. |
| `tag_observation.launch.py` | Loads observer settings and starts `tag_observer`. | `ros2 launch perception tag_observation.launch.py` |
| `depth_observation.launch.py` | Attempts to start a depth-to-point-cloud observer. | Currently unavailable: `depth_observer` source/executable is missing. |

## Build and camera

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to perception
source install/setup.bash
```

Start a physical camera before detection, in another sourced terminal:

```bash
ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=camera camera_name:=top_camera \
  enable_color:=true enable_depth:=false
```

## Topics

| Program | Input | Output |
| --- | --- | --- |
| Rectifier | `/camera/top_camera/color/image_raw` (`Image`), `/camera/top_camera/color/camera_info` (`CameraInfo`) | `/image_rect` (`sensor_msgs/msg/Image`) |
| AprilTag detector | `/image_rect` and colour calibration | `/detections` (`apriltag_msgs/msg/AprilTagDetectionArray`), camera optical frame → `tag_0` on `/tf` |
| Tag observer | `/detections`, robot-camera/tag TF | `/perception/tag/observations` (`perception/msg/TagObservationArray`) |

## Notes

- `config/apriltag.yaml` currently selects tag ID 0, family `36h11`, size 0.16 m.
- The observer needs robot-to-camera TF and defaults to `base_link` output.
- Observer launch arguments: `base_frame`, `detections_topic`, `observations_topic`, `use_sim_time` (default false).
- The detector expects physical-camera topics; it does not automatically consume Gazebo `/top_camera/image`.
- `msg/TagObservation*.msg` define the observation messages; the observer publishes observations, not the robot's field pose.
- `depth_processing.hpp` and `observation_cloud.hpp` are depth helpers, not installed programs.
- Use [apriltag_localization](../apriltag_localization/README.md) for field pose or [start](../start/README.md) for the combined camera/simulation launch.
