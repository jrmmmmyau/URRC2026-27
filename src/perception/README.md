# perception

Converts camera detections into robot-relative tag observations. AprilTag image
processing runs through external `image_proc` and `apriltag_ros` programs; the
package's own installed executable is `tag_observer`.

## Programs and launch files

| File / executable | What it does |
| --- | --- |
| `launch/apriltag_detection.launch.py` | Starts `image_proc/rectify_node` and `apriltag_ros/apriltag_node`. Rectifies colour images, detects configured tags and publishes detections and camera-to-tag TF. It does not start the camera, Gazebo or localization. |
| `src/tag_observer.cpp` → `tag_observer` | On each detection array, looks up `base_link` → `tag_<id>` at the detection timestamp and publishes robot-relative transforms with tag IDs. Missing transforms are skipped. Publishes an array even when no observations succeed. |
| `launch/tag_observation.launch.py` | Starts `tag_observer`, loads `config/tag_observer.yaml`, and remaps its input/output topics. |
| `launch/depth_observation.launch.py` | Refers to `perception/depth_observer`, but that executable is **not built in this branch** and its source file is absent. This launch is currently incomplete. |
| `include/perception/depth_processing.hpp` | Header-only depth sampling: projects a selected image row into camera-space XYZ points and drops invalid/out-of-range depths. It is a helper, not a running ROS node. |
| `include/perception/observation_cloud.hpp` | Serializes those XYZ points into a FLOAT64 `PointCloud2` layout. No installed node currently invokes it. |

## Interfaces

| Stage | Input | Output |
| --- | --- | --- |
| Rectification | `/camera/top_camera/color/image_raw`, `/camera/top_camera/color/camera_info` (`Image`, `CameraInfo`) | `/image_rect` (`sensor_msgs/msg/Image`) |
| AprilTag detector | `/image_rect` and colour calibration | `/detections` (`apriltag_msgs/msg/AprilTagDetectionArray`) and camera optical frame → `tag_0` TF |
| Tag observer launch | `/detections` plus robot-to-camera and camera-to-tag TF | `/perception/tag/observations` (`perception/msg/TagObservationArray`), default frame `base_link` |

`msg/TagObservation.msg` contains a tag ID and `geometry_msgs/Transform`.
`msg/TagObservationArray.msg` contains a header (original detection timestamp,
output robot frame) and an observation array. Observation translation is in
metres, rotation is an x/y/z/w quaternion; order follows detections and repeated
IDs are preserved. The observer publishes messages, not an additional TF.

The detector's parent optical frame comes from the camera image header. The
observer needs the mounting TF connecting its output frame to that camera.
This package does not estimate the robot's field pose; that belongs to
[apriltag_localization](../apriltag_localization/README.md).

## Build and run with a real camera

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to perception
source install/setup.bash
```

Run the following in separate sourced terminals:

```bash
# Camera only; no Gazebo required for detection.
ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=camera camera_name:=top_camera \
  enable_color:=true enable_depth:=false
```

```bash
# Rectification and camera-to-tag TF.
ros2 launch perception apriltag_detection.launch.py
```

```bash
# Optional: robot-relative observations, once robot-to-camera TF is available.
ros2 launch perception tag_observation.launch.py
```

For the combined Gazebo + physical RealSense + detector + observer + localization
setup, build `start` and run `ros2 launch start apriltag_test.launch.py`. That
launch requires a physical RealSense; choose either combined or separate launches
so you do not start duplicate detectors.

The simulation's `/top_camera/image` topics are different from the physical
camera topics hard-coded in `apriltag_detection.launch.py`. Starting the
simulation alone does not make this detector consume the simulated images.

## Configuration and checks

`config/apriltag.yaml` currently selects family `36h11`, ID `0`, frame `tag_0`,
size **0.16 m**, Hamming limit 0 and PnP pose estimation. Change this file to match
your printed tag. Raw camera topics are remapped in the detector launch.

| Observer launch argument | Default | Meaning |
| --- | --- | --- |
| `base_frame` | `base_link` | Output/lookup reference frame |
| `detections_topic` | `/detections` | Detection array input |
| `observations_topic` | `/perception/tag/observations` | Prepared observation output |
| `use_sim_time` | `false` | Use `/clock` instead of wall time |

`config/tag_observer.yaml` also sets `tag_frame_prefix: tag_` and
`tf_timeout: 0.1` seconds. Set clocks consistently with the camera and TF sources.
A zero detection timestamp requests the latest available transform.

```bash
ros2 topic echo /detections --once
ros2 run tf2_ros tf2_echo base_link tag_0
ros2 topic echo /perception/tag/observations --once
```

For camera-only TF, replace `base_link` in `tf2_echo` with the actual optical
frame in the image header. Empty observation arrays with valid detections usually
mean the expected TF or configured output frame is missing at the measurement
time. The depth YAML/launch remain reference material rather than a working
cloud publisher in the current build.
