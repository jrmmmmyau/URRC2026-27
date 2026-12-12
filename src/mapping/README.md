# mapping

Builds depth-based maps; the 3D test uses AprilTag localization to accumulate voxels in `map`.

## Programs and launch files

| Program / launch | What it does | Run |
| --- | --- | --- |
| `mapping_3d_node` | Integrates depth using `/tag_pose`, publishes voxels and camera localization TF. | `ros2 run mapping mapping_3d_node` |
| `mapping_2d_node` | Builds a camera-relative occupancy grid from the middle depth-image row; does not use AprilTag localization. | `ros2 run mapping mapping_2d_node` |
| `apriltag_mapping.launch.py` | Starts one physical RealSense with color/depth sync, image rectification, tag detection, observation, localization and the 3D mapper. | See below. |

## Build and run

From the repository root, with ROS 2 Jazzy, RealSense, AprilTag, image processing, OpenCV/cv_bridge and RViz dependencies installed:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to mapping apriltag_localization perception
source install/setup.bash
ros2 launch mapping apriltag_mapping.launch.py \
  localization_config:="$(ros2 pkg prefix apriltag_localization)/share/apriltag_localization/config/localization camera.yaml"
```

The config override matches the committed filename `localization camera.yaml`; the launch currently defaults to `localization_camera.yaml` instead. Source ROS and the workspace in every terminal.

The combined launch already starts the camera and 3D mapper. The standalone mapper commands above need their input publishers running separately.

## Topics and TF

| Direction | Topic | Type / frame |
| --- | --- | --- |
| Input, both mappers | `/camera/camera/depth/image_rect_raw` | `sensor_msgs/msg/Image`; 16-bit millimetres or 32-bit float metres |
| Input, both mappers | `/camera/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo`; depth calibration |
| Input, 3D | `/tag_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped`; camera pose in `map` |
| Output, 3D | `/voxel_map` | `visualization_msgs/msg/Marker`; occupied voxel cubes in `map`, 2 Hz |
| Output, 3D | `/tf` | `map` → `camera_link`, broadcast on accepted pose updates |
| Output, 2D | `/occupancy_grid` | `nav_msgs/msg/OccupancyGrid`; `scan_plane` |

The RealSense publishes camera-link/optical TF; the detector adds `camera_color_optical_frame` → `tag_0`. The localizer calculates the camera pose, and the 3D mapper broadcasts it to connect the camera/tag tree to `map`.

## RViz and checks

- For 3D, set Fixed Frame to `map`, add a **Marker** display on `/voxel_map`, and add **TF** to see the camera and tag frames.
- For the standalone 2D test, use Fixed Frame `scan_plane` and a **Map** display on `/occupancy_grid`; this test assumes a stationary camera.
- Keep tag 0 visible while mapping. Confirm localization reports `Loaded 1 tag(s) into the map.`

```bash
ros2 topic echo /tag_pose --once
ros2 run tf2_ros tf2_echo map camera_link
```

## Notes

- The camera test uses `base_frame=camera_link`. Launch arguments also include `localization_config`, `tag_frame_prefix=tag_` and `color_profile=848x480x30`. The mapper's broadcast child frame is hard-coded to `camera_link`.
- Tag 0 is configured at `(0, 0, 0)` with zero rotation, making the tag frame the map reference. Detection expects family `36h11` and a 0.16 m tag; update detector/localization configs to match your setup.
- Depth frames require valid calibration, nonzero pose/depth timestamps and an absolute timestamp difference of at most 0.2 s. Stale poses stop new integration even though `/voxel_map` keeps publishing the accumulated map.
- The fixed 3D grid uses 5 cm voxels: X/Y range `[-5, 5)` m, Z range `[-1.5, 1.5)` m. The camera must be inside these bounds; depth range is limited to 8 m.
- RViz only shows cells with danger ≥ 40 and confidence ≥ 3; an empty marker can mean no accepted frames or no cells passing this filter.
- Maps accumulate until the mapper restarts. The 3D output is an RViz marker; saving/exporting a full voxel map and feeding it to navigation are not implemented. The depth-to-camera-link conversion currently assumes coincident origins.
