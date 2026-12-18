# mapping

Builds depth-based maps; the 3D test uses AprilTag localization to accumulate voxels in `map`.

## Programs and launch files

| Program / launch | What it does | Run |
| --- | --- | --- |
| `mapping_3d_node` | Integrates depth using `/tag_pose`, publishes voxels and camera localization TF. | `ros2 run mapping mapping_3d_node` |
| `mapping_2d_node` | Builds a camera-relative occupancy grid from the middle depth-image row; does not use AprilTag localization. | `ros2 run mapping mapping_2d_node` |
| `apriltag_mapping.launch.py` | Starts one physical RealSense with color/depth sync, image rectification, tag detection, observation, localization and the 3D mapper. | See below. |
| `apriltag_mapping_gazebo.launch.py` | Starts Gazebo with the robot, RGB-D camera, tag board, localization, mapper, driver and RViz. | `ros2 launch mapping apriltag_mapping_gazebo.launch.py` |

## Build and run

From the repository root, with ROS 2 Jazzy, RealSense, AprilTag, image processing, OpenCV/cv_bridge and RViz dependencies installed:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to mapping apriltag_localization perception
source install/setup.bash
ros2 launch mapping apriltag_mapping.launch.py
```

The physical launch loads `apriltag_localization/config/localization_camera.yaml`. Source ROS and the workspace in every terminal.

The combined launch already starts the camera and 3D mapper. The standalone mapper commands above need their input publishers running separately.

## Gazebo test

With ROS 2 Jazzy / Gazebo Harmonic, install workspace dependencies and build from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to mapping
source install/setup.bash
ros2 launch mapping apriltag_mapping_gazebo.launch.py
```

This uses the robot's existing forward RGB-D camera at 1280×720, 10 Hz and zero image noise. The test world has a floor, two blocks, a ramp and an upright tag36h11 ID 0 board on the wall. Its black-border width is **0.40 m** (white margin excluded). The dedicated `config/apriltag_gazebo.yaml` matches that size; the physical detector still uses 0.16 m.

The map uses Gazebo world coordinates (Z up): tag center `(3, 0, 0.8)` m, with its normal facing −X. `config/localization_gazebo.yaml` matches that board. The robot starts near `(0, 0, 0)`, looking toward it. Tag pose is estimated from rendered images; Gazebo ground-truth pose is not supplied to localization or mapping. The board uses black/white geometry, so no texture downloads or resource paths are needed.

The launch bridges `/camera/image`, `/camera/depth_image` and `/camera/camera_info` to the `/camera/camera/...` topics above, plus `/clock`, joint feedback and wheel commands. Every ROS node uses simulation time. It starts neither RealSense nor the IMU odometry publisher.

Simulation TF is `map` → `base_link` → robot camera mount → `camera_link` → `camera_optical_link` → `tag_0`. The mapper converts the localized camera pose to the robot root using the fixed mount before broadcasting, so `camera_link` has only one TF parent. Depth integration continues to use the camera pose. On hardware, the default broadcast remains `map` → `camera_link`.

RViz opens with Fixed Frame `map`, the voxel Marker, camera image and TF. Keep the tag visible when moving. Use small motions: there is no odometry fusion or pose prediction when the tag is out of view.

```bash
# In another sourced terminal, drive the existing wheel/steering controller.
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# Or use a small continuous forward command; send zero to stop.
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}}'
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

Optional launch arguments: `rviz:=false`, `enable_teleop:=false`, `spawn_x`, `spawn_y`, `spawn_yaw` (radians), and `gz_args:="-r -s"` for Gazebo server only. Image sensors still require working Ogre2 rendering in server mode. Do not run the physical mapping launch or another simulation alongside this test.

To check a running test:

```bash
ros2 topic hz /camera/camera/color/image_raw
ros2 topic echo /detections --once
ros2 topic echo /tag_pose --once
ros2 run tf2_ros tf2_echo map base_link
ros2 topic echo /voxel_map --once --field points
```

Wait for a detection and a nonempty voxel marker. If the image is blank, check Gazebo rendering and the camera bridge. If the image shows the tag but poses are absent, check `/detections`, the observer's TF warnings and the localizer's `Loaded 1 tag(s)` startup message. The existing 0.2 s pose/depth gate still applies.

Offline regression checks render the board from its SDF geometry, decode it with OpenCV and recover the camera/root pose from the configured tag pose. They also expand both robot variants and check bridge inputs. On ROS: `colcon test --packages-select mapping` followed by `colcon test-result --verbose`. These checks do not replace an actual Gazebo rendering/ROS integration run.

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

- The physical camera test uses `base_frame=camera_link`. Launch arguments also include `localization_config`, `tag_frame_prefix=tag_` and `color_profile=1280x720x30`. Mapper parameters `pose_frame` and `tf_child_frame` default to `camera_link`; simulation sets `tf_child_frame=base_link`.
- Physical tag 0 is configured at `(0, 0, 0)`, with roll/yaw π/2 and pitch 0. Detection expects family `36h11` and a 0.16 m tag; update detector/localization configs to match your setup.
- Depth frames require valid calibration, nonzero pose/depth timestamps and an absolute timestamp difference of at most 0.2 s. Stale poses stop new integration even though `/voxel_map` keeps publishing the accumulated map.
- The fixed 3D grid uses 5 cm voxels: X/Y range `[-5, 5)` m, Z range `[-1.5, 1.5)` m. The camera must be inside these bounds; depth range is limited to 8 m.
- RViz only shows cells with danger ≥ 40 and confidence ≥ 3; an empty marker can mean no accepted frames or no cells passing this filter.
- Maps accumulate until the mapper restarts. The 3D output is an RViz marker; saving/exporting a full voxel map and feeding it to navigation are not implemented. The depth-to-camera-link conversion currently assumes coincident origins.
