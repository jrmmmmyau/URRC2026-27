# Robot description and joint guide

Robot model for ROS 2 Jazzy and Gazebo Harmonic. The robot uses +X forward,
+Y left and +Z up. Distances are in metres, angles in radians, linear speeds
in m/s and angular speeds in rad/s. Joint axes are expressed in each joint's
local frame; the extraction mount rotates its local +X diagonally forward/down.

The model contains 14 movable joints and 8 fixed joints. Dimensions, masses,
strokes, controller gains and effort limits are provisional rather than hardware
specifications.

## Files

| File | Purpose |
| --- | --- |
| `urdf/basic_robot.urdf` | Main Xacro entry point, chassis, wheels, IMU, camera mounting, extraction/wheel controllers and joint-state publication |
| `urdf/extraction.xacro` | Thin extraction box, diagonal linear actuator, drive sprocket and visual chain runs |
| `urdf/deposition.xacro` | Hopper walls, bottom door, rear actuator, pivot joints and coupled position servos |
| `urdf/camera.xacro` | Camera body, forward lens, optical frame and simulated RGB/depth sensor |
| `../script/src/deposition_coupling.cpp` | Converts extension requests into coordinated deposition joint targets |
| `../script/include/script/deposition_kinematics.hpp` | Pin geometry, extension/angle conversion and travel ramp |

Although the entry point ends in `.urdf`, it contains Xacro macros and must be
expanded with `xacro`. The launch files already do this.

## Build and launch

Run these commands on the ROS computer, from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to start
source install/setup.bash
ros2 launch start sim.launch.py
```

`start` depends on the `script` package so its deposition coupling executable is
built before launch. If dependencies have already been built and you are only
updating this model and coupling, use:

```bash
colcon build --packages-select description script start
source install/setup.bash
```

For direct wheel and steering tests, disable the teleop driver so it does not
overwrite commands from your terminal:

```bash
ros2 launch start sim.launch.py enable_teleop:=false
```

The terrain launch uses the same joint topics and starts deposition coupling:

```bash
ros2 launch start terrain_teleop.launch.py world:=1 enable_teleop:=false
```

Start one simulation at a time. Source ROS and `install/setup.bash` in each
terminal used for the following commands. These topics control the simulated
robot; hardware needs controllers that implement the corresponding commands.

## Extraction joints

The extraction frame is a thin 0.55 x 0.28 x 0.035 m box on a 45-degree slide.
Its actuator and conveyor move as one assembly. At the nominal wheel contact
height, the fully lowered plate clears flat ground by approximately 11 mm.

| Joint | Type / axis | ROS command topic | Command and limits |
| --- | --- | --- | --- |
| `extraction_extension_joint` | Prismatic / local +X | `/cmd_pos/extraction_extension` | Position: 0 raised, 0.20 lowered; URDF speed limit 0.03 m/s, effort limit 1000 N |
| `extraction_chain_joint` | Continuous / local +Y | `/cmd_vel/extraction_chain` | Signed sprocket speed; 0 stops, negative reverses; URDF speed limit 20 rad/s and effort limit 30 N m |

Both topics use `std_msgs/msg/Float64`. Stay within the limits; Gazebo's command
plugins do not provide a general input validation layer. The extraction slide
uses force-based position PID; the chain uses a velocity controller.

```bash
# Lower extraction halfway.
ros2 topic pub --once /cmd_pos/extraction_extension std_msgs/msg/Float64 '{data: 0.10}'

# Run the sprocket, then stop it when ready.
ros2 topic pub --once /cmd_vel/extraction_chain std_msgs/msg/Float64 '{data: 2.0}'
ros2 topic pub --once /cmd_vel/extraction_chain std_msgs/msg/Float64 '{data: 0.0}'

# Raise extraction.
ros2 topic pub --once /cmd_pos/extraction_extension std_msgs/msg/Float64 '{data: 0.0}'
```

A marked sprocket makes rotation visible. The chain runs and distal idler are
stationary visual approximations. The model does not simulate moving chain
links, transported material, cutting forces or excavation.

## Deposition joints

The hopper has four walls, an open top and a separate bottom door. The door
hinges at the front and drops at the rear. A rear actuator changes length as the
door opens. A chassis aperture gives the bottom door clearance to swing down.

Use one public input, `/cmd_pos/deposition_extension`, with
`std_msgs/msg/Float64`:

| Extension command | Result |
| --- | --- |
| `0.0` | Door closed |
| `0.09` | Intermediate opening, approximately 15.4 degrees |
| `0.18` | Door open approximately 31.6 degrees |

The coupling node clamps finite requests to 0–0.18 m and rejects NaN/infinity.
It ramps the extension target at 0.02 m/s in simulated time, so a full opening
or closing takes approximately nine simulated seconds plus tracking time.
Pausing Gazebo freezes the ramp. It waits for the first actuator joint-state
message before publishing; keep the `/joint_states` and `/clock` bridges running.

```bash
# Open the bottom door.
ros2 topic pub --once /cmd_pos/deposition_extension std_msgs/msg/Float64 '{data: 0.18}'

# In a separate command after opening, close it again.
ros2 topic pub --once /cmd_pos/deposition_extension std_msgs/msg/Float64 '{data: 0.0}'
```

All four joints below are position-controlled in this simulation. Their targets
are calculated together. The hinge and pivots would be passive in the physical
mechanism, but this simulation uses software coupling instead of a physical
rod-to-door constraint.

| Joint | Type / axis | URDF position range | Internal target topic | Servo speed cap |
| --- | --- | --- | --- | --- |
| `deposition_door_hinge_joint` | Revolute / local -Y | 0–0.552 rad | `/deposition/position/door` | 0.15 rad/s |
| `deposition_actuator_base_joint` | Revolute / local +Y | -0.6–0.3 rad | `/deposition/position/base` | 0.5 rad/s |
| `deposition_extension_joint` | Prismatic / local +Z | 0–0.18 m | `/deposition/position/extension` | 0.03 m/s |
| `deposition_actuator_tip_joint` | Revolute / local +Y | -1.57–1.57 rad | `/deposition/position/tip` | 0.5 rad/s |

The internal targets are `std_msgs/msg/Float64` and are published by
`script/deposition_coupling`. Use the public extension input during ordinary
operation: independently commanding these four topics can separate the rod from
the door and will compete with the coupling node. URDF limits are broader than
some servo caps: the hinge allows 0.5 rad/s and each pivot allows 1 rad/s.
The hinge/pivot effort limits are 200 N m; extension allows 1000 N.

The simulated servos use Gazebo's `JointPositionController` with
`use_velocity_commands=true`. They reach position targets using bounded joint
velocity commands instead of force PID. The actuator length and angle follow
the pin geometry, with small transient tracking differences possible between
independent joints. Actuator force, linkage load transfer and discharge of
regolith are not simulated.

The former `DetachableJoint` runtime connection was removed after the original
robot reproduced a DART/ODE collision crash, while an otherwise identical copy
without that connection ran successfully. The replacement contains no runtime
weld and no `/deposition/linkage/attach`, `detach` or `state` topics.

### Changing deposition geometry

The pin dimensions are documented at the top of `deposition.xacro`. The matching
constants in `deposition_kinematics.hpp` must change with them. The present
geometry uses a 0.34 m hinge-to-door-pin distance, 0.33 m horizontal
hinge-to-actuator-base offset and 0.22 m vertical base-to-closed-door-pin offset.
The closed pin-to-pin actuator length is approximately 0.22023 m.

Run the kinematics test after changing dimensions:

```bash
colcon test --packages-select script
colcon test-result --verbose
```

## Steering joints

Steering uses position control. All four axes are local +Z, all limits are
-6.28–6.28 rad, the URDF velocity limit is 2 rad/s and the effort limit is
100 N m. Zero points each wheel along robot +X; positive steering turns toward
robot +Y. The joints are limited revolute joints rather than continuous joints.

| Joint | ROS command topic |
| --- | --- |
| `front_left_steering_joint` | `/cmd_pos/fl_steering` |
| `front_right_steering_joint` | `/cmd_pos/fr_steering` |
| `rear_left_steering_joint` | `/cmd_pos/rl_steering` |
| `rear_right_steering_joint` | `/cmd_pos/rr_steering` |

Every command is a `std_msgs/msg/Float64` target angle. For example, with
`enable_teleop:=false`:

```bash
# Steer the front-left wheel to about 29 degrees, then straighten it.
ros2 topic pub --once /cmd_pos/fl_steering std_msgs/msg/Float64 '{data: 0.5}'
ros2 topic pub --once /cmd_pos/fl_steering std_msgs/msg/Float64 '{data: 0.0}'
```

The standard teleop driver publishes these same topics. Leave it enabled for
ordinary driving and let it coordinate steering and wheel speeds.

## Wheel spin joints

Wheel motors use velocity control. All four joints are continuous and rotate
about local +Y; their axes rotate with their respective steering joints.
Positive wheel speed drives forward when steering is zero. No explicit wheel
speed or effort limits are currently declared in URDF.

| Joint | ROS command topic |
| --- | --- |
| `front_left_wheel_spin_joint` | `/cmd_vel/fl_wheel` |
| `front_right_wheel_spin_joint` | `/cmd_vel/fr_wheel` |
| `rear_left_wheel_spin_joint` | `/cmd_vel/rl_wheel` |
| `rear_right_wheel_spin_joint` | `/cmd_vel/rr_wheel` |

Each topic takes `std_msgs/msg/Float64` in rad/s. Zero stops that wheel; a negative
value reverses it. For example, with `enable_teleop:=false`:

```bash
ros2 topic pub --once /cmd_vel/fl_wheel std_msgs/msg/Float64 '{data: 2.0}'
ros2 topic pub --once /cmd_vel/fl_wheel std_msgs/msg/Float64 '{data: 0.0}'
```

This tests one wheel, not coordinated robot driving. Use the driver for driving
with all four modules. A one-shot nonzero velocity command persists until it is
replaced; it is not a timed pulse.

## Fixed joints and camera direction

Fixed joints have no command topics and cannot be actuated. Change their URDF
`origin` to change the mounting position or orientation.

| Joint | Parent → child | Purpose |
| --- | --- | --- |
| `chassis_joint` | `base_link` → `chassis` | Chassis at z=0.31 m |
| `base_to_deposition_joint` | `chassis` → `deposition_system_link` | Rear hopper mounting at x=-0.22 m |
| `base_to_extraction_joint` | `chassis` → `extraction_actuator_housing_link` | Actuator mounting at (0.35, -0.19, 0.12), pitched 45 degrees |
| `extraction_carriage_joint` | `extraction_actuator_rod_link` → `extraction_system_link` | Attaches the extraction box to the sliding rod |
| `imu_joint` | `chassis` → `imu_link` | IMU mounting |
| `top_camera_holder_joint` | `chassis` → `top_camera_holder_link` | Camera support |
| `top_camera_joint` | `top_camera_holder_link` → `top_camera_link` | Forward-facing camera body |
| `top_camera_optical_joint` | `top_camera_link` → `top_camera_optical_link` | ROS camera optical convention |

The camera body has zero mounting roll, pitch and yaw. Its viewing direction is
robot +X. Keep the optical-frame rotation: optical +Z points forward, +X right
and +Y down. A zero optical rotation would give the wrong frame convention.

## View the simulated RealSense camera

The camera is a Gazebo `rgbd_camera` sensor, so it renders objects in the world
and provides depth. It is a simplified RGB/depth camera, not a complete model
of RealSense hardware. It has 640 x 480 resolution, a 10 Hz update rate,
1.21 rad horizontal field of view, and a 0.1–10 m clipping range.

Both launch files bridge these outputs from Gazebo to ROS:

| ROS topic | Type | Content |
| --- | --- | --- |
| `/top_camera/image` | `sensor_msgs/msg/Image` | Colour image |
| `/top_camera/depth_image` | `sensor_msgs/msg/Image` | Depth image |
| `/top_camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera calibration |

To view the image, install the image viewer if needed, then run it:

```bash
sudo apt install ros-jazzy-rqt-image-view
ros2 run rqt_image_view rqt_image_view
```

Choose `/top_camera/image` or `/top_camera/depth_image` from the topic menu.
Alternatively, add an **Image** display in RViz and select `/top_camera/image`.
Check publishing with:

```bash
ros2 topic hz /top_camera/image
ros2 topic echo /top_camera/camera_info --once
```

The camera looks horizontally forward from approximately (0.39, 0, 0.80) m
in `base_link`. Spawn a visible box in front of it in Gazebo, roughly at lens
height and within the clipping range. The default empty world has no nearby
objects at camera height, so a sparse sky/ground image can be normal. The
camera does not detect AprilTags or objects by itself; perception nodes process
its images. Gazebo also offers `/top_camera/points`, but that point cloud is not
bridged by these launch files.

A physical RealSense is separate: launch `realsense2_camera` to read its real
images. `start/apriltag_test.launch.py` currently starts that physical camera;
its `/camera/top_camera/...` topics are separate from the simulated
`/top_camera/...` topics above.

## Joint states and RViz

Gazebo publishes all 14 movable joints to `/joint_states` through the bridge.
`robot_state_publisher` uses those positions plus the fixed joints to publish TF.

```bash
ros2 topic echo /joint_states --once
rviz2 --ros-args -p use_sim_time:=true
```

In RViz, set **Fixed Frame** to `base_link`, add **RobotModel** and choose
`/robot_description` as the description topic. If offered, select
**Transient Local** durability to receive the existing description. Add **TF**
to inspect frames or **Image** to see the simulated camera.

RViz displays motion; it does not solve contact physics or the actuator linkage.
Do not run `joint_state_publisher` or its GUI alongside Gazebo on the same
`/joint_states` topic. That creates competing state publishers.

## Build and simulation troubleshooting

- `Package not found: start`: finish the build successfully and source the
  current workspace. Check `ros2 pkg prefix --share start` and
  `ros2 pkg prefix --share description` to see which installation ROS uses.
- `Failed <<< script`: the original CMake file configured `extraction` and
  `deposition` targets without defining them. The corrected file defines each
  executable separately and adds `deposition_coupling`; update the branch and
  rebuild `script` as well as `description` and `start`.
- A door that stays closed: check that `deposition_coupling` is running, that
  `/joint_states` contains `deposition_extension_joint`, and that `/clock`
  advances. Inspect `/deposition/position/door` for its generated target.
- Old `/deposition/linkage/state` instructions or a `DetachableJoint` plugin in
  the installed robot indicate the former model. Rebuild and source the new
  installation. Temporary `/tmp/melbot-original.urdf` and
  `/tmp/melbot-no-linkage.urdf` snapshots do not update automatically.
- A `gz_frame_id` SDF-extension warning alone is not the fatal ODE crash. If
  Gazebo aborts, keep the complete error and test `gz sim -r empty.sdf`
  separately to distinguish world startup from robot-spawn failures.

## Validation status

The former runtime actuator constraint was isolated as the crash trigger by
running the original robot and a copy with only that plugin removed on the ROS
computer. The replacement removes that plugin and uses coordinated position
servos. Its kinematics, joint limits, angle continuity, command handling and
travel ramp have standalone C++ tests. Xacro expansion, URDF parsing, declared
joint/topic connections and launch syntax are checked without ROS.

The replacement ROS executable and Gazebo servos still require a Jazzy/Harmonic
build and live motion test on the ROS computer. Camera output also needs live
verification there. Passing geometry tests does not establish physics stability
or real actuator load capacity.
