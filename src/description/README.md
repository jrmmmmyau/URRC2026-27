# description: robot model and joint commands

ROS 2 Jazzy / Gazebo Harmonic robot description. Coordinates are +X forward,
+Y left, +Z up. Linear positions use metres; angular positions use radians;
angular velocities use rad/s. Every command below uses `std_msgs/msg/Float64`.

## What this package provides

This package installs model files, not a standalone ROS executable. The
[start launches](../start/README.md) expand the model with Xacro, pass it to
`robot_state_publisher` for TF and visual geometry, and spawn it in Gazebo.
Gazebo's embedded plugins run the joint controllers and simulated sensors.

| File | What it does |
| --- | --- |
| `urdf/basic_robot.urdf` | Main Xacro entry point; chassis, four steering/wheel modules, IMU/camera mounts, extraction/drive plugins and joint-state publication |
| `urdf/extraction.xacro` | Diagonal slide, uphill-extending linear actuator, thin conveyor box and rotating chain drive sprocket |
| `urdf/deposition.xacro` | Four-wall hopper, fixed actuator housing, prismatic rod and rigidly attached translating floor; deposition position PID |
| `urdf/camera.xacro` | Reusable camera macro: housing/lens geometry, optical frame and Gazebo RGB/depth sensor |

The model has 11 movable joints and 10 fixed joints. Camera and actuator
dimensions are provisional. High-level activate/deactivate programs live in
[script](../script/README.md); the direct joint commands below bypass them.

## Build and start

From the repository root on the ROS computer:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to start
source install/setup.bash
ros2 launch start sim.launch.py enable_teleop:=false
```

`enable_teleop:=false` prevents the wheel driver from overwriting direct wheel
and steering commands. For normal driving, omit that argument. Start only one
simulation at a time, and source ROS and `install/setup.bash` in each terminal.

After the initial workspace build, description/launch changes only need:

```bash
colcon build --packages-select description start
source install/setup.bash
```

The terrain launch accepts the same joint commands:

```bash
ros2 launch start terrain_teleop.launch.py world:=1 enable_teleop:=false
```

## Deposition: actuator and floor

There is one movable deposition joint: `deposition_extension_joint`.
The actuator housing is fixed to the hopper and the floor is rigidly attached
to the sliding rod:

```text
chassis → hopper → actuator housing → sliding rod → floor
                   fixed mount       prismatic    fixed attachment
```

Extending the actuator lowers the entire floor straight down. Retracting raises
it. The floor stays horizontal: there is no hinge, pivot, runtime attachment
constraint or custom C++ control node. Gazebo's built-in position controller
directly receives the extension command from the ROS bridge.

| Joint | Command topic | Position range | URDF velocity limit |
| --- | --- | --- | --- |
| `deposition_extension_joint` | `/cmd_pos/deposition_extension` | 0–0.18 m | 0.03 m/s |

```bash
# Close: rod retracted, floor up.
ros2 topic pub --once /cmd_pos/deposition_extension std_msgs/msg/Float64 '{data: 0.0}'

# Lower the floor by 10 cm.
ros2 topic pub --once /cmd_pos/deposition_extension std_msgs/msg/Float64 '{data: 0.10}'

# Fully lower the floor by 18 cm.
ros2 topic pub --once /cmd_pos/deposition_extension std_msgs/msg/Float64 '{data: 0.18}'

# Raise it again when ready.
ros2 topic pub --once /cmd_pos/deposition_extension std_msgs/msg/Float64 '{data: 0.0}'
```

Send each command when you want that movement; the examples are separate
operations rather than a timed sequence. The command is extension,
not the absolute floor height. The URDF effort limit is 1000 N. The actuator's
local +Z points downward because its fixed mount rotates it by pi around Y.
The floor's fixed attachment rotates its frame back upright.

The current deposition plugin uses force-based position PID
(`use_velocity_commands=false`): P=2000, I=300, D=120, integral limits +/-50 N
and total output limits +/-1000 N. The controller applies force in both
directions to approach and hold the position. `cmd_min`/`cmd_max` are newtons
in this mode, not velocity limits; actual travel timing depends on the physics
and tuning rather than a guaranteed six-second move.

The hopper has four walls and an open top. At zero extension its floor is at
z=0.045 m relative to the hopper, or z=0.355 m in `base_link`. A rear chassis
opening lets the floor move downward. The actuator's closed pin-to-floor
mounting distance is 0.25 m; its housing is 0.22 m long and its rod is 0.25 m
long, preserving telescoping overlap throughout the stroke.

## Extraction: linear actuator and chain motor

| Joint | Control | Command topic | Range / limit |
| --- | --- | --- | --- |
| `extraction_extension_joint` | Velocity | `/cmd_vel/extraction_extension` | -0.03–0.03 m/s; position -0.20 m fully lowered to 0 fully raised, URDF effort limit 1000 N |
| `extraction_chain_joint` | Velocity | `/cmd_vel/extraction_chain` | Signed speed, URDF limit 20 rad/s and 30 N m; 0 stops |

```bash
# extraction_extension_joint: lower at 1 cm/s (negative).
ros2 topic pub --once /cmd_vel/extraction_extension std_msgs/msg/Float64 '{data: -0.01}'

# Stop when the measured extension reaches the position you want.
ros2 topic pub --once /cmd_vel/extraction_extension std_msgs/msg/Float64 '{data: 0.0}'

# Raise at 1 cm/s (positive), then stop when ready.
ros2 topic pub --once /cmd_vel/extraction_extension std_msgs/msg/Float64 '{data: 0.01}'
ros2 topic pub --once /cmd_vel/extraction_extension std_msgs/msg/Float64 '{data: 0.0}'

# extraction_chain_joint: spin, reverse, or stop.
ros2 topic pub --once /cmd_vel/extraction_chain std_msgs/msg/Float64 '{data: 2.0}'
ros2 topic pub --once /cmd_vel/extraction_chain std_msgs/msg/Float64 '{data: -2.0}'
ros2 topic pub --once /cmd_vel/extraction_chain std_msgs/msg/Float64 '{data: 0.0}'
```

These are separate commands, not a timed sequence. A velocity request persists
until you replace it, so send zero to stop. The former
`/cmd_pos/extraction_extension` interface is removed. Stay within +/-0.03 m/s
and stop at the desired position instead of driving continuously into a travel
limit. The velocity controller starts with a zero-speed target; it does not
automatically stop at an intermediate position. On spawn the zero joint position
places extraction fully raised, ready to lower. No startup repositioning is needed.

The extraction box is 0.55 x 0.28 x 0.035 m on a 45-degree slide. Positive
velocity extends the actuator and moves extraction back and up; negative velocity
retracts the actuator and moves extraction forward and down. The housing sits
downhill of the carriage, and the rod emerges uphill. Position 0 is fully
extended/raised; position -0.20 m is fully retracted/lowered. The chain
joint rotates a marked sprocket about local +Y. The chain runs and idler are
visual approximations; chain-link motion, transported soil and cutting forces
are not simulated.

### Extraction position feedback

`/extraction/extension/state` publishes a `sensor_msgs/msg/JointState`
containing only `extraction_extension_joint`. Values come from Gazebo's measured
joint state, not from integrating the command:

| Field | Meaning |
| --- | --- |
| `name[0]` | `extraction_extension_joint` |
| `position[0]` | Measured displacement from the top: 0 fully raised, -0.20 fully lowered (m) |
| `velocity[0]` | Actual slide velocity: positive raises, negative lowers (m/s) |
| `header.stamp` | Simulation timestamp |

```bash
# Watch the measured extension and speed together.
ros2 topic echo /extraction/extension/state

# Or show only the measured position array.
ros2 topic echo /extraction/extension/state --field position
```

For example, `position: [-0.08]` means 8 cm along the slide below the top,
with the actuator retracted 8 cm from full extension. It is not vertical height.
To lower from zero to that position, send a small negative velocity and send zero
when feedback reaches -0.08 m. From a lower position, send positive velocity to
raise toward it.
A controller can automate that comparison; no custom position-control
program is included here. Complete feedback also remains in `/joint_states`:
find `extraction_extension_joint` in `name` and use the matching position index.

The built-in `JointController` uses `use_force_commands=true` to apply a
force-based velocity PID. The command still specifies m/s; its internal output
is force in newtons. Provisional gains are P=2000, I=5000 and D=0, integral
force limits +/-200 N and total force limits +/-1000 N. The integral term can
supply the force needed to oppose gravity on the 45-degree slide. Zero requests
zero velocity rather than position hold, so transient drift is possible. These
gains and live tracking still need testing on the ROS computer. A dedicated
Gazebo joint-state publisher and ROS bridge provide feedback without a C++ node.

`script/src/extraction.cpp` uses the same coordinates: `highest=0`,
`lowest=-0.20` and the provisional halfway digging threshold `ground=-0.10`.
The current script requests transit speed 0.05 m/s and digging speed 0.01 m/s;
chain speed is 2 rad/s. Its 0.05 m/s transit request exceeds the URDF's declared
0.03 m/s velocity limit; see [script's current behavior and limitations](../script/README.md).
The script updates slide velocity when it receives `extraction_state`. Its
feedback callback stores position and starts the chain when an active extraction
passes -0.10 m; it does not switch slide speed or stop at the endpoint. Keep
publishing the requested state to re-evaluate those decisions:

```bash
ros2 topic pub -r 10 /extraction_state std_msgs/msg/String '{data: activate}'
```

Stop that publisher before requesting another state, then send `stop` to stop
both slide and chain. The script programs are not started by `sim.launch.py`.

## Steering: position control

All steering joints rotate about local +Z. Zero points the wheels forward;
positive angles turn toward robot +Y. Each has a position range of
-6.28–6.28 rad, a URDF speed limit of 2 rad/s and an effort limit of 100 N m.

| Joint | Command topic |
| --- | --- |
| `front_left_steering_joint` | `/cmd_pos/fl_steering` |
| `front_right_steering_joint` | `/cmd_pos/fr_steering` |
| `rear_left_steering_joint` | `/cmd_pos/rl_steering` |
| `rear_right_steering_joint` | `/cmd_pos/rr_steering` |

With `enable_teleop:=false`, call each joint directly:

```bash
# front_left_steering_joint
ros2 topic pub --once /cmd_pos/fl_steering std_msgs/msg/Float64 '{data: 0.5}'
# front_right_steering_joint
ros2 topic pub --once /cmd_pos/fr_steering std_msgs/msg/Float64 '{data: 0.5}'
# rear_left_steering_joint
ros2 topic pub --once /cmd_pos/rl_steering std_msgs/msg/Float64 '{data: 0.5}'
# rear_right_steering_joint
ros2 topic pub --once /cmd_pos/rr_steering std_msgs/msg/Float64 '{data: 0.5}'
```

Replace `0.5` with `0.0` to straighten a wheel, or with another angle within
its range. The example is approximately 29 degrees.

## Wheel motors: velocity control

All wheel-spin joints are continuous and rotate about local +Y, which turns
with their steering joints. Positive speed drives forward at zero steering.
No explicit wheel speed or effort limits are currently declared in URDF.

| Joint | Command topic |
| --- | --- |
| `front_left_wheel_spin_joint` | `/cmd_vel/fl_wheel` |
| `front_right_wheel_spin_joint` | `/cmd_vel/fr_wheel` |
| `rear_left_wheel_spin_joint` | `/cmd_vel/rl_wheel` |
| `rear_right_wheel_spin_joint` | `/cmd_vel/rr_wheel` |

With `enable_teleop:=false`:

```bash
# front_left_wheel_spin_joint
ros2 topic pub --once /cmd_vel/fl_wheel std_msgs/msg/Float64 '{data: 2.0}'
# front_right_wheel_spin_joint
ros2 topic pub --once /cmd_vel/fr_wheel std_msgs/msg/Float64 '{data: 2.0}'
# rear_left_wheel_spin_joint
ros2 topic pub --once /cmd_vel/rl_wheel std_msgs/msg/Float64 '{data: 2.0}'
# rear_right_wheel_spin_joint
ros2 topic pub --once /cmd_vel/rr_wheel std_msgs/msg/Float64 '{data: 2.0}'
```

A velocity command persists until replaced. To stop each wheel:

```bash
ros2 topic pub --once /cmd_vel/fl_wheel std_msgs/msg/Float64 '{data: 0.0}'
ros2 topic pub --once /cmd_vel/fr_wheel std_msgs/msg/Float64 '{data: 0.0}'
ros2 topic pub --once /cmd_vel/rl_wheel std_msgs/msg/Float64 '{data: 0.0}'
ros2 topic pub --once /cmd_vel/rr_wheel std_msgs/msg/Float64 '{data: 0.0}'
```

Use the teleop driver for coordinated driving rather than separate terminal
commands to each wheel.

## Fixed joints

These joints cannot be commanded. Change their URDF `origin` to move a mounting
point. The camera always looks straight forward for now.

| Joint | What it connects |
| --- | --- |
| `chassis_joint` | `base_link` → chassis |
| `base_to_deposition_joint` | Chassis → rear hopper |
| `deposition_actuator_mount_joint` | Hopper → actuator housing; fixed downward orientation |
| `deposition_floor_joint` | Sliding rod → floor; rigid attachment |
| `base_to_extraction_joint` | Chassis → diagonal extraction actuator housing |
| `extraction_carriage_joint` | Extraction rod → extraction box |
| `imu_joint` | Chassis → IMU |
| `top_camera_holder_joint` | Chassis → camera support |
| `top_camera_joint` | Support → camera body |
| `top_camera_optical_joint` | Camera body → ROS optical frame |

## Camera and RViz

The Gazebo camera is a simulated RGB/depth sensor: 640 x 480 pixels, 10 Hz,
1.21 rad horizontal field of view, and 0.1–10 m clipping range. It looks along
robot +X from approximately (0.39, 0, 0.80) m in `base_link`. The optical-frame
rotation is required: optical +Z points forward, +X right and +Y down.

Both launch files bridge these outputs:

| ROS topic | Message type |
| --- | --- |
| `/top_camera/image` | `sensor_msgs/msg/Image` |
| `/top_camera/depth_image` | `sensor_msgs/msg/Image` |
| `/top_camera/camera_info` | `sensor_msgs/msg/CameraInfo` |

View the images with:

```bash
# Install once if needed.
sudo apt install ros-jazzy-rqt-image-view
ros2 run rqt_image_view rqt_image_view
```

Choose `/top_camera/image` or `/top_camera/depth_image`. Spawn an object in
front of the lens near camera height to see it; an empty world can give a sparse
sky/ground view. This sensor does not detect objects or AprilTags by itself.
A physical RealSense needs the separate `realsense2_camera` driver. Its
`/camera/top_camera/...` topics differ from these simulated `/top_camera/...`
topics. Gazebo also offers `/top_camera/points`, which these launches do not bridge.

Gazebo sends all 11 movable joint positions through `/joint_states`.
`robot_state_publisher` converts them, plus the fixed mounts, into TF:

```bash
ros2 topic echo /joint_states --once
rviz2 --ros-args -p use_sim_time:=true
```

In RViz, set **Fixed Frame** to `base_link`, add **RobotModel**, and select
`/robot_description`. Choose **Transient Local** durability if offered. Add an
**Image** display for `/top_camera/image` or **TF** to inspect the frames. RViz
only displays joint states; Gazebo and its controllers produce the motion.
Do not run `joint_state_publisher` alongside Gazebo on the same topic.

## Inspect the installed model

The entry point contains Xacro despite the `.urdf` extension. The launch files
expand it automatically. To inspect the installed model:

```bash
ros2 pkg prefix --share description
xacro "$(ros2 pkg prefix --share description)/urdf/basic_robot.urdf" > /tmp/melbot-expanded.urdf
```

Keep position and velocity commands within their declared ranges. The bridge
and built-in controllers do not provide a general command-validation layer.
Dimensions, masses, actuator strokes and effort limits are provisional.
Deposition retains 5.44 kg, extraction 19.05 kg and the chassis 68 kg.

The former hinged linkage and runtime attachment are removed. There are no
`deposition_coupling` executable, `/deposition/position/...` internal targets,
or `/deposition/linkage/...` topics in this design. The existing `script`
package is not needed to control the joints or launch this simulation.

These commands and descriptions are based on the current `dev` sources and
controller declarations. Documentation review does not certify a new ROS build
or hardware operation; validate actual feedback, motion and camera output on
the target machine after changing model/controller settings.
