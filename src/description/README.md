# description

Robot URDF, meshes, and Gazebo model resources.

Build from the workspace root after sourcing ROS 2: `colcon build --packages-up-to description`.

## Extraction and deposition model

`urdf/basic_robot.urdf` includes `extraction.xacro`, `deposition.xacro`, and
`camera.xacro`. Dimensions, actuator strokes, force limits, gains, and mass
distributions are provisional. The extraction assembly retains its total
19.05 kg mass, and deposition retains 5.44 kg. The 68 kg chassis is represented
by a front plate and rear side rails, with a rear aperture for the bottom door
and discharged material; its centre of mass and inertia reflect that geometry.

- Extraction is a 0.55 x 0.28 x 0.035 m box on a 45-degree slide. Increasing
  `extraction_extension_joint` from 0 to 0.20 m moves it forward and downward;
  returning to zero raises it. At full extension its plate clears level ground
  by about 11 mm at the nominal wheel contact height.
- `extraction_chain_joint` rotates a marked drive sprocket about its axle.
  Stationary chain runs and an idler show the conveyor path. Individual links,
  moving chain surfaces, bucket transport, and excavation forces are not modeled.
- Deposition is an open hopper with four walls and a separate bottom door. Its
  front hinge is passive. A rear actuator has passive base and rod-end pivots;
  only `deposition_extension_joint` is motorized. Its 0.18 m stroke opens the
  door approximately 31.6 degrees. Retraction closes it.
- The camera body has zero mounting roll, pitch, and yaw, so it looks along
  robot +X. The conventional optical-frame rotation is retained: optical +Z
  points forward, +X right, and +Y down.

## Pinned deposition actuator in Gazebo Harmonic

The URDF remains a tree with a hinged-door branch and an actuator branch.
The `gz::sim::systems::DetachableJoint` plugin initially attaches the
`deposition_actuator_tip_link` to `deposition_door_link` using a runtime fixed
constraint. The separate revolute joint between the rod and tip link remains
free, providing the rod-end pin. The door hinge and actuator base pivot are also
free, so actuator extension supplies the motion rather than a door controller.

This relies on Harmonic's DART runtime fixed-constraint implementation, which
splits and welds a link that already has a parent joint. Adding a second ordinary
SDF revolute joint instead is not supported by that backend. The attachment
targets `__model__` so it does not depend on the robot's spawn name.

RViz alone does not solve this linkage. It displays the joint states supplied
by Gazebo. Independently moving its joints in `joint_state_publisher_gui` can
separate the actuator from the door. For real hardware, a controller must
publish the passive joint positions from measurements or linkage kinematics.

## Try the commands on ROS 2 Jazzy

Build and source the workspace, then launch the simulation:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to start
source install/setup.bash
ros2 launch start sim.launch.py
```

Both `sim.launch.py` and `terrain_teleop.launch.py` bridge these ROS-to-Gazebo
commands as `std_msgs/msg/Float64`:

| Topic | Units | Range / behavior |
| --- | --- | --- |
| `/cmd_pos/extraction_extension` | m | 0 raised, 0.20 lowered |
| `/cmd_vel/extraction_chain` | rad/s | signed sprocket speed, nominal limit +/-20 |
| `/cmd_pos/deposition_extension` | m | 0 closed, 0.18 open |

Use values within the listed limits. For example, in a separate sourced terminal:

```bash
# Lower extraction halfway, then run the chain drive.
ros2 topic pub --once /cmd_pos/extraction_extension std_msgs/msg/Float64 '{data: 0.10}'
ros2 topic pub --once /cmd_vel/extraction_chain std_msgs/msg/Float64 '{data: 2.0}'

# Stop the chain and raise extraction.
ros2 topic pub --once /cmd_vel/extraction_chain std_msgs/msg/Float64 '{data: 0.0}'
ros2 topic pub --once /cmd_pos/extraction_extension std_msgs/msg/Float64 '{data: 0.0}'

# Open the deposition door, then close it after it has moved.
ros2 topic pub --once /cmd_pos/deposition_extension std_msgs/msg/Float64 '{data: 0.18}'
ros2 topic pub --once /cmd_pos/deposition_extension std_msgs/msg/Float64 '{data: 0.0}'
```

Verify that the linkage reports `attached` before commanding deposition:

```bash
gz topic -e -t /deposition/linkage/state
```

If the initial state message has already passed, restart that simulation with
the subscriber running. `/deposition/linkage/attach` and
`/deposition/linkage/detach` are Gazebo diagnostic topics used by the constraint
plugin; ordinary operation needs neither. Observe `/joint_states` for actuator,
door, pivot, and sprocket movement.

Validation performed without ROS: Xacro expansion and URDF parsing, connected
tree and inertia checks, linkage closure and joint limits across 101 door poses,
door clearance through the chassis aperture, extraction plate clearance, camera
orientation, controller/state declarations, bridge topics, and Python launch
syntax. Live Jazzy/Harmonic constraint attachment, physics stability, controller
tuning, force behavior, and RViz animation still need validation on the ROS
computer. This model does not simulate regolith discharge or excavation.
