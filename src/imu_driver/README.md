# imu_driver

Produces experimental IMU-only odometry by integrating acceleration. It consumes
IMU messages from an existing sensor/bridge; it does not open a physical IMU or
read a serial port.

## Program

`ros2 run imu_driver imu_odom` runs `src/imu_odom.cpp`:

1. Reads orientation, angular velocity and linear acceleration from `imu_data`.
2. Rotates acceleration into the world frame and subtracts 9.8 m/s² on world Z.
3. Integrates acceleration and velocity with trapezoidal updates to estimate
   world position, and rotates velocity back into the body frame for odometry.
4. Publishes `nav_msgs/msg/Odometry` on `odom` and TF `odom` → `base_link`.

The first message initializes timing. Samples with nonpositive dt or gaps above
0.5 s are skipped. A zero sensor timestamp falls back to the node clock. Initial
position is hard-coded to **(10, 10, 0) m**, with zero velocity. Orientation comes
directly from the IMU quaternion. The code also zeros world-Z acceleration when
its magnitude exceeds 5 m/s² after gravity subtraction.

## Topics and frames

Names below resolve under the default root namespace; they can be remapped.

| Direction | Topic | Type |
| --- | --- | --- |
| Input | `/imu_data` | `sensor_msgs/msg/Imu` |
| Output | `/odom` | `nav_msgs/msg/Odometry`; parent `odom`, child `base_link` |
| Output | `/tf` | Dynamic `odom` → `base_link` transform |

The input must have a usable orientation quaternion and acceleration compatible
with the gravity subtraction above. There is no bias calibration, covariance
estimation or sensor fusion. Double integration drifts, particularly with noisy
real sensors; this is not a fused localization system.

## Build and run

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to imu_driver
source install/setup.bash
ros2 run imu_driver imu_odom --ros-args -p use_sim_time:=true
```

Use `use_sim_time:=true` when Gazebo provides `/clock`; use the default false for
wall-time sensors. For a differently named IMU input:

```bash
ros2 run imu_driver imu_odom --ros-args -r imu_data:=/my_imu/data
```

`ros2 launch start sim.launch.py` already starts this node and bridges Gazebo's
`/imu` to `/imu_data`; do not launch a second copy alongside it. The terrain
launch does not start `imu_odom` or bridge the IMU.

```bash
ros2 topic echo /imu_data --once
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo odom base_link
```

Choose one owner for `/odom` and its TF. Running this together with fake robot
odometry or another odometry broadcaster on the same names creates competing
state estimates. The configured initial XY matches the empty-world simulation
spawn, not necessarily a terrain or hardware starting pose.
