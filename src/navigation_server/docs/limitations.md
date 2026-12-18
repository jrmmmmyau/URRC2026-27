# Current limitations

- The custom occupancy-byte convention differs from standard ROS 0..100 maps.
  The basic standalone map publisher still produces 0/100 binary values; use
  the interactive publisher for the custom PGM/costmap workflow.
- Pure pursuit is the launch default. The waypoint controller must be selected
  with `pure_pursuit:=false`.
- The controller uses a wall timer and fixed timestep. Driver steering readiness
  is not fed back to navigation; internal speed can build while wheel motion is
  gated. The structural cleanup does not implement the previously discussed
  speed-profile or driver-ready changes.
- Planning and control assume compatible map/odom coordinates; test launch files
  provide an identity transform. These files do not add localization.
- `nav_test.launch.py` supplies fake odometry; `nav_test_with_odom.launch.py` needs
  an external odometry source and expects a simulation clock for RViz.
- Pure IMU odometry drift belongs to `imu_driver` and is unchanged here.
