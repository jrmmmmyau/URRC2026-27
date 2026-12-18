# Earlier implementations

These files are retained for reference and are excluded from CMake build and
installation. Active nodes live under `src/`.

- `cpp/navigation_server_old.cpp`: previous planning-service implementation.
- `cpp/map_verifier_server_old.cpp`: previous verifier implementation.
- `cpp/costmap_diagnostic.cpp`: earlier print-based diagnostic. Its printed
  expectations assume older costmap defaults; use `test/test_planning.cpp` for
  automated checks against explicit parameters.
- `python/map_publisher.py`, `python/plan_client.py`: previous Python alternatives,
  formerly under `scripts/`; they were not installed as executables. The old map
  publisher retains its original machine-specific path.

The C++ nodes under `src/tools/` retain the existing executable names. The Python
alternatives remain available here for manual reference or direct execution in a
suitable ROS Python environment.
