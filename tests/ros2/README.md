# Native ROS 2 integration smoke test

This optional test loads the installed default and adaptive planner plugins, runs the real SQP solver on the bundled Spot model, and connects `WolfPlannerRos` to a synthetic controller through native ROS 2 publishers, subscriptions, parameter services and the mode service. Both nodes run in one `SingleThreadedExecutor` and one process. Each invocation uses its own namespace beginning with `/wolf_planner_native_validation_`; the test does not target an existing controller.

The peer supplies a fixed measured robot state and records references. It is a transport and lifecycle fixture, not a WBID, physics, hardware or closed-loop stability simulation. The adaptive case starts with the initialized flat terrain fallback; numerical tests in the parent directory exercise its terrain mathematics.

## Coverage

Both plugin cases verify:

- Pluginlib loading and startup with the installed ROS 2 library interfaces.
- The version, world frame, joint order and contact order parameter handshake.
- Real MPC policies and activation through the guarded `MPC` mode action.
- All eleven output channels: four foot poses, four wrenches, waist, named postural state, and named planned contacts.
- Finite Cartesian and joint values, unit quaternions, world frame headers, fixed vector dimensions, and normalized observation time.
- Rejection of the legacy malformed 48-element input, stopping reference publication and requesting `WPG`.
- Rearming after the synthetic controller leaves `ACTIVE` and receives valid observations again.
- Stopping when a required reference subscriber disappears.

These checks do not establish cross-process or cross-host discovery, atomic delivery across reference topics, real controller/WBID acceptance, timing guarantees, or safe robot operation.

## Build and run

Build and source the ROS 2 workspace first, including `wolf_msgs`, `wolf_planner_mpc`, `wolf_planner_interface`, `wolf_planner_default`, `wolf_planner_adaptive`, and `wolf_planner`. The installed numerical dependencies and a C compiler must remain available for CppADCodeGen. The `tests/` directory intentionally has `COLCON_IGNORE`; configure this test explicitly:

```bash
source /opt/ros/humble/setup.bash
source /path/to/workspace/install/setup.bash
cmake -S /path/to/wolf_planner/tests/ros2 \
      -B /path/to/workspace/build/wolf_planner_ros2_validation \
      -DCMAKE_BUILD_TYPE=Release
cmake --build /path/to/workspace/build/wolf_planner_ros2_validation --parallel 2
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=83 \
  ctest --test-dir /path/to/workspace/build/wolf_planner_ros2_validation \
        --output-on-failure
```

If using an independently installed solver prefix, add it and its dependency prefixes to `CMAKE_PREFIX_PATH`, and make its shared libraries available through the normal loader configuration or `LD_LIBRARY_PATH`. A normal sourced colcon install supplies the ROS package index used by pluginlib.

The test writes a copy of the Spot task and a generated-model cache inside its build directory. The first invocation can spend several minutes compiling generated model code; subsequent invocations reuse it. CTest serializes the two cases' access to this cache and imposes a 240-second timeout on each case. Success ends with `NATIVE_ROS2_SMOKE PASS plugin=default` or `plugin=adaptive`, along with reference and mode-request counts. Full output is in `Testing/Temporary/LastTest.log`.

## Validation environment used during this port

The native build used an isolated RoboStack Humble SDK on Linux, with `rclcpp` 16.0.23, `tf2` 0.25.24, GCC 14.2 and CMake 4.4.5. The numerical libraries used Pinocchio 2.7.0, hpp-fcl 2.4.4, Boost 1.83 and Eigen 3.4.1. `wolf_msgs` was generated and built natively with ROSIDL, then both planner plugins and the executable were compiled, linked and installed against that SDK.

On 2026-11-24 these two cases were rebuilt and rerun against the coherent
URDFDOM 6 underlay described in [the validation record](../../docs/VALIDATION.md).
Both passed, in 50.44 seconds total including the default case's first-use
generated models. The actual-controller/WBID gate is documented separately in
[tests/ros2_controller](../ros2_controller/README.md).

The execution environment denied network-interface enumeration (`getifaddrs: Operation not permitted`), and a separate-process discovery attempt timed out. The successful smoke tests therefore use native in-process DDS delivery. This restriction is recorded as a limitation, not treated as evidence of network discovery.
