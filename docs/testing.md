# Planner testing

Run source/build commands inside a prepared Jazzy development or builder
container, from the planner repository unless indicated otherwise. The
deployed application image contains compiled packages, not the source tree.

## Reproducible gates

Build the coherent numerical prefix and controller/planner workspace using the
[numerical build instructions](../wolf_planner_mpc/README.md), then source the
workspace's `install/setup.bash`.
Then run the source-level gates:

```sh
python3 tools/check_ros2_boundary.py
python3 wolf_planner_mpc/tools/verify_vendor.py
python3 -m unittest discover -s tests -p test_launch_configuration.py
```

The numerical package's CTests are enabled with
`-DWOLF_PLANNER_MPC_BUILD_TESTS=ON`. Additional native suites are explicit CMake
consumers because `tests/` is deliberately excluded from ordinary colcon builds:

```sh
cmake -S tests -B build/model -DCMAKE_BUILD_TYPE=Release
cmake --build build/model --parallel 1
ctest --test-dir build/model --output-on-failure

cmake -S tests/ros2 -B build/native-ros2 -DCMAKE_BUILD_TYPE=Release
cmake --build build/native-ros2 --parallel 1
ctest --test-dir build/native-ros2 --output-on-failure

cmake -S tests/ros2_controller -B build/native-controller -DCMAKE_BUILD_TYPE=Release
cmake --build build/native-controller --parallel 1
ctest --test-dir build/native-controller --output-on-failure
```

Set `-DWOLF_PLANNER_TEST_SPOT_KINOVA_URDF=/path/to/spot_kinova.urdf` when
configuring `build/model` to verify the installed Spot+Kinova model's
coordinate lift, tool kinematics, momentum map and arm effort checks. To run
the default and adaptive SQP model checks, place that generated physical
URDF beside the three INFO files from `wolf_planner/config/robots/spot_kinova`
in a directory named `spot_kinova`. Pass the directory to
`build/model/wolf_planner_model_test`. The URDF export uses `arm_name:=kinova`,
`floating_base_link:=false` and `gazebo:=false`. Its collision meshes must
resolve through the installed description packages.

Use the [receiver-only gate](../tests/ros2_controller/README.md) to isolate the
controller's named-reference adoption and selective dropout without MPC.
Run all native suites against the installed headers and libraries selected by
the same coordinated WoLF meta revision.


## Installed numerical environment and model checks

- [Numerical environment gate](../tests/runtime_environment/README.md) verifies
  real installed Pinocchio/HPP-FCL library identity, merged/isolated colcon
  environment hooks and rejection of foreign prefixes.
- [Native ROS 2 smoke test](../tests/ros2/README.md) loads both planner plugins
  and exercises the controller handshake, gait selection and reference watchdogs.
- [Native controller/WBID integration](../tests/ros2_controller/README.md)
  uses actual planner and controller software with deterministic measured
  state, including the eleven-stream receiver test.

For model-specific testing, generate a simulator-free physical URDF using the
shared description tools, with the same sensor payload as the controller.
Place the URDF named after its robot configuration directory beside that
robot's `task.info`, `reference.info` and `gait.info`. For example:

```sh
build/model/wolf_planner_model_test /path/to/generated/vision60
```

Use the description-owned floating-base controller URDF, matching SRDF and
resolved controller YAML for the real-controller fixture; see its README
for the four required model options. Never replace the selected Vision60
model with Spot data. Re-run the numerical model gate for each sensor
selection; the generated libraries belong to the selected model and ABI.

## Interpretation

Native integration uses real ROS publishers, subscribers and services,
installed plugins, SQP/HPIPM, production controller/WBID and qpOASES, but
deterministic measured state rather than a physics plant. These tests establish
software interface, reference validation, numerical and task adoption behavior
within their executed scope. They do not establish walking stability,
cross-process DDS discovery, hardware readiness or control deadlines.

Use the actual selected Jazzy/Harmonic image and simulator for plant tests,
including posture completion, mode admission, stale stream and stop behavior,
clock/restart handling and target timing. Record source, model and image
identity and distinguish skipped or blocked tests from passes. Model
parameters are simulation data; the distribution does not certify physical
robot dynamics or hardware operation.
