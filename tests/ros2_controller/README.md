# Native planner, controller and WBID integration

This optional gate runs the production `ControllerCore`, ROS 2
`ControllerRosWrapper`, WBID tasks and qpOASES solver in one process with the
production planner. A deterministic measured-state fixture supplies the robot
inputs. It complements `tests/ros2`, whose controller peer is synthetic.

The tests use public state-machine commands and the real ROS 2 services and
reference subscriptions. They never force the controller into `ACTIVE` or replace
the WBID solve. The lifecycle node is configured and activated so the actual
controller publishers are exercised.

## Coverage

| Gate | Assertions |
| --- | --- |
| Joint-state input | The actuated-only bulk helper accepts 12 values and preserves the observed floating-base pose. Generalized 18-value inputs and mismatched velocity, acceleration or effort dimensions throw before changing measured joint state. Normal fixture updates use the same indexed setters as the hardware plugin. |
| State machine | The real `standUp(true)` command traverses `IDLE`, `INIT`, `STANDING_UP` and `ACTIVE`. Every update has finite, correctly sized joint torques; an `ACTIVE` update must stay active, which also checks the real solver and controller safety result. |
| MPC entry | The actual mode service rejects entry before `ACTIVE` and before references exist. The independent receiver gate also rejects a complete set of ROS receipts until the controller thread adopts the contact schedule. |
| Observations | Production observations contain 24 finite state entries, 24 finite input entries and a finite, strictly advancing observation time. |
| Task adoption | All five actual Cartesian tasks match received pose and complete six-dimensional twist references. All four actual wrench tasks match their world-frame force references. Actual postural-task telemetry matches all 12 named joint references while the core is in `EXT`. |
| Contact adoption | Actual WBID contact constraints adopt STANCE, LF/RH and RF/LH diagonals. Disabled contacts have zero optimized force. The independent receiver gate deliberately shuffles joint and contact names. |
| Assembled QP | An observation-only solver wrapper forwards the unchanged problem to real qpOASES. It checks that released contacts have exact zero force-variable bounds, EXT stance retains its prior unbounded force variables, and WPG stance keeps its configured minima and caps. |
| Changing references | Each foot must adopt a nontrivial pose/twist while its contact is disabled. Waist, postural and force changes must match during diagonal support, so unchanged standing defaults cannot satisfy the test. |
| Planner dropout | Destroying the real planner while the controller continues updating triggers the production watchdog's `ANOMALY` action and cancels the `EXT` request. |
| Eleven-stream dropout matrix | A fresh controller fixture independently omits each of the four foot Cartesian references, four foot wrenches, waist, postural and contact schedule. Immediately before the watchdog, the omitted channel must approach its 0.5 s expiry while every other channel remains fresh; postural freshness uses actual adopted telemetry. Each fault must produce `ANOMALY`/WPG and reject stale MPC restart. |
| Rearm after each dropout | The same faulted controller instance is explicitly rearmed, traverses the real stand-up path again and rejects stale entry while `ACTIVE`. A new complete reference set must pass the controller-thread contact-adoption guard and actually restore `EXT` with finite torques. |
| Managed commands | The real controller wrapper publishes its selected Twist. The real planner automatically selects trot, zero commands return real WBID to stance, and fresh motion commands restart stepping. Raw device priority arbitration has its separate controller plugin/DDS gate. |

The planner cases run both `default` and `adaptive`. Their initial standing phase
is followed by a selected base command of 0.06 m/s forward and 0.05 rad/s yaw.
The planner's automatic `trot` selection is enabled; standalone goal and gait
subscriptions are disabled. Each diagonal waits for actual changed-reference
delivery instead of assuming a fixed number of controller cycles is enough.
Reference histories are bounded to 32 messages to
accommodate executor ordering; matching is against values exposed by the real
WBID tasks, not just receipt counters. Postural correlation accepts either
callback order and retains the original timestamps of both messages. A later
match cannot refresh old evidence. Rearm clears the retained evidence and
requires every task to adopt the new source again.

## Build and run

Use a built and sourced ROS 2 workspace containing the matching versions of
`wolf_planner`, `wolf_controller`, `wolf_controller_core`, `wolf_wbid` and their
dependencies. This directory is intentionally outside the normal colcon package
build. From the repository root:

```bash
cmake -S tests/ros2_controller -B build/ros2-controller \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build/ros2-controller --parallel 1
ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  ctest --test-dir build/ros2-controller --output-on-failure
```

The two planner tests each have a 240-second CTest timeout and share a resource
lock for their build-local generated model cache. The first run may spend time
generating and compiling CppAD models. The test writes its temporary task file
and generated libraries only into its CMake build directory.

To isolate the actual controller/WBID receiver without linking the MPC numerical
libraries:

```bash
cmake -S tests/ros2_controller -B build/ros2-controller-receiver \
  -DCMAKE_BUILD_TYPE=Release -DWOLF_GATE_CONTROLLER_ONLY=ON
cmake --build build/ros2-controller-receiver --parallel 1
ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  ctest --test-dir build/ros2-controller-receiver --output-on-failure
```

This registers `wolf_controller_receiver` with a 180-second timeout. Its executable
is named `wolf_controller_bootstrap`; it includes the full scripted receiver
and eleven-stream dropout matrix as well as stand-up and rearm checks. Every
case gets a fresh core, then exercises reuse of that same instance after its
fault; the final `REFERENCE_STREAM_MATRIX PASS cases=11` line requires every
case to complete. In the full
build the same target is available explicitly but excluded from the default
build.

The test explicitly selects qpOASES. See [fixture provenance](fixtures/README.md)
for the authentic Spot SRDF, license declaration and numerical parameter source.

### One coherent numerical ABI

All libraries loaded into this test process must agree on Eigen, Boost,
Pinocchio, HPP-FCL and URDFDOM ABIs. Build the pinned numerical pair with the
[planner-owned installer](../../wolf_planner_mpc/README.md), using the same
base toolchain as the controller and sourcing its `setup.bash` before the
planner workspace. The installer records source revisions, compatibility
patches, build configuration and runtime library resolution. Check recursive
`ldd` output for one intended URDFDOM generation and no unresolved libraries.

Do not mix numerical dependencies or URDFDOM headers/libraries from unrelated
prefixes in this process.

### Description-owned robot models

The default CTests use the bundled Spot fixture. The same executables can test
a description-owned model without copying generated assets into this repository:

```sh
build/ros2-controller/wolf_planner_controller_smoke default \
  --robot-config /path/to/vision60 \
  --controller-urdf /path/to/vision60-controller.urdf \
  --srdf /path/to/vision60.srdf \
  --controller-params /path/to/generated/vision60_params.ros2.yaml
```

The robot configuration directory contains `<directory-name>.urdf`, `task.info`,
`reference.info` and `gait.info`. It supplies the planner's generated rigid-body
model. The controller URDF may additionally contain its floating-base joints;
its physical links, sensor payload and inertias must match the planner model.
Stand-up/down joint positions and height come from the supplied model/SRDF,
and the controller model supplies contact names in its canonical contract order.
Custom models require all three companion paths so a missing input cannot
silently reuse Spot semantics. Run `adaptive` as well as `default`; the
receiver-only executable accepts the same model options without a plugin name.

For Vision60, stage the INFO files from
`wolf_planner/config/robots/vision60` beside the actual generated model. Pass
the resolved controller YAML produced by the common description helper; its
source `vision60_description/params/vision60_params.ros2.yaml` contains launch
placeholders and is not a ready-to-run fixture parameter file.

The custom controller YAML supplies the real gains and task types. Fixture
overrides select deterministic measured position/orientation, disable reflexes,
set the three sensor filters to 30 Hz for the 200 Hz test clock, choose qpOASES
and set the reference timeout to 0.5 s. These deliberate measurement and clock
choices remain a software integration fixture, not a simulator or physical
controller tuning qualification.

## Qualification boundary

This is a production software integration test with synthetic measured state.
During stand-up, the fixture interpolates measured joint positions and base
height over controller time. It then holds the measured posture and base pose
fixed. All four measured contacts remain true even when the planner requests
diagonal support. That makes the real controller mode-entry condition observable
without pretending to simulate contact dynamics.

The test does not load `controller_manager` or the ros2_control hardware plugin,
simulate actuators or a physical plant, prove stable walking, or qualify torque
limits for hardware. Lifecycle-node activation is covered; hardware lifecycle
and command-interface claims are not. The 200 Hz period is supplied to the
controller, but this fixture does not measure or guarantee real-time deadlines.

ROS services and topics use an in-process executor. This is useful in restricted
environments where cross-process DDS interface enumeration is unavailable, but
does not establish cross-process discovery or network behavior. Simulation and
hardware qualification remain separate gates.
