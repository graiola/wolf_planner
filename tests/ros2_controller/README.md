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
| Single-channel dropout | The independent receiver gate omits only the LF wrench. That task must expire while the other eight directly accessible tasks remain fresh, recent postural references are still adopted, and contacts continue arriving. The real watchdog must stop `EXT`. |

The planner cases run both `default` and `adaptive`. Their initial standing phase
is followed by the `standing_trot` command and a small base command of 0.03 m/s
forward and 0.05 rad/s yaw. Reference histories are bounded to 32 messages to
accommodate executor ordering; matching is against values exposed by the real
WBID tasks, not just receipt counters.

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

This registers `wolf_controller_receiver` with a 50-second timeout. Its executable
is named `wolf_controller_bootstrap`; it now includes the full scripted receiver
and selective-dropout checks as well as the initial stand-up checks. In the full
build the same target is available explicitly but excluded from the default
build.

The solver is explicitly set to qpOASES. The native SDK used during migration did
not provide the optional `eiQuadProg` solver. See [fixture provenance](fixtures/README.md)
for the authentic Spot SRDF, license declaration and numerical parameter source.

### One coherent numerical ABI

All libraries loaded into this test process must agree on Eigen, Boost,
Pinocchio, HPP-FCL and URDFDOM ABIs. In the migration validation environment,
the controller SDK used URDFDOM 6 while an earlier planner underlay used
URDFDOM 3. Their `urdf::JointLimits` headers had different sizes, despite
overlapping exported parser symbols. Loading both was not a valid integration
configuration.

The coherent migration underlay rebuilds official Pinocchio 2.7 against the
controller SDK's URDFDOM 6, retaining Eigen 3.4.1, Boost 1.83 and HPP-FCL 2.4.4,
then rebuilds all planner libraries against it. Use that overlay before the
older numerical prefixes in both CMake discovery and runtime library lookup.
Check the executable's recursive `ldd` output: it must resolve the new Pinocchio
library and only the intended URDFDOM major version, with no missing libraries.
The environment-specific dependency cache selects those exact packages. If it
sets `Boost_NO_BOOST_CMAKE=ON`, override that option to `OFF` after loading the
cache so the pinned Boost config package is used.

This ABI mismatch was verified independently; it is not the diagnosis of the
initial harness heap corruption. The initial harness incorrectly supplied
generalized coordinates to the bulk joint helper, and that helper also
unconditionally iterated past its actuated range. The fixture now uses indexed
setters and checks measured model joints on every update. The production bulk
helper is fixed and has the explicit regression above. A separate incorrect
polymorphic trajectory deletion was fixed by adding the missing virtual base
destructor; dependent controller libraries must be rebuilt after that ABI change.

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

## Recorded migration validation

The first complete native run on 2026-11-24 passed all three cases against the
corrected controller/core/WBID candidates and the coherent ROS 2 Humble numerical
underlay described above:

| Case | Result | Elapsed time | Additional evidence |
| --- | --- | --- | --- |
| Independent controller/WBID receiver | PASS | 1.44 s | 954 real QP solves before dropout; isolated LF wrench loss with the other nine task streams and contacts still fresh. |
| Actual default planner + controller/WBID | PASS | 52.12 s | Fresh build-local CppAD generation; 1,388 real QP solves before dropout; 326 zero-swing-force checks. |
| Actual adaptive planner + controller/WBID | PASS | 4.60 s | Reused that same new generated model cache; 1,449 real QP solves before dropout; 332 zero-swing-force checks. |

The planner pair took 56.72 seconds in CTest. These timings and counters describe
that run; they are not real-time performance guarantees or fixed expected test
counts. Both planner cases used the same real stand-up path and exercised changed
references, both diagonals, and complete planner loss. The measured-state and
hardware qualification limits in the preceding section apply to every result.

The validation workspace retains the reproducibility record under
`ros2_validation/controller_gate_validation_manifest.json`: selected build/runtime
environment, exact configure/build/test commands, source hashes, dependency pins
and first-run counts. It records GCC 14.2, Eigen 3.4.1, Boost 1.83, HPP-FCL 2.4.4
and official Pinocchio 2.7 commit
`0caf0ca4d07e63834cdc420c703993662c59e01b` rebuilt against URDFDOM 6.
`ros2_validation/controller_gate_unified_ldd.log` records recursive library
resolution to the new planner and Pinocchio prefixes, only URDFDOM 6, and no
missing libraries.

The preserved first-run summaries and planner test output are
`ros2_validation/controller_receiver_first_ctest.log`,
`ros2_validation/controller_gate_unified_first_ctest.log` and
`ros2_validation/controller_gate_unified_first_LastTest.log`. The independent
receiver rerun's detailed output is preserved separately as
`ros2_validation/controller_receiver_independent_LastTest.log`. These execution
artifacts live in the validation workspace, outside the source repository.
