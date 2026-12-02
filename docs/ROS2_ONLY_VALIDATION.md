# ROS 2-only validation — 2026-12-02

This record covers the ROS 2-only modernization. The earlier
[2026-11-24 record](VALIDATION.md) is historical evidence for the original
embedded SQP migration; it does not qualify subsequent changes or a deployed
Jazzy robot image.

The subsequent paired-install/launch refinement has its own focused
[environment and public-model validation record](PAIRED_DEPLOYMENT_VALIDATION.md).
The results below remain the modernization baseline; they are not rerun or
relabeled by that packaging-only follow-up.

Vision60's later move into the shared description/configuration layout is
recorded in [the consolidation checks](VISION60_CONSOLIDATION.md). References
below to its then-separate description repository and configuration ownership
identify the original tested inputs; they do not prescribe the current layout.

## Tested environment

The native build uses the official RoboStack Jazzy and conda-forge packages on
Linux, with GCC/G++ 15.3.0, CMake 3.31.8, Eigen 5.0.1, Boost 1.90.0,
URDFDOM 6.0.2 and URDFDOM headers 3.0.1. All ROS and numerical libraries in a
test process use this same dependency generation. This is native ROS 2 Jazzy
execution, distinct from Ubuntu 24.04 image, Gazebo plant or hardware acceptance.

The planner-owned numerical installer builds HPP-FCL 2.4.4 at
`1c6f0a1d9c8d47914ab2196845327b3836de4b32` and Pinocchio 2.7.0 at
`0caf0ca4d07e63834cdc420c703993662c59e01b` against that base. It applies the
recorded optional-OctoMap and modern-Boost compatibility patches in separate
prepared source trees. Verified upstream checkouts remain untouched. Its
receipt records source and CMake-submodule revisions, patch hashes, complete
CMake caches, shared-library hashes and resolved runtime dependencies.

HPIPM and BLASFEO use the package's pinned CMake dependency path. The default
BLASFEO architecture is `GENERIC`. Release builds retain normal optimization;
heavy C++ compilation was serialized after simultaneous compiler processes
exceeded the validation host's available memory.

## Compatibility fixes exercised

The retained numerical source remains licensed and traceable. The current
manifest contains 854 copied files and five ordered patches. Verification
checks all original/final hashes, reverses the complete patch chain to the
original sources and reapplies it to reproduce the final tree.

The modernization adds explicit assertion includes required by Eigen 5 and
corrects runtime compiler identity. CppADCodeGen formerly executed an absolute
compiler path while passing only its basename as `argv[0]`. With two toolchains
on `PATH`, GCC looked for `cc1` beside the wrong compiler. An independent native
probe reproduced the failure with the basename and succeeded with the absolute
identity. The regression suite checks the actual CppADCodeGen subprocess
launcher and cold-generates derivative libraries before comparing their values,
Jacobians and Hessians with analytic results.

`WOLF_PLANNER_MPC_CODEGEN_C_COMPILER` explicitly selects the native compiler
available at runtime and defaults to `CMAKE_C_COMPILER`. Its path and the C/C++
toolchain identity enter the model-cache ABI key. Model, task and reference
contents, DDS domain and node identity further separate generated libraries.

The first managed Vision60 run exposed a Wolf cache-formatting defect: the
older Boost SHA1 API returns five unsigned words, while this newer SDK returns
twenty bytes. Streaming those bytes as characters produced invalid compiler
output paths for some model hashes. The formatter now promotes each digest
element numerically and uses its correct hexadecimal width. A known SHA1
answer and a strict forty-hex-character filename assertion pass against both
Boost 1.83 and 1.90 headers. The affected native model and transport gates are
rerun after this correction; the original failed run is retained as evidence.

The expanded receiver matrix also exposed a reachable controller rearm race.
The companion core now resets fault posture before exposing `IDLE`; its
deferred exit cannot erase a newly admitted stand-up command. Reasserting the
same state preserves pending exit/entry metadata, and the ROS wrapper rejects
fault-state transition requests before enqueueing them. Public-service
regressions reproduce the rejected-command replay and fresh-command loss on
the previous implementation. The receiver matrix sends its new stand-up
immediately after visible `IDLE`, without a settling tick that could hide the
ordering defect.

Postural observation is correlated in both callback orders. The test retains
bounded input and telemetry histories and uses their original receipt times;
late correlation cannot make an old reference appear fresh. Rearm clears all
retained evidence and requires actual adoption of the new source. These test
corrections preserve the 500 ms watchdog and the 100 ms healthy postural/contact
observation bounds. Earlier failed runs remain in the validation workspace.

Using the real Vision60 controller YAML exposed another integration defect in
the companion parameter utility. Missing optional values on a known local
controller triggered synchronous requests back to that same node before its
executor started. Twenty-eight one-second timeouts left a response backlog
that later delayed mode admission. Local ownership is now resolved separately
from parameter presence: absent, unset or unusable local values retain the
caller's default immediately. Remote lookup remains available only when the
requested controller is not the exact local owner. This preserves the robot's
actual gains and the task defaults; it does not add a fixture-specific tuning
table. Focused native tests also reject prefix/global owner mismatches and
exercise real remote parameter services.

The final controller build also separates its optional RViz plotting dependency
from the shared control library. Both integration executables initially linked
twelve RViz/Qt/Ogre libraries directly. They were rebuilt against the corrected
exports and now have no direct GUI dependencies. The final receiver and combined
cases below use that corrected linkage; numerical-only results are unchanged.

## Observed results

| Gate | Result | Scope |
| --- | --- | --- |
| ROS 2 dependency boundary | PASS | Exactly five maintained ament packages; no external OCS2/ANYbotics or legacy ROS runtime closure |
| Numerical source provenance | PASS | 854 files; reverse/replay of all five patches |
| Launch configuration helpers | 6/6 PASS | Description-owned model paths, explicit overrides and invalid-input rejection |
| Pinned numerical dependency installer | PASS | Source builds against the native SDK, optional asset trees absent, complete runtime dependency receipt |
| Native planner workspace | 5/5 packages PASS | Release build and install against the frozen controller ABI; serialized full rebuild in 16 min 29 s |
| Native numerical backend | 2/2 PASS, 17.54 s | Analytic SQP, warm start, parallel/policy equivalence, switched equalities, compiler identity, cold AD, Go1 dynamics and full/reduced collision geometry |
| Native model and configuration suite | 4/4 PASS, 59.23 s | Portable cache identity, model/command contracts, default/adaptive/hard models, dynamics Jacobians, collision geometry, SQP horizons, sloped planes and invalid configuration rejection |
| Managed Vision60 numerical model | PASS, 53 s | The exact 49.91 kg sensor-equipped model, default/adaptive/hard variants, finite dynamics and derivatives, collision geometry and real SQP horizons |
| Native command and planner transport | 3/3 PASS, 122.73 s | Managed Twist/gait hysteresis and zero/timeout; default/adaptive cold SQP; IDLE wait beyond startup timeout; admission retry; eleven channels; malformed-input stop, rearm and subscriber-loss stop |
| Actual Spot controller/WBID receiver | 11/11 stream cases PASS, 24.85 s | Each Cartesian, wrench, waist, postural and contact stream fails independently; healthy-stream proof, fault stop, stale rejection, immediate rearm and new-source adoption |
| Actual managed Vision60 controller/WBID receiver | 11/11 stream cases PASS, approximately 24 s | The same full matrix with the exact sensor-equipped model, SRDF and actual controller YAML |
| Actual Spot planner + controller/WBID | Default/adaptive 2/2 PASS, 137.39 s | Real SQP, controller mode service, all ten task references, both diagonal contact sets, finite qpOASES torques, selected-command trot/zero/stance/restart and planner-loss stop |
| Actual managed Vision60 planner + controller/WBID | Default/adaptive 2/2 PASS, approximately 62 s / 58 s | The same full integration behavior using the unchanged 49.91 kg model and description-owned configuration |

CTest reports the fractional elapsed times; the Vision60 command-line runners
record rounded wall-clock seconds. These include startup and generated-code
compilation and are not solver deadline or physical stop-time measurements.

Every failed attempt remains recorded separately, including the first numerical
ABI/compiler/cache failures, receiver proof corrections, public rearm defect and
local-parameter backlog. A running validation shell script was also edited
during a maintenance handoff: its adaptive executable printed completion, but
the shell subsequently failed. That attempt is not counted as a passing gate.
The final four combined cases were rerun with unchanged runners and all exited
successfully after the final controller linkage change.

## Managed Vision60 input identity

The managed planner export includes the same physical links, sensor payload and
inertias as the controlled robot. It omits simulator extensions and the
controller's synthetic floating-base joints. These changes do not remove the
1.11 kg sensor payload. The sensorless 48.8 kg export remains an explicit
standalone option and is not the model used for managed acceptance.

| Input | SHA256 |
| --- | --- |
| Planner URDF, 49.91 kg | `f0b6dce4392262bae2ecc1e325d040d1aabe4431ac2610a9a28950940299dcd1` |
| Controller URDF, 49.91 kg | `5ee8e94f333642ad5b99ea7c30e689bba0bd5aac4bef7a29ee50f6b740c477b1` |
| SRDF | `45635ecfe45b261bbeafd6a1d64196a6533f3cde233b3a11747679f0dbb1a789` |
| Controller parameters | `5fcdc68f921980f46dd40a0742f84afb11ab9e664daba6f7df72af3291b46f99` |
| Planner task configuration | `fa88ab4ee750fdeab484fc46f3068dd8aa66590c6bf8ac9b112b1283fc3eff8d` |
| Planner reference configuration | `c70dc83a42ee1787c3eb60f0cdee0f499cc8e9afe692432c6380248ee9f98f13` |
| Planner gait configuration | `ea274804e32633612875c5f102a2b67d1061da532ca29b286fd0e265dd3638c8` |

The actual inputs remain in the private description repository and validation
workspace. The public integration runner requires all four custom-model
arguments together, so a missing controller model, SRDF or parameter file
cannot silently fall back to the bundled Spot fixture.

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

Use the [receiver-only gate](../tests/ros2_controller/README.md) to isolate the
controller's named-reference adoption and selective dropout without MPC.
Run all native suites against the installed headers and libraries from the same
controller source generation; its lifecycle changes alter C++ class layouts.

## Qualification boundary

Native transport gates use real DDS publishers/subscribers, installed planner
plugins, the real SQP/HPIPM backend, the production ControllerCore and WBID
tasks, and real qpOASES solves. Their measured robot states are deterministic
fixtures. They establish software transport, task adoption, contact bounds,
finite torques, command/gait transitions and watchdog behavior. They do not
establish physical walking stability, actuator tracking, stop distance, solver
deadline compliance or a supported deployment image.

Vision60 model validation uses the private description-owned generated URDF
and configuration without copying those assets into this public repository.
The model is explicitly a simulation model with approximate, unidentified
dynamics. Passing numerical checks does not make it a hardware-certified model.
The managed Tactix model must retain the same sensor payload mass and inertias
as the simulated plant; a sensorless standalone configuration is a different
model and gets a different generated-code cache.

Whole-system acceptance still requires the managed Ubuntu Jazzy/Harmonic image,
the actual Vision60 plant, Tactix/Nav2 command arbitration, operator stand-up,
motion, stop/timeout, lifecycle rearm and multi-robot process isolation. Arm
payload integration remains future work because arm motion changes the model's
mass distribution and control authority.
