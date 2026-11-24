# Validation record

Date: 2026-11-24. These checks distinguish numerical/model evidence from ROS
transport evidence and from closed-loop robot behavior. Test duration includes
build/generated-model/test work and is not an MPC deadline measurement.

## Numerical backend

| Configuration / check | Result |
| --- | --- |
| GCC 14.2, CMake 4.4.5, Eigen 3.4.1, Boost 1.90; numerical-only build | Passed; 1/1 regression, 0.36 s |
| GCC 14.2, Eigen 3.4.1, Boost 1.83, Pinocchio 2.7.0, HPP-FCL 2.4.4, URDFDOM headers 1.1.2 | Passed; 2/2 numerical/Go1 regressions, 14.12 s |
| Initial installed standalone CMake consumers, before patch 0003 | Passed; numerical and Go1 consumers link through installed targets/includes |
| Initial native ament backend build/install/consumer, before patch 0003 | Passed; all three exported targets, ament package discovery, linked solver/robotics symbols from the isolated install |
| Source provenance check | Passed; 854 copied files and three recorded patches; reverse/replay reproduces the original/final hashes |
| Export/license review | No checkout/build paths in installed exports; original and dependency notices installed |
| Independent shared/adaptive friction derivatives | 36 cases passed; maximum gradient error 9.21e-10, Hessian error 6.70e-11 |

The numerical test uses the real SQP/HPIPM path. It checks an analytical LQR
solution, dynamics defects, warm-started horizon shifts, one/two workers,
feedback/feedforward policies, and switched equality constraints through both
projection and explicit HPIPM equalities. Generated CppAD code is compiled and
loaded, with value/Jacobian/Hessian checks and sparse Gauss-Newton results
compared to explicit `J.transpose()*f` and `J.transpose()*J`.

The robotics test loads the checked-in Go1 URDF/task/reference configuration,
generates actual centroidal dynamics, verifies balanced-force gravity
cancellation and compares every state/input Jacobian column to central finite
differences. Friction review covers level and two compound slopes, all four
feet, all 24 input columns and cloning.

The follow-up integration build uses one URDFDOM ABI throughout the planner and
controller process: official, unmodified Pinocchio 2.7.0 at
`0caf0ca4d07e63834cdc420c703993662c59e01b`, rebuilt against the controller SDK's
URDFDOM 6.0.2 / headers 3.0.1 with Eigen 3.4.1, Boost 1.83 and HPP-FCL 2.4.4.
Both backend regressions passed **2/2 in 14.17 seconds**. All five planner ament
packages then configured, built and installed against that same underlay.

Patch 0003 removes the collision geometry's dependency on the obsolete URDFDOM
XML export/TinyXML API. The caller supplies the original URDF file; Pinocchio
attaches collision objects through the supplied model's BODY frames. The new
robotics regression compares full and reduced models against independent
analytic sphere distances at two nonzero active-joint configurations, with a
second joint locked at a nonzero angle. It checks multiple collision objects,
named-link expansion, indexed pairs and a reduced model without a retained URDF
tree. The earlier URDFDOM 3 build above predates this patch; the new geometry
path is qualified here against the coherent URDFDOM 6 build.

The temporary full-build environment used cmeel wheels. Identical Octomap
library aliases were packaged as separate files and loaded twice, causing
duplicate static destructors. Replacing those verified-identical aliases with
normal symlinks in the temporary dependency installation resolved the failure.
No production workaround or altered dynamics was introduced for that issue.

## Wolf model and contracts

`tests/contracts.cpp` exercises physical contact-bit mapping, real swing
trajectories, contact-name permutations/rejection, initialized estimators,
terrain geometry, arbitrary-yaw base alignment, reflex sampling-rate
independence/decay/reset, and child-to-world odometry rotation.

`tests/model.cpp` constructs the actual Spot optimal-control problem and solves
it with the real SQP backend in three configurations: default soft friction,
adaptive soft friction and adaptive hard friction. It checks the 24/24 contract,
retained self-collision geometry, all generated dynamics Jacobian columns,
orientation guards, finite full-horizon solutions and the exact initial state.
The adaptive extension checks sensor application before reference generation
and normal-coordinate constraints on a translated/sloped plane with zero and
nonzero position gain.

The initial combined model/contract run passed **2/2 in 49.83 seconds**, including
the adaptive coordinate/order regression. The three actual SQP solves use flat
terrain; the additional translated-slope checks validate reference and
constraint geometry rather than a sloped-terrain closed-loop simulation.

The follow-up `wolf_planner_configuration` regression exercises all four bundled
robots. It accepts their corrected nominal postures and rejects an initial or
default knee coordinate displaced by one full revolution, with the setting and
joint name in the diagnostic. It also rejects a reversed URDF position-limit
interval. Both task and reference knee coordinates now use the controller's
bounded negative branch. Aliengo's four reversed hip intervals are ordered in
the reduced model; this is not a hardware-limit certification.

The final follow-up model/contract/configuration run against the coherent
URDFDOM 6 underlay passed **3/3 in 49.99 seconds**. It reruns all three actual
SQP model configurations with the corrected postures and original-file collision
loader; the four-robot configuration check itself takes 0.04 seconds and does
not claim a full SQP solve for all four robots.

Controller/WBID/core tests cover named observation/contact mappings, guards for
missing/expired channels, pending mode-transition cancellation, reset-generation
behavior, named postural updates preserving arms, coherent reference buffers,
and rotation-only external force conversion. Their results are also documented
in the coordinated repositories.

## ROS 2 validation

Native ROS 2 validation uses an isolated RoboStack Humble SDK (rclcpp 16.0.23,
TF2 0.25.24) and the full numerical dependency set above. This uses actual ament,
rosidl, pluginlib, rclcpp and TF2 headers/libraries, without replacing them with
test stubs.

| Native check | Result |
| --- | --- |
| `wolf_msgs` generation/build/install | Passed |
| `wolf_planner_mpc` ament configure/build/install and independent consumer | Passed |
| `wolf_planner_interface` build/link/install | Passed |
| Default and adaptive plugin build/link/install | Passed |
| `wolf_planner` runtime library/executable build/link/install | Passed |
| In-process ROS 2 lifecycle tests with a synthetic controller, default and adaptive plugins, rebuilt against coherent URDFDOM 6 | **2/2 passed**, 50.44 s including first-use generated models |
| Real controller/WBID receiver with scripted references | **1/1 passed**, 1.44 s; both diagonals, assembled QP bounds and selective LF-wrench dropout |
| Real default/adaptive planner with real controller and WBID | **2/2 passed**, 56.72 s; first default run includes generated-model compilation |
| `wolf_controller_utils` and `wolf_estimation` dependencies | Native build/install passed |
| `wolf_wbid`, including ROS 2 task wrappers, RBDL and qpOASES | Native build/install passed; **3/3** contract/telemetry tests passed |
| `wolf_controller_core`, including state machine | Native build/install passed; **2/2** force-frame/trajectory-lifetime tests passed |
| `wolf_controller`, including ros2_control plugin and plot node | Native build/install passed; **2/2** MPC-contract/launch tests passed |
| Assembled `src/planner` workspace | Native `colcon list --topological-order` discovers exactly **11 ament packages**, without external OCS2 or the excluded perceptive package |
| ROS 2 setup scripts | `bash -n` passed; installer was not run and existing shell configuration was not modified |

The controller dependency chain was built with the genuine Humble SDK and
Eigen 3.4 headers selected for Wolf's existing RBDL dependency. The SDK's newer
Eigen package does not support an internal API used by that vendored RBDL; no
out-of-scope RBDL/Eigen 5 port was folded into this migration. Optional core
GUI/logger components and the unused Pinocchio state-estimator variant were
not part of this controller build. WBID's ROS dependencies now propagate through
ament targets instead of hardcoded `/opt/ros` include paths.

### Combined bringup

The native launch regression executes the real `LaunchService`, including
deferred timer actions, for **10 cases**. Process execution is intercepted and
robot/world description utilities are fixtures; no simulator or robot is
launched. It checks the controller-only case, default/adaptive selection,
namespaces, simulation time, parameter/file overrides and delayed spawners.
This caught and now covers the missing planner XML include, doubled planner
namespace and delayed spawner losing its enclosing namespace/clock. The test
uses the actual ROS 2 XML/Python launch parser and shipped planner launch file.

### Real controller and WBID

The optional gate in [tests/ros2_controller](../tests/ros2_controller/README.md)
uses the real `ControllerCore`, `ControllerRosWrapper`, lifecycle publishers,
WBID tasks and qpOASES solver. Its measured-state fixture enters ACTIVE through
the normal IDLE, INIT and STANDING_UP transitions, then holds the measured
posture while exercising MPC references. The authentic Spot SRDF and parameter
provenance are recorded with the fixture.

That integration work exposed and corrected two controller memory defects:
the trajectory interface lacked a virtual destructor despite base-pointer
ownership, and the bulk joint-state setter iterated over generalized coordinates
before adding the floating-base offset again. The latter was the cause of the
initial harness heap corruption. The fixture now follows the production indexed
setters and checks measured joints on every tick. A separate bulk-API regression
accepts 12 actuated values, rejects 18 generalized values and mismatched input
sizes before mutation, and checks measured state preservation. The corrected
controller-only stand-up also completed under the AddressSanitizer allocator;
that is not a claim that every dependency was built with ASan instrumentation.

The URDFDOM ABI mismatch was independently verified: the old and new headers
define different `urdf::JointLimits` layouts despite overlapping parser symbols.
It was not the diagnosis of the heap corruption. The coherent dependency
rebuild above removes that invalid mixed-library configuration.

The real receiver also revealed that ROS 2 postural telemetry paired actuated
joint names with floating-base vector rows and emitted six unnamed entries.
It now publishes one entry per named actuated joint, using the model-index map,
including arms. A dedicated regression checks all six telemetry arrays with a
shuffled joint order and an arm joint.

Finally, EXT assembled its QP without the force bounds used to zero disabled
contacts. A real diagonal transition left two swing forces near 111 N each and
failed floating-base torque reconstruction. The correction registers the bounds
in EXT and enables them there only for released contacts. EXT stance behavior
and legacy all-contact operation retain their previous bounds; WPG retains its
configured minimum/maximum forces. The native gate observes the assembled QP
through an unchanged, forwarding qpOASES wrapper and checks actual optimized
swing forces as well as finite controller torques.

The independent real-controller receiver gate passed **1/1 in 1.44 seconds**.
It reaches ACTIVE through 2,936 controller updates, adopts STANCE and both trot
diagonals with deliberately shuffled contact/joint names, and checks changed
references in all ten WBID channels. Its QP observer verified WPG limits,
unchanged EXT stance bounds and exact zero EXT swing bounds while forwarding
954 successful real solves before the dropout phase. Omitting only the LF
wrench then triggered the actual ANOMALY response and canceled EXT, while the
other nine WBID channels and planned-contact stream continued. These durations
and update counts describe the measured-input fixture, not a physical stand-up
or real-time performance benchmark.

Both complete planner/controller cases passed against the same coherent
underlay: **default 52.12 seconds**, **adaptive 4.60 seconds**. Each entered EXT
through the actual mode service, consumed finite advancing controller
observations, applied all ten WBID task references, and adopted STANCE plus both
diagonal contact sets. Changing waist, postural and force references and each
foot's actual swing references were required. Default/adaptive respectively
checked zero optimized swing force 326/332 times and forwarded 1,388/1,449
successful qpOASES solves before planner destruction. Destruction then triggered
the actual stale-stream ANOMALY response and canceled the EXT request. Recursive
library inspection selected the rebuilt Pinocchio and only URDFDOM 6, with no
missing libraries.

An independent reviewer reran the final frozen receiver and full planner gates
using a separate ROS domain and the same installed libraries. The receiver
passed **1/1 in 1.42 seconds**; the default/adaptive pair passed **2/2 in 16.46
seconds** with a warm generated-model cache. Source review confirmed that the
observing solver forwards the unchanged problem to qpOASES, and independent
dynamic-library inspection confirmed the coherent Pinocchio/URDFDOM selection.
The varying update/solve counts and wall times are not a benchmark.

This gate does not load `controller_manager` or the ros2_control hardware
plugin. The measured posture is fixed after the stand-up fixture and all four
measured contact flags stay true while planned support changes. Consequently,
it establishes production software integration and failure handling for these
fixtures; it does not establish physical gait stability, actuator performance,
hardware lifecycle behavior, or meeting the nominal 200 Hz controller deadline.

The native runtime test hosts the real installed planner/plugin and a synthetic
controller in one `SingleThreadedExecutor`, in a unique test namespace. It
checks version/name/frame parameter handshakes, real SQP policy output, all
eleven reference channels, finite data, named joints/contacts, normalized
quaternions and the relative observation epoch. It exercises guarded MPC
activation, rejection of legacy 48-input observations, stopped reference output,
inactive-state rearming and loss of a foot-reference subscriber. Both active
plugins pass, including adaptive sensor construction/registration and flat-plane
fallback. Source and reproduction commands are in
[tests/ros2](../tests/ros2/README.md).

An attempted cross-process test could not discover peers because this sandbox
rejects network-interface enumeration (`getifaddrs: EPERM`). The successful
in-process tests do not establish discovery across processes, hosts or DDS
implementations. No network restriction was bypassed. The RoboStack SDK also
suppresses ament's library-path hook globally; its isolated consumer test used
explicit runtime library paths. The production package uses the standard
`ament_export_targets(... HAS_LIBRARY_TARGET)` registration.

This environment is not an Ubuntu robot deployment image. A native SDK build
does not establish Jazzy compatibility, a complete robot's dependency closure,
closed-loop stability or target-machine deadline compliance.

## Reproduce the tests

Numerical-only and full backend instructions are in
[wolf_planner_mpc/README.md](../wolf_planner_mpc/README.md).
For the actual Wolf model tests, first install the full robotics backend, then:

```sh
cmake -S tests -B build/contracts \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=/path/to/full/numerical/install
cmake --build build/contracts --parallel 2
ctest --test-dir build/contracts --output-on-failure
python3 wolf_planner_mpc/tools/verify_vendor.py
```

Activate the numerical dependency environment for runtime library discovery as
well as CMake discovery. `tests/COLCON_IGNORE` keeps this deliberately standalone
test driver out of ament package discovery. Set
`-DWOLF_PLANNER_TEST_MODEL=OFF` only for a quick contract-only run; that does not
replace the model gate.

From the sourced full ROS workspace:

```sh
colcon test --packages-select wolf_planner_mpc wolf_controller wolf_wbid wolf_controller_core
colcon test-result --verbose
```

The simulator and hardware checks still required for deployment are listed in
[ROS2_MPC_MIGRATION.md](ROS2_MPC_MIGRATION.md). No hardware operation is part of
these recorded tests.
