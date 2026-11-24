# Validation record

Date: 2026-11-24. These checks distinguish numerical/model evidence from ROS
transport evidence and from closed-loop robot behavior. Test duration includes
build/generated-model/test work and is not an MPC deadline measurement.

## Numerical backend

| Configuration / check | Result |
| --- | --- |
| GCC 14.2, CMake 4.4.5, Eigen 3.4.1, Boost 1.90; numerical-only build | Passed; 1/1 regression, 0.36 s |
| GCC 14.2, Eigen 3.4.1, Boost 1.83, Pinocchio 2.7.0, HPP-FCL 2.4.4, URDFDOM headers 1.1.2 | Passed; 2/2 numerical/Go1 regressions, 14.12 s |
| Installed standalone CMake consumers | Passed; numerical and Go1 consumers link through installed targets/includes |
| Native ament backend build/install/consumer | Passed; all three exported targets, ament package discovery, linked solver/robotics symbols from the isolated install |
| Source provenance check | Passed; 854 copied files and two recorded patches |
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

The final combined model/contract run passed **2/2 in 49.83 seconds**, including
the adaptive coordinate/order regression. The three actual SQP solves use flat
terrain; the additional translated-slope checks validate reference and
constraint geometry rather than a sloped-terrain closed-loop simulation.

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
| In-process ROS 2 lifecycle tests, default and adaptive plugins | **2/2 passed**, 3.50 s with generated models cached |
| `wolf_controller_utils` and `wolf_estimation` dependencies | Native build/install passed |
| `wolf_wbid`, including ROS 2 task wrappers, RBDL and qpOASES | Native build/install passed; **2/2** contract tests passed |
| `wolf_controller_core`, including state machine | Native build/install passed; **1/1** force-frame test passed |
| `wolf_controller`, including ros2_control plugin and plot node | Native build/install passed; **1/1** MPC-contract test passed |

The controller dependency chain was built with the genuine Humble SDK and
Eigen 3.4 headers selected for Wolf's existing RBDL dependency. The SDK's newer
Eigen package does not support an internal API used by that vendored RBDL; no
out-of-scope RBDL/Eigen 5 port was folded into this migration. Optional core
GUI/logger components and the unused Pinocchio state-estimator variant were
not part of this controller build. WBID's ROS dependencies now propagate through
ament targets instead of hardcoded `/opt/ros` include paths.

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
