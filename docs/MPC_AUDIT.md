# MPC audit and extraction decisions

Audit date: 2026-11-24. The baseline is Wolf planner
`677d67c3d3fa3b7e6718aea39d68a65b824e969d` and the Wolf OCS2 fork
`0b54fe64361199f205884c3d38ad537e33ee9ace`. The migration intentionally preserves
this numerical lineage rather than combining a ROS port with a wholesale
upstream solver upgrade.

## What the existing planner actually runs

The default, adaptive and excluded perceptive wrappers all construct
`ocs2::SqpMpc`. Their common `LeggedInterface` previously loaded DDP and nonlinear
IPM settings as well, but neither solver was used by those wrappers.

The active path is:

1. The controller publishes its measured centroidal state, contact-force/joint
   velocity input and measured contact mode.
2. The reference manager combines commanded motion, a prescribed gait schedule
   and swing constraints. The adaptive variant additionally updates its plane
   and force-based reflexes.
3. `SqpMpc` repeatedly invokes `SqpSolver`. The solver discretizes the finite
   horizon with multiple shooting, evaluates dynamics/cost/constraint
   approximations and constructs a structured quadratic subproblem.
4. The HPIPM adapter solves that QP using BLASFEO kernels. The SQP update and line
   search produce the next trajectory; subsequent solves reuse the previous
   solution when warm starting is enabled.
5. The MPC/MRT interface transfers a policy to the runtime thread, which evaluates
   it at the current observation time and reconstructs base, foot, joint and
   contact-force references.
6. `wolf_controller` passes those references and planned support contacts to
   `wolf_wbid`, which solves its own inverse-dynamics problem and produces the
   torque command.

The MPC QP and WBID QP have different variables, constraints and time scales.
Removing HPIPM because WBID already has an optimization backend would require a
new MPC backend implementation and equivalence/performance tests.

The checked-in Spot task requests full centroidal dynamics, a 1.0-second
horizon, a 0.015-second SQP grid, one SQP iteration per update, three SQP workers,
RK2 discretization and a nominal 100 Hz MPC update rate. These are configuration
values, not measured performance guarantees. Other robot task files remain
independent configurations.

## State, input and contact convention

For the supported quadruped model, both state and input have 24 entries:

| Vector slice | Meaning |
| --- | --- |
| State `[0:3]` | Linear centroidal momentum / mass, equal to COM velocity in world axes |
| State `[3:6]` | Angular centroidal momentum / mass in world axes |
| State `[6:9]` | Floating-base position in world axes |
| State `[9:12]` | Unwrapped yaw, pitch, roll, using ZYX Euler coordinates |
| State `[12:24]` | Twelve actuated leg joint positions |
| Input `[0:12]` | Four 3D contact forces in world axes |
| Input `[12:24]` | Twelve actuated leg joint velocities |

Slice endpoints are exclusive. The first six state entries are not a generic
base twist. The runtime uses the centroidal mapping to recover base velocity
and converts Euler derivatives to a global angular-velocity vector.

Wolf's vector/contact-name order is **LF, LH, RF, RH**. The retained OCS2 mode
encoding assigns physical bits **LF=8, RF=4, LH=2, RH=1**. Thus the bit weights in
Wolf vector order are `[8, 2, 4, 1]`. Local adapters make that mapping explicit;
the gait enum is not silently renamed. Tests cover individual feet, lateral
pairs and both trot diagonals.

The optimal-control problem keeps centroidal dynamics, base/joint tracking,
contact-force and joint-velocity penalties, zero force during swing, no-slip
stance velocity, swing normal velocity, friction and self-collision terms.
Contact timings come from the gait schedule; this is not a contact-sequence
search or a general terrain foothold planner.

## Extraction boundary

`wolf_planner_mpc` embeds 854 files from the pinned fork and uses an explicit
allowlist of 114 C++ translation units. The source snapshot is approximately
7.5 MB. Its three public CMake targets are `wolf_planner_mpc::solver`,
`wolf_planner_mpc::robotics` and the aggregate `wolf_planner_mpc::mpc`.

| Retained component | Reason |
| --- | --- |
| Core, optimal-control transcription, SQP, MPC/MRT | Active optimization and policy path |
| HPIPM adapter + HPIPM + BLASFEO | Structured quadratic subproblems |
| Eigen | Numerical algebra throughout the stack |
| CppAD + CppADCodeGen | Model/cost/constraint differentiation and generated libraries |
| Boost headers + Filesystem | Existing `.info` parsing and generated-library management |
| Pinocchio + centroidal model helpers | URDF model, dynamics and end-effector kinematics |
| HPP-FCL + self-collision interfaces | Existing collision constraints; removing them would change the task |
| Legged gait/spline and rotation utilities | Prescribed contact schedule and reference conversion |
| Threads and dynamic-library loading | Solver workers and generated model loading |

Unused DDP/SLQ, OCS2 nonlinear IPM, SLP/Frank-Wolfe, loop shaping, examples,
robot-assets repositories, ROS 1 adapters, OCS2 visualizers, Python bindings,
MPC-Net, Raisim, Boost.Log, mandatory OpenMP and QP-test dependencies are absent
from the new build. Dead DDP/IPM settings were removed from Wolf's interface and
robot task files. Unused legacy whole-body-controller and Kalman-filter blocks
were also removed from these task files; Wolf's controller and estimator use
their own configuration. The nonlinear OCS2 IPM removal does not remove HPIPM's required
QP interior-point method.

Copied source keeps its upstream namespaces and include paths. For example,
`hpipm_catkin` survives as a header directory name only; catkin is not a build
dependency. This reduces numerical churn and keeps upstream comparisons useful.
Wolf-specific code stays outside the vendor snapshot.

## Issues corrected during the migration

| Finding in the existing path | Change and consequence |
| --- | --- |
| Controller allocated 48 input entries and put joint velocities at `[36:48]` | Publishes the actual 24-input contract, with velocities at `[12:24]` |
| Joint state publication depended on positional indexing | Explicit named model mapping; arm joints do not shift the leg vector |
| LH/RF contact bits conflicted with Wolf vector order | Shared physical-bit convention in observation, swing, reference and output paths |
| Postural output accumulated entries and included the floating base; ROS 2 receiver was empty | Fixed-size named actuated-joint positions/velocities; WBID applies them while preserving unrelated joints |
| Planned contact schedule did not reach WBID EXT constraints | Named contact-reference stream now controls planned support contacts |
| Force conversion applied an affine transform, adding translation to a vector | Applies rotation only, retaining raw external force data to prevent repeated rotation |
| Contact telemetry labeled world data as a base frame | World positions and forces now carry a consistent world frame |
| Base angular velocity was assembled from incorrectly ordered Euler rates | Uses the explicit ZYX-derivative-to-world-angular-velocity mapping |
| Startup and subsequent observations used different time origins | One relative epoch per planner session; backwards time and expired policies are rejected |
| Default/adaptive friction implementations defined different classes with the same C++ symbol | One shared cone implementation and a uniquely named adaptive subclass, selected through a virtual factory |
| `verbose` was accidentally passed as the hard-friction constructor argument | Independent `hard_friction_constraint` parameter; default `false` preserves the shipped soft-friction behavior |
| Adaptive terrain/force initial data was uninitialized | Deterministic level-plane/zero-force initialization and validated samples |
| Adaptive reflexes were updated for every future target knot and decayed by call count | One current-measurement update per solve and elapsed-time-based hold/decay |
| Adaptive loop indexed an N-1 event-time array using N contact phases | Removed the unused out-of-bounds loop |
| Adaptive base alignment used inconsistent slope/height conventions | Preserves yaw, aligns body Z with the plane normal, maintains constant normal clearance at target XY |
| Adaptive constraint projected onto the plane normal but consumed world-Z spline values | Uses a single signed normal coordinate, including the plane offset, for both spline and constraint |
| Ordinary synchronized modules update after the reference manager | Adaptive sensor snapshots are applied before reference generation so references and friction use the same plane within a solve |
| Sparse Gauss-Newton helper read past the final Jacobian row | Minimal recorded bounds patch and explicit value/gradient/Gauss-Newton Hessian regression |

The ROS runtime additionally validates dimensions, finite values, orientation,
joint/contact names, world frame, observation time, policy horizon and required
subscribers. Controller-side guards cover loss of planned contacts and any of
the ten WBID reference channels after adopting an MPC stream. Both sides retain
explicit stopped-session behavior; fresh messages alone do not rearm a fault.

## Adaptive scope and assumptions

The adaptive planner models a single upward plane with unit normal `n` and
offset `d = n.dot(center)`. The base target maintains its configured normal
clearance. The swing spline uses `s = n.dot(foot_position)` and the constraint is
`n.dot(foot_velocity) - s_dot + gain * (n.dot(foot_position) - s) = 0`.
The plane is frozen during each solve. Flat terrain reduces to the ordinary
world-Z formulation. Step-height and reflex-height values describe normal
clearance in this mode.

Force reflexes alter swing height, not gait timing or terrain foothold
selection. They count distinct impacts, bound the extra height and decay with
elapsed observation time. Contact samples expire; unusable or stale odometry
falls back to the measured centroidal COM velocity for reflex direction.
The terrain policy intentionally holds the last valid plane indefinitely. It
does not establish freshness of a changing map or a moving surface.

## Provenance and future maintenance

`wolf_planner_mpc/third_party/ocs2/upstream_manifest.json` records original paths
and hashes. The two small vendor patches are separately recorded: a compatible
Pinocchio distance-header include, and the sparse Gauss-Newton array bound.
`tools/verify_vendor.py` checks every copied file and declared patch.

The QP revisions are the fork's pinned pair:
BLASFEO `ae6e2d1dea015862a09990b95905038a756ffc7d` and
HPIPM `255ffdf38d3a5e2c3285b29568ce65ae286e5faf`.
Installed-library mode is the default; fetching requires an explicit CMake
option. Original OCS2, CppAD, CppADCodeGen and QP notices remain available and
installed. The complete bundle is not exclusively BSD-licensed.

Keep numerical extraction, ROS integration and future solver upgrades as
separate reviewable changes. A newer upstream ROS 2 branch can inform API work,
but it is not evidence that its numerical or Pinocchio versions reproduce this
fork's behavior. See the [validation record](VALIDATION.md) for actual evidence
and the [migration guide](ROS2_MPC_MIGRATION.md) for outstanding integration
checks.

### Source references

- [Wolf planner baseline](https://github.com/graiola/wolf_planner/tree/677d67c3d3fa3b7e6718aea39d68a65b824e969d)
- [Wolf OCS2 baseline](https://github.com/graiola/ocs2/tree/0b54fe64361199f205884c3d38ad537e33ee9ace)
- [OCS2 algorithm overview](https://leggedrobotics.github.io/ocs2/overview.html)
- [OCS2 optimal-control modules](https://leggedrobotics.github.io/ocs2/optimal_control_modules.html)
