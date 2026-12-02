# ROS 2 MPC migration and integration

This migration keeps the numerical solver in `wolf_planner`, ports the active
default/adaptive runtime to ROS 2, and adds the matching controller/WBID contract.
Build the coordinated repository versions into a Docker image through
`wolf-setup` or Tactix's existing managed provider build. The planner accompanies
the controller in the compiled application image and robot launch. A planner-only
checkout against an older controller is deliberately rejected by the contract
handshake.

## Source layout

The runtime remains a reusable set of source repositories. The advanced
[planner.repos](../manifests/planner.repos) manifest places these siblings under
`src/planner/` when maintainers import it with `vcs import src`:

| Repository | Role in this workspace |
| --- | --- |
| `wolf_planner` | All five active planner packages, including the numerical backend |
| `wolf_controller` | ROS 2 observation publisher, mode service and MPC stream guard |
| `wolf_controller_core` | Planned support contacts, force-frame correction and control-state response |
| `wolf_wbid` | Named postural, Cartesian and wrench reference consumption |
| `wolf_controller_utils` | Existing controller support dependency |
| `wolf_msgs` | Existing ROS 2 message/service definitions; no separate OCS2 messages |
| `wolf_estimation` | Existing controller estimation dependency |
| `wolf-setup` | ROS 2 Jazzy Docker image build; controller and planner compiled together by default |

Normal standalone image construction uses the coordinated WoLF checkout selected
by `wolf-setup`, including the public robot descriptions. The smaller manifest
above is for custom builder workspaces and does not include those description
and simulator dependencies. Tactix C2's `nav2:ugv_ros2` provider
manifest owns its managed layout: the recursive WoLF checkout lives below
`source/nav2/wolf`, including the controller, planner and `wolf_descriptions`
with Vision60. Themis and Humvee retain their own description checkouts below
`source/nav2/`. C2 source sync stages the selected packages into the single
`workspaces/providers/nav2/ugv_ros2/src` workspace and rejects duplicate eligible
packages. That workspace is compiled during the provider image build; the
runtime receives its installed packages. Vision60 does not require a separate
source checkout.

Use the C2 manifest for that managed integration. For an existing standalone
workspace, move or reuse its current checkouts and select the coordinated
revisions before importing another copy. Normal robot model, numerical and
hardware dependencies must be available in the workspace or underlay.

## Build and dependency policy

The active packages use ament, C++17, imported CMake targets, ROS 2 pluginlib and
Python launch files. OCS2's catkin wrappers and ROS 1 transport are not built.
The inactive ROS 1 perceptive source was removed on 2026-12-02. Its historical
audit is retained as future requirements; no ROS 1/ANYbotics terrain package is
installed or discovered.

Follow the root README's `wolf-setup` Docker image build and paired launch.
Setup provisions the pinned numerical pair, compiles the controller/planner
closure and supplies `WOLF_PLANNER_MPC_NUMERICAL_PREFIX` while building the image.
The runtime entrypoint sources `/opt/wolf_ws/install/setup.bash`; its ament hook
selects `/opt/wolf_ws/numerical` for runtime library discovery and downstream
CMake builds. Configuration checks both package configurations and imported
libraries against the selected prefix, rather than recording an unrelated
numerical ABI. The prefix stays at the same path in builder and runtime layers;
moving it requires rebuilding. Startup does not invoke colcon or install source
dependencies, and WoLF does not distribute Debian packages.

For a manual CMake build inside a builder/development container, use
`-DWOLF_PLANNER_MPC_FETCH_QP_DEPS=ON` to fetch the
pinned HPIPM/BLASFEO pair, or supply installed libraries through
`CMAKE_PREFIX_PATH`. The raw package defaults to no network download; setup's
normal image build explicitly enables provisioning, with an offline option
for prepared dependencies. WBID retains its existing optimization backend.

The tested numerical dependency generation is Pinocchio 2.7.0/HPP-FCL 2.4.4.
ROS distribution selection alone does not select a proven numerical dependency
set. Jazzy is the supported workspace target. Consult [ROS2_ONLY_VALIDATION.md](ROS2_ONLY_VALIDATION.md)
for current numerical and native ROS results; historical Humble validation is
not a Jazzy deployment qualification.

The first use of a robot model may compile generated derivative libraries.
For standalone model use, `model_settings.modelFolderCppAd` in `task.info`
selects a writable cache root. ROS nodes use a per-user cache beneath
`XDG_CACHE_HOME` or `HOME/.cache`, with a per-user temporary-directory fallback;
the absolute `codegen_cache_directory` launch/ROS parameter overrides it.
The model layer derives a content key from the complete task, URDF and reference
files and the exported numerical/compiler ABI. ROS plugins also isolate each
DDS domain and fully qualified node name to prevent concurrent robots writing
the same generation directory. Give concurrently running planners distinct
fully qualified node names within each DDS domain; duplicate node identities
in one domain are not a supported launch.
Model or configuration changes therefore invalidate
previous generated models automatically. The retained
generator uses its upstream native-CPU/fast-math compiler defaults; copying a
cache between unlike machines is not a validated deployment procedure.

## Launch and configuration

Use the robot's existing launch as the normal entry point. The commands in this
section run inside the compiled application container; `wolf-setup/run_docker.sh`
opens a shell or accepts them after `--`:

```sh
ros2 launch spot_description controller.launch.xml robot_name:=spot
# Or: ros2 launch go1_description controller.launch.xml robot_name:=go1
```

Spot, Go1 and Vision60's `controller.launch.xml` entry points and the generic
controller bringup default to `launch_planner:=true` and
`planner_autostart:=true`. The operator must still request stand-up. Autostart
waits for the actual ACTIVE posture, a valid policy, subscribers and complete
fresh references before requesting guarded MPC mode. It never requests a
posture, lifecycle activation or body motion.

The description adapter exports the planner URDF from the selected robot xacro,
including the chosen physical sensor payload. Paired commands use only the
controller-selected twist: pose goals/manual gait commands are disabled,
nonzero motion selects `trot`, and zero or stale motion selects `stance`. The
same namespace and clock reach both components. The generic entry point also
accepts all configuration overrides:

```sh
ros2 launch wolf_controller wolf_controller_bringup.launch.xml \
  robot_model:=spot robot_name:=spot planner_type:=adaptive use_sim_time:=true
```

Its `planner_urdf_file`, `planner_task_file`, `planner_reference_file`,
`planner_gait_file` and `planner_params_file` arguments forward to the planner.
The planner include owns its namespace outside the controller namespace group;
both use `robot_name` exactly once. Simulation time reaches both launches and
the delayed controller spawner retains its namespace/clock after the enclosing
launch scope exits. Additional planner YAML is still applied last. Normal robot
descriptions, controller configuration and simulator dependencies remain required
by that entry point.

Use `launch_planner:=false` for a controller-only session, or
`planner_autostart:=false` to observe policies before manually requesting guarded
MPC mode. These are explicit development/diagnostic options.

### Separate planner node for debugging

The shared planner launch and per-plugin wrappers remain available when a
developer already has the controller running. Supply its exact generated robot
model, matching namespace and configuration:

```sh
ros2 launch wolf_planner launch_planner.launch.py \
  robot_name:=spot robot_model:=spot urdf_file:=/absolute/path/to/spot.urdf \
  planner_type:=default use_sim_time:=true autostart:=false
```

Use `planner_type:=adaptive` for plane/reflex adaptation. The shared launch
accepts `urdf_file`, `task_file`, `reference_file`, `gait_file`, `params_file`,
`planning_frame`, `controller_prefix`, `controller_node`,
`hard_friction_constraint`, `visualize`, `config_package`, `config_directory`,
`allow_goal_commands`, `codegen_cache_directory`, the managed velocity-gait
parameters below and `rviz`. An additional parameter file is applied last.
The common `wolf_description_utils/planner.launch.py` adapter supplies the
generated robot model, including Vision60. Its tuning resolves from
`wolf_planner/config/robots/vision60` through the same configuration convention
as Spot and Go1. A direct `wolf_planner` launch for Vision60 must supply the
matching `urdf_file`; the planner repository contains no duplicate generated
Vision60 model. Standalone launches keep autostart disabled unless explicitly
enabled.

The bundled models are examples of the required reduced model. At startup the
planner checks four point contacts, twelve actuated joints, unique contact names
and exact agreement between task joint order and the reduced Pinocchio model.
Use matching generated URDF/configuration and explicit names for a modified
robot. The message contract does not support arbitrary extra actuators merely
by resizing an array; the controller can retain arm references separately.

Startup also validates `initialState` and `defaultJointState` against the
reduced URDF's scalar joint position limits. It rejects non-finite postures,
invalid limit intervals and values on a different angular branch. The retained
Spot, A1, Go1 and Aliengo knee postures previously used a positive angle one full
revolution above the negative, bounded controller coordinate; both task and
reference files now use the equivalent in-limit angle. Aliengo's four reversed
hip intervals are ordered as `[-pi, pi]` in this reduced model. That interval
defines the model's scalar coordinate branch; it is not a certification of
hardware travel limits. These startup checks do not add joint-limit constraints
to the SQP problem or replace deployment-specific controller limits.

### Principal runtime parameters

These are node/standalone defaults. Paired robot launches override `autostart`
to true, disable pose goals, and configure the managed velocity gait.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `planning_frame` | `world` | Actual common inertial frame, without a leading slash |
| `controller_prefix` | `wolf_controller` | Relative controller topic/service prefix |
| `controller_node` | `wolf_controller` | Node exposing the MPC contract parameters |
| `topic_prefix` | `wolf_planner` | Relative planner command/diagnostic prefix |
| `contact_order` | `[LF, LH, RF, RH]` | Required physical role order of task contacts |
| `foot_reference_tasks` | `[lf_foot, lh_foot, rf_foot, rh_foot]` | WBID task IDs in that role order |
| `base_reference_task` | `waist` | WBID base Cartesian task ID |
| `hard_friction_constraint` | `false` | Preserves the previously shipped soft-friction configuration; `true` explicitly selects hard inequalities |
| `autostart` | `false` | Request guarded MPC mode after readiness |
| `autostart_delay` | `0.2 s` | Minimum interval after the first usable reference stream |
| `startup_timeout` | `10.0 s` | Bounds contract, initial-policy/subscriber and mode-acceptance waits |
| `observation_timeout` | `0.25 s` | Maximum steady receipt age of controller observations |
| `controller_state_timeout` | `1.0 s` | Maximum steady receipt age of controller-state messages |
| `command_timeout` | `0.5 s` | Converts an expired nonzero twist command to a zero-velocity target |
| `velocity_gait` | empty | Gait for controller-selected motion; paired robot launches select `trot` |
| `idle_gait` | `stance` | Managed zero/timeout gait; must use all four contacts |
| `gait_linear_start` / `gait_linear_stop` | `0.03` / `0.01 m/s` | Planar velocity hysteresis; start must exceed stop |
| `gait_angular_start` / `gait_angular_stop` | `0.04` / `0.02 rad/s` | Yaw-rate hysteresis; start must exceed stop |
| `sensor_timeout` | `0.5 s` | Adaptive contact/odometry freshness interval |
| `visualize` / `visualization_frequency` | `true` / `10 Hz` | Predicted path and contact/force markers |
| `visualize_collisions` | `false` | Optional self-collision markers |
| `set_thread_priority` | `false` | Explicit opt-in to the planner worker's priority request |

QP/SQP worker settings remain in the task file. The ROS parameter for planner
thread priority does not replace every numerical worker setting.

## ROS contract

All names below are relative to the robot namespace; for `robot_name:=spot`,
prepend `/spot/`. Prefix/task parameters can change the corresponding names.

| Direction | Topic / service | Type and meaning |
| --- | --- | --- |
| Controller → planner | `wolf_controller/mpc_observation` | `wolf_msgs/msg/MpcObservation`, 24-state/24-input observation |
| Controller → planner | `wolf_controller/controller_state` | `wolf_msgs/msg/ControllerState`, ACTIVE state and mode telemetry |
| Controller command selection → planner | `wolf_planner/twist` | `geometry_msgs/msg/Twist`, body-axis linear velocity in m/s and yaw rate in rad/s |
| Standalone user → planner | `wolf_planner/goal` | Optional `geometry_msgs/msg/PoseStamped` planar position/yaw goal; disabled in managed navigation |
| Standalone user → planner | `wolf_planner/gait` | `std_msgs/msg/String` preset name; disabled with automatic velocity-gait selection |
| Planner → user | `wolf_planner/available_gaits` | Transient-local `std_msgs/msg/String`, accepted gait list |
| Planner → controller | `wolf_controller/reference/<foot>` | Four `wolf_msgs/msg/Cartesian` foot position/velocity references |
| Planner → controller | `wolf_controller/reference/<foot>_wrench` | Four `wolf_msgs/msg/Wrench` world-force references |
| Planner → controller | `wolf_controller/reference/waist` | `wolf_msgs/msg/Cartesian`, base pose and world twist |
| Planner → controller | `wolf_controller/reference/postural` | `wolf_msgs/msg/Postural`, named actuated-joint positions/velocities |
| Planner → controller | `wolf_controller/reference/contacts` | `wolf_msgs/msg/ContactForces`, named planned stance flags |
| Planner → controller | `wolf_controller/set_control_mode` | `wolf_msgs/srv/String`, guarded `MPC` action or `WPG` request |

The planner additionally republishes its relative-time observation on
`wolf_planner/mpc_observation` for inspection. The complete state/input mapping
is in [MPC_AUDIT.md](MPC_AUDIT.md).

Twist commands are clamped to the configured displacement/rotation limits;
there is no second joystick-style scaling. Goals are transformed through TF2
into the planning frame, then interpreted as XY/yaw targets at nominal height.
The adaptive planner aligns those targets to its current plane. Malformed gait
presets are excluded with a diagnostic instead of reaching upstream assertions.
The ROS 1 virtual-keyboard/RTGUI and twist-mux launch wiring were removed; clients
can publish these explicit ROS 2 command topics in standalone mode.

Managed navigation configures `allow_goal_commands=false` and
`velocity_gait=trot`. The controller owns velocity arbitration; the planner
creates neither a competing pose-goal input nor a manual gait input in this
mode. Motion exceeding either start threshold selects trot. Once moving, the
planner retains that gait through the intermediate hysteresis band, returning
to stance when both speeds reach their stop bands. Values in the stationary
deadband produce a zero target. A zero command or expired command also resets
the policy to stance. Target velocity changes on command receipt; gait changes
are buffered and applied at the existing solver horizon boundary, with the
gait scheduler's stance transition. This is not an instantaneous physical stop.
Activation and reactivation always begin in stance and require a fresh command.
No gait setting stands up the robot or bypasses the controller MPC guard.

### Frames and identity

Before planning output is accepted, the planner reads these controller
parameters: `mpc_contract_version` (must be 2), `mpc_joint_names`,
`mpc_contact_names`, and `mpc_world_frame`. The joint/contact lists must match
the task model exactly and the controller frame must equal `planning_frame`.
No frame is silently relabeled to `odom` or a robot-name-prefixed frame.

Cartesian and wrench MPC references use explicit `world` frames. Postural
references use names and include all twelve MPC leg joints. Planned contacts
use each expected foot name exactly once; duplicates, missing names and
unknown names do not update the contact command. The controller's contact
telemetry now also labels its world positions and forces consistently.

WBID applies the planned support flags before assembling the EXT problem.
Released contacts have exactly zero force bounds, matching their exclusion
from floating-base dynamics. EXT stance forces retain the existing friction
constraints without adopting WPG's configured positive minimum or finite force
caps. WPG continues using its own bounds and gait-generator contacts.

The `wolf_controller/postural` diagnostic message now contains one entry per
named actuated joint, with every position/velocity/reference/error value mapped
to that joint's generalized coordinate. For the twelve-joint models it contains
twelve entries; arms add named entries. Consumers of the old eighteen-entry
layout must use the message's names. The ROS message definition is unchanged.

Four wrenches, four feet, the base and postural reference form ten WBID channels;
the planned-contact command is the eleventh required stream. References share
a ROS timestamp, but independent DDS topics are not an atomic policy snapshot.
Per-channel receipt-age and validity guards detect missing/stale accepted data.
These timestamps describe validated callbacks, not proof that the control thread
has consumed every task sample: a failed real-time buffer try-lock can retain an
earlier reference for that update. The guards also do not guarantee that every
control update consumes one common message generation. An atomic aggregate
message and explicit consumption deadlines would be a separate transport change.

### Adaptive sensor policy

The adaptive defaults are `wolf_controller/terrain_estimation`,
`wolf_controller/contact_forces`, and `odometry/robot`, with override parameters
`terrain_topic`, `contact_forces_topic`, and `odometry_topic`.
Callbacks only validate and buffer samples. The solver thread applies them
before building references, then uses the same snapshot throughout the solve.

Terrain samples require a finite center and an upward, nondegenerate normal in
the planning frame. Startup uses a level plane through the origin. The most
recent valid plane is held without a freshness deadline; this is an explicit
static-plane assumption. Contact samples require coherent arrays and a complete
named foot set. When they expire, zero forces/false contact flags prevent stale
measurements from triggering more obstacle reflexes.

Odometry is used only with the actual planning parent frame and a valid child
frame/orientation. Child-axis twists are rotated into world axes. A typical
`odom`-frame publisher is not implicitly treated as `world`; missing, stale or
incompatible odometry falls back to the measured centroidal COM velocity for
reflex direction.

## Startup, faults and restart

1. Start the controller normally and use its existing procedure to reach ACTIVE.
   The planner does not perform the stand-up/activation action.
2. The planner validates the controller contract, establishes a single relative
   observation-time epoch and starts its joined MPC worker.
3. It waits for a usable policy and subscribers on the complete reference set.
   Initialization and service waits have configured deadlines.
4. Request `data: MPC` on `set_control_mode`, or enable `autostart`. The controller
   accepts this action only with ACTIVE state, a valid observation mapping, fresh
   contacts acknowledged by the control thread, and all ten fresh validated
   WBID channels. Its underlying mode and
   telemetry remain `EXT`.
5. Normal mode changes retain the controller's existing support-phase behavior.
   If a pending EXT request outlives its reference stream, it is canceled before
   an EXT control update can use the expired data.

Malformed observations, backwards observation time, invalid/expired policies,
lost required subscribers, worker errors and timeouts stop reference publication
and latch a planner fault. The planner requests WPG asynchronously. If an
adopted MPC stream expires during EXT, the controller calls its existing
`emergencyStop()` on the control thread: ANOMALY zeros desired joint velocities
and performs the existing stand-down impedance response before IDLE. A normal
WPG request alone cannot guarantee an immediate transition during swing.

The controller's `mpc_contact_reference_timeout` (default 0.25 seconds) guards
both planned contacts and the adopted WBID channels. Receipt age uses a steady
clock. Invalid messages cannot renew freshness, and reset generations prevent
an old in-flight callback from restoring readiness. Fresh messages alone do not
restart a faulted planner; the controller must leave ACTIVE before a new session.
Both `MPC` and direct `EXT` mode requests, including mode-toggle entry, require
the same ACTIVE posture, complete fresh reference set and controller-thread
readiness checks. The unguarded legacy EXT entry is removed. Every external
client must provide the named planned-contact stream and all ten WBID channels.

`use_sim_time` affects ROS timestamps. The receipt watchdogs intentionally use
wall/steady time, so pausing a simulation long enough expires the stream. The
observation time still follows accumulated controller update periods. Validate
pause, clock reset and restart behavior explicitly in the simulator.

## Completion and deployment checks

The source migration includes the embedded backend, five active ament packages,
default/adaptive plugins, launch/configuration/visualization, named controller
contract, postural/support integration, coordinated manifest and regression
tests. See [ROS2_ONLY_VALIDATION.md](ROS2_ONLY_VALIDATION.md) for the current
build/runtime checks and [VALIDATION.md](VALIDATION.md) for the historical
2026-11-24 embedded-SQP receipt.

The native integration gate in
[tests/ros2_controller](../tests/ros2_controller/README.md) uses the actual
controller state machine, ROS wrapper and WBID solver with deterministic
measured inputs. It exercises the normal stand-up path and planned contact
transitions without a physics plant or hardware interfaces. This is the software
integration gate; simulated robot behavior and target-machine timing remain the
deployment gates below. Rebuild the complete coordinated controller chain after
the lifecycle and process-isolation changes, which change C++ class layouts.

Before merging into a robot deployment branch, run these checks on the intended
ROS distribution, dependency versions and robot configuration:

- Build the complete controller/planner workspace with the actual robot's
  existing dependencies, then run its package and numerical tests.
- In simulation, verify standing and both trot diagonals: planned contacts,
  measured contacts, swing-foot force, stance constraints and joint-name mapping
  must agree at each transition. Preserve unrelated arm references if present.
- Exercise controller pause/restart, ROS clock reset, planner restart, and loss
  of each reference producer. Drop a channel during swing and verify the actual
  ANOMALY/stand-down transition, with no stale support constraint accepted.
- Check goal transforms, namespace overrides, nonzero yaw, translated/sloped
  terrain, stale adaptive sensors and terrain-estimator startup. Validate the
  hold-last-plane assumption for the deployment environment.
- Measure cold code generation, warm solve latency distribution, missed updates,
  CPU/worker scheduling and controller deadline margin on the target computer.
  Portable BLASFEO is the default; architecture-specific tuning requires new
  numerical and timing checks.

The current integration work and evidence are recorded in
[ROS2_ONLY_VALIDATION.md](ROS2_ONLY_VALIDATION.md). Native tests include actual deferred launch
events, all four retained configuration branches, and an optional real
controller/WBID test in `tests/ros2_controller`.

Perceptive terrain planning, arbitrary contact topology, a newer Pinocchio/Coal
generation and atomic cross-topic policy transport remain separate changes.
[PERCEPTIVE_MIGRATION.md](PERCEPTIVE_MIGRATION.md) identifies the exact ROS 1
terrain dependencies, existing planning defects, minimal ROS 2 boundary and
acceptance gates. The inactive source has been removed; a future perceptive
planner needs a separate ROS 2 design and acceptance effort.
