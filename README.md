# Wolf planner

ROS 2 model predictive planning for Wolf quadrupeds. This repository contains the
numerical MPC backend, the default and adaptive planners, and the ROS 2 runtime.
It builds alongside `wolf_controller` and `wolf_wbid`; a separate OCS2 checkout
and the OCS2 ROS 1 packages are no longer required.

The backend preserves the Wolf fork's multiple-shooting SQP algorithm. HPIPM
solves its quadratic subproblems, BLASFEO supplies the dense kernels, and
CppAD/CppADCodeGen and Pinocchio provide derivatives and robot dynamics.
`wolf_wbid` remains responsible for whole-body inverse dynamics and torque
generation.

## Packages

| Package | Responsibility |
| --- | --- |
| `wolf_planner_mpc` | Embedded, ROS-independent SQP/MPC and robotics libraries; also supports standalone CMake |
| `wolf_planner_interface` | Quadruped optimal-control problem, policy evaluation, ROS 2 commands and visualization |
| `wolf_planner_default` | Default quadruped planner plugin |
| `wolf_planner_adaptive` | Plane alignment, terrain-oriented friction and force-based swing reflexes |
| `wolf_planner` | ROS 2 node, controller contract, reference publication, launch and robot configurations |

The inactive ROS 1 perceptive experiment has been removed.
[Its historical audit](docs/PERCEPTIVE_MIGRATION.md) records the requirements for
a future ROS 2 terrain adapter; no terrain package is part of the supported
dependency graph.
The active transport is deliberately restricted to four point contacts and
twelve actuated leg joints. A1, Aliengo, Go1 and Spot configuration assets are
retained; model and simulation validation is specific to the tested robots.

## Workspace and build

Use [manifests/planner.repos](manifests/planner.repos) to put the coordinated
repositories under `src/planner/` in a clean workspace:

```sh
mkdir -p ~/wolf_ros2_ws/src
cd ~/wolf_ros2_ws
vcs import src < /path/to/wolf_planner/manifests/planner.repos
```

This standalone manifest pins the coordinated controller integration revisions.
Tactix C2 owns its managed workspace through the `nav2:ugv_ros2` provider
manifest: WoLF repositories live below `source/planner/`, while robot descriptions
remain below `source/nav2/`. Its source sync assembles both roots into one
workspace. Use that managed manifest for C2, and reuse or move existing Wolf
checkouts so an import cannot create duplicate packages.

Install the normal Wolf controller dependencies and the numerical dependencies
listed in [wolf_planner_mpc/README.md](wolf_planner_mpc/README.md). Pinocchio and
HPP-FCL must be a compatible pair; the recorded numerical validation uses
Pinocchio 2.7.0 and HPP-FCL 2.4.4. Newer Pinocchio/Coal combinations need their
own compatibility check.

```sh
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build \
  --packages-up-to wolf_planner wolf_controller --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DWOLF_PLANNER_MPC_FETCH_QP_DEPS=ON
source install/setup.bash
```

The fetch option explicitly permits downloading the pinned HPIPM/BLASFEO pair.
Omit it when those libraries are already installed. CMake 4 builds of the older
pinned QP dependencies also need `-DCMAKE_POLICY_VERSION_MINIMUM=3.5`.
The `wolf-setup/support/build_workspace.sh --with-planner` helper builds this
coordinated ROS 2 package set (`build_planner_ros2.sh` is a compatibility wrapper).
The supported deployment target is ROS 2 Jazzy; the earlier
Humble native test receipt remains historical evidence and does not qualify
a Jazzy image.

## Run

Start the robot's usual ROS 2 controller and simulator separately, then launch
the planner in the same namespace:

```sh
ros2 launch wolf_planner launch_planner.launch.py \
  robot_model:=spot planner_type:=default robot_name:=spot use_sim_time:=true
```

Use `planner_type:=adaptive` for the adaptive plugin. File arguments can override
the bundled URDF, `task.info`, `reference.info` and gait definitions.

The coordinated controller branch also supports combined bringup through its
existing ROS 2 entry point:

```sh
ros2 launch wolf_controller wolf_controller_bringup.launch.xml \
  robot_model:=spot robot_name:=spot launch_planner:=true \
  planner_type:=default planner_autostart:=false use_sim_time:=true
```

The normal robot descriptions and simulator dependencies must be installed for
that controller entry point. Planner file overrides use the `planner_` prefix
there, for example `planner_task_file` and `planner_params_file`. Both nodes use
the same robot namespace. The default controller-only launch remains available
with `launch_planner:=false`.

The planner waits for an ACTIVE controller, validates its named joint/contact
contract, computes a policy, and checks the reference subscribers before
publishing. Automatic mode selection is disabled by default. With a complete
fresh stream, request the guarded MPC action:

```sh
ros2 service call /spot/wolf_controller/set_control_mode \
  wolf_msgs/srv/String '{data: MPC}'
```

This selects the existing `EXT` controller mode through its MPC guard. The
telemetry still reports `EXT`. `autostart:=true` requests this action after
readiness; it does not stand up or activate the robot.

Commands are relative to the robot namespace: `wolf_planner/twist`
(`geometry_msgs/msg/Twist`, metres/second and radians/second),
`wolf_planner/goal` (`geometry_msgs/msg/PoseStamped`), and `wolf_planner/gait`
(`std_msgs/msg/String`). Read `wolf_planner/available_gaits` for accepted names.

## Vision60 and Tactix

The Vision60 description package owns its actual model and planner tuning.
Launch `vision60_description/planner.launch.py` after its usual controller
bringup, or include it with `launch_planner:=true` in the description-owned
control launch. The adapter supplies a generated URDF with no simulator/control
plugins, and selects the shared launch with:

```text
robot_model:=vision60 config_package:=vision60_description
config_directory:=config/planner planning_frame:=world
allow_goal_commands:=false velocity_gait:=trot idle_gait:=stance autostart:=false
```

This separation keeps robot assets and simulation parameters with their owner;
`wolf_planner` does not duplicate or relabel another robot's dynamics.
The managed export retains the physical sensor payload and its inertias, so
the planner and controlled plant use the same 49.91 kg model. The explicit
sensorless export is a separate standalone configuration.

Tactix continues to use its Nav2 provider. Nav2 and direct teleoperation enter
`wolf_controller/twist` and `wolf_controller/priority_twist`; the controller
publishes its selected, bounded command to `wolf_planner/twist`. The planner
consumes that single command stream. Managed mode disables standalone pose-goal
and manual-gait subscriptions. The configured motion gait starts above explicit
linear/yaw thresholds and uses lower stop thresholds to avoid chatter. Zero and
expired commands select a zero-velocity target and schedule stance at the next
solver horizon boundary; activation/rearm starts from stance. Silence expires
under `command_timeout`, and controller deactivation stops the planner.
MPC activation still requires the complete named reference contract. Arm control
is outside the current twelve-leg-joint transport and remains future work.

Vision60 tuning is a simulation candidate based on its description/SRDF. Both
planners pass the native Jazzy integration gates with the managed 49.91 kg model,
actual controller/WBID and selected-command gait transitions. The eleven-stream
receiver matrix also passes with immediate rearm and fresh-reference adoption.
See the [current validation record](docs/ROS2_ONLY_VALIDATION.md) for exact scope
and model identity. Whole-system Tactix/Harmonic plant behavior and target timing
remain separate acceptance gates; deterministic measured-state fixtures do not
establish physical walking stability or hardware readiness.

## Design, verification and remaining integration work

- [MPC audit and extraction decisions](docs/MPC_AUDIT.md)
- [ROS 2 migration, interfaces and simulation checks](docs/ROS2_MPC_MIGRATION.md)
- [Current ROS 2-only validation and qualification boundary](docs/ROS2_ONLY_VALIDATION.md)
- [Historical embedded SQP validation](docs/VALIDATION.md)
- [Perceptive dependency migration and remaining algorithm fixes](docs/PERCEPTIVE_MIGRATION.md)
- [Numerical backend, dependency versions and source provenance](wolf_planner_mpc/README.md)

Successful numerical and native-package tests do not establish a robot's
stability or its real-time deadline margin. Complete the documented simulation
and target-machine checks before deployment.

The original implementation builds on
[OCS2](https://github.com/leggedrobotics/ocs2) and
[legged_control](https://github.com/qiayuanl/legged_control).
Original source notices and the embedded dependencies' license terms are
preserved in `wolf_planner_mpc/licenses/` and the source snapshot.
