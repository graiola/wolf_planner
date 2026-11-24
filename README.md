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

`wolf_planner_perceptive` remains an excluded experiment (`COLCON_IGNORE`). Its
terrain-perception dependencies and ROS integration require the port described
in [the perceptive migration audit](docs/PERCEPTIVE_MIGRATION.md).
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

The manifest pins the controller integration revisions. Reuse or move existing
Wolf checkouts instead of creating duplicate packages in an existing Tactix
workspace. The migration does not rewrite its managed Nav2 directory layout.

Install the normal Wolf controller dependencies and the numerical dependencies
listed in [wolf_planner_mpc/README.md](wolf_planner_mpc/README.md). Pinocchio and
HPP-FCL must be a compatible pair; the recorded numerical validation uses
Pinocchio 2.7.0 and HPP-FCL 2.4.4. Newer Pinocchio/Coal combinations need their
own compatibility check.

```sh
source /opt/ros/humble/setup.bash
colcon build --packages-up-to wolf_planner wolf_controller \
  --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DWOLF_PLANNER_MPC_FETCH_QP_DEPS=ON
source install/setup.bash
```

The fetch option explicitly permits downloading the pinned HPIPM/BLASFEO pair.
Omit it when those libraries are already installed. CMake 4 builds of the older
pinned QP dependencies also need `-DCMAKE_POLICY_VERSION_MINIMUM=3.5`.
The optional `wolf-setup/support/build_planner_ros2.sh` helper uses installed QP
dependencies and leaves the normal Wolf build lists unchanged.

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

## Design, verification and remaining integration work

- [MPC audit and extraction decisions](docs/MPC_AUDIT.md)
- [ROS 2 migration, interfaces and simulation checks](docs/ROS2_MPC_MIGRATION.md)
- [Reproducible validation and recorded results](docs/VALIDATION.md)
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
