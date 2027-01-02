# WoLF planner

ROS 2 model predictive planning for Wolf quadrupeds. This repository contains the
numerical MPC backend, the default and adaptive planners, and the ROS 2 runtime.
It builds alongside `wolf_controller` and `wolf_wbid` using its embedded
numerical backend.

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

The managed distribution supplies Spot, Go1 and Vision60 descriptions. The
planner also contains reduced-model configuration examples for A1 and Aliengo;
these are model examples. The legacy transport uses four point contacts and
twelve actuated leg joints. The adaptive plugin uses a plane
estimate and contact/odometry data; it does not consume an elevation-map
perception pipeline.

## Install and launch the paired stack

Use [wolf-setup](https://github.com/graiola/wolf-setup) to build the compiled
`wolf-app:jazzy` Docker image from the coordinated public source repositories.
It contains the controller, planner, numerical dependencies and robot
descriptions for Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic. Docker images are
the deployment artifact; WoLF does not distribute Debian packages or install a
ROS workspace on the host.

```sh
git clone https://github.com/graiola/wolf-setup.git
cd wolf-setup
./install.sh
./run_docker.sh --gui -- ros2 launch vision60_description controller.launch.xml
```

`install.sh` delegates to the Docker image builder. Controller, MPC and numerical
libraries compile during the image build. The runtime entrypoint loads
`/opt/wolf_ws/install/setup.bash`, whose environment hook also selects the
numerical prefix at `/opt/wolf_ws/numerical`; container startup does not build a
source workspace. The planner still needs its native compiler to generate
model-specific derivative libraries on first use and a writable cache.
`wolf-setup` documents the image stages, prepared offline inputs and the
`--controller-only` image-build option. `--gui` requires the documented Linux
X11 setup; use the runner without it for non-graphical commands.

The robot's existing launch starts its simulator/controller and planner together.
Use `spot_description controller.launch.xml robot_name:=spot` for Spot or
`go1_description controller.launch.xml robot_name:=go1` for Go1 after the runner's
`-- ros2 launch` arguments.
All three paired launches default
to `launch_planner:=true` and `planner_autostart:=true`; the same defaults apply to
`wolf_controller wolf_controller_bringup.launch.xml`. The description adapter
generates the planner model from the selected robot xacro, including its sensor
payload, and shares the robot namespace and simulation clock with the controller.
Use `planner_type:=adaptive` to select the adaptive plugin.

**Launching does not stand up or move the robot.** The operator must request the
normal stand-up action, for example from another terminal in `wolf-setup` while
the Vision60 container is running:

```sh
./run_docker.sh -- ros2 service call /vision60/wolf_controller/stand_up \
  std_srvs/srv/Trigger '{}'
```

After the controller reaches ACTIVE, the planner validates the named joint and
contact contract, computes a policy, and waits for the complete fresh reference
stream. Only then does autostart request guarded MPC mode. The controller's
telemetry reports this mode as `EXT`. Commands still pass through the controller's
priority arbitration; an idle command keeps the planner in stance.

For controller development, use `launch_planner:=false`. To start both nodes but
select MPC manually, use `planner_autostart:=false`, then request the guarded
action after readiness:

```sh
./run_docker.sh -- ros2 service call /vision60/wolf_controller/set_control_mode \
  wolf_msgs/srv/String '{data: MPC}'
```

Planner file overrides use the `planner_` prefix in the controller entry point,
for example `planner_task_file` and `planner_params_file`.

## Spot + Kinova review profile

The paired simulation launcher exposes the coupled candidate with
`arm_name:=kinova mpc_contract_profile:=spot_kinova_v1`. Select either
`planner_type:=default` or `planner_type:=adaptive`. The usual stand-up
action is required before the controller accepts the `LOCO_MANIPULATION`
mode request and reports `EXT`. This profile is undergoing simulation
qualification.

The version 3 observation and policy topics are under
`wolf_controller/loco_manipulation/`. The solver state contains six
mass-normalized momentum coordinates, the floating-base pose and
16 actuator positions. The solver input contains four three-axis foot
forces and 16 actuator velocities. The contract lists the four Kinova
joints first, followed by leg joints in LF, LH, RF, RH order.
The controller consumes the complete versioned reference for the current
epoch in one update.

Publish a stamped `geometry_msgs/msg/PointStamped` to
`wolf_planner/tool_target` while coupled control is active. The target uses
either `base_link` or the configured planning frame and must lie within
100 mm of the measured tool. A base-relative target leaves the base pose
free to follow its locomotion reference. Call
`wolf_planner/cancel_tool_target` to hold the tool at its measured
base-relative position. A later target needs a new timestamp.

The centroidal model changes with arm configuration and includes arm
momentum. The MPC uses conservative collision envelopes and verifies
the sampled policy against the physical arm bounds and inverse-dynamics
effort. A rejected horizon can only reuse the previous validated policy,
within both its usable horizon and a 100 ms age bound. WBID evaluates
collision safety with the physical meshes.
`WOLF_MPC_PROFILE_TIMING=1` reports the wall time of MPC worker updates
against the configured period and the intervals between update starts.
Set `WOLF_MPC_TIMING_TRACE` to an output CSV path to retain each measured
update's Linux monotonic start, finish and deadline in nanoseconds.
The planner writes the trace on stop and keeps at most 8,192 samples per
session. The log reports both the total and measured counts. A test that
deliberately suspends the planner can correlate the exported timestamps
with the outage while retaining every measured overrun.

## Vision60 and Tactix

Vision60 follows the same ownership and launch conventions as Spot and Go1.
`vision60_description`, inside `wolf_descriptions`, owns the model, semantic
description and controller/Nav2 parameters. It reuses `wolf_description_utils`
and `sensors_description`. The MPC tuning lives here in
[`wolf_planner/config/robots/vision60`](wolf_planner/config/robots/vision60).

Use the normal paired `vision60_description controller.launch.xml` entry point.
Tactix supplies its namespace, simulator and description arguments through the
managed composition; no separate planner process command or Vision60 repository
is needed. Controller and planner retain their own implementation and lifecycle.

The description adapter supplies a generated URDF with no simulator/control
plugins, and selects the shared planner launch with:

```text
robot_model:=vision60 config_package:=wolf_planner
config_directory:=config/robots/vision60 planning_frame:=world
allow_goal_commands:=false velocity_gait:=trot idle_gait:=stance autostart:=true
```

The paired controller entry point exposes these configuration selections as
`planner_config_package` and `planner_config_directory`. The common description
exporter supplies `urdf_file`; there is no generated Vision60 URDF in the planner
configuration directory. This keeps robot assets and simulation parameters with
their owner while giving all robot MPC tuning the same package layout.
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
is outside the twelve-leg-joint transport.

Tactix C2 owns its managed workspace through the `nav2:ugv_ros2` provider
manifest. Its recursive WoLF checkout lives at `source/nav2/wolf` and contains
the controller, planner and descriptions selected by the same meta revision.
C2 stages those packages into its one provider workspace during its image
build and deploys the compiled provider image. Continue using that managed
workflow; separately importing a planner or Vision60 checkout would duplicate
package ownership.

Vision60 uses approximate simulation dynamics, not identified hardware
parameters. Numerical and measured-state fixtures verify model and transport
contracts; they do not prove upright walking, whole-system command acceptance
or deadline compliance. The supported simulation and image acceptance must be
evaluated for the selected source/configuration tuple.

## Developer builds and standalone planner debugging

The source-build commands in this section are for maintainers working inside a
prepared builder/development container or constructing an application image.
Normal deployment uses the compiled image above. Rebuild that image to deliver
source changes; its runtime contains installed packages rather than a source
workspace and build tree.

Use the single coordinated [WoLF source repository](https://github.com/graiola/wolf)
and its exact recursive gitlinks. In a clean builder workspace:

```sh
mkdir -p ~/wolf_ros2_ws/src
cd ~/wolf_ros2_ws
git clone --recurse-submodules https://github.com/graiola/wolf.git src/wolf
```

For reproducible work, check out the intended immutable WoLF commit and
initialize its recursive submodules before building. Colcon selects the
controller/planner dependency closure with `--packages-up-to`; there is no
need for a second planner-only source manifest or duplicate checkout.

Reuse existing checkouts when working in an established workspace. Install the
normal controller dependencies in the builder image and the coherent numerical
pair documented in [wolf_planner_mpc/README.md](wolf_planner_mpc/README.md), then
build both targets:

```sh
source /opt/ros/jazzy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build \
  --packages-up-to wolf_controller wolf_planner --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DWOLF_PLANNER_MPC_NUMERICAL_PREFIX="$HOME/wolf_ros2_ws/numerical" \
  -DWOLF_PLANNER_MPC_FETCH_QP_DEPS=ON
source install/setup.bash
```

The numerical-prefix option selects the already provisioned Pinocchio/HPP-FCL
installation and records its paths in the package's ament environment hook.
The imported packages and libraries must belong to that same prefix. Keep the
prefix at its configured location, including when copying an image's builder
artifacts into its runtime layer. Moving the prefix requires rebuilding the
dependent installation. The setup helper passes this option automatically.

The raw CMake fetch option permits downloading the pinned HPIPM/BLASFEO pair;
omit it when those libraries are already installed. CMake 4 also needs
`-DCMAKE_POLICY_VERSION_MINIMUM=3.5` for those older pinned dependencies. Newer
Pinocchio/Coal combinations require their own compatibility check.

Run the following ROS commands inside the compiled application container
(`./run_docker.sh` opens a shell) or the prepared development container. Model
and override paths must be available inside that container.
To debug a planner against an already running controller, first start that
robot's launch with `launch_planner:=false`, then use the standalone planner
launch in the same namespace with the exact matching generated model:

```sh
ros2 launch wolf_planner launch_planner.launch.py \
  robot_model:=spot robot_name:=spot urdf_file:=/absolute/path/to/spot.urdf \
  planner_type:=default use_sim_time:=true autostart:=false
```

Standalone launch defaults remain conservative: `autostart:=false` and the
explicit developer goal/gait interfaces are available. To export the matching
Vision60 model for an already running controller, use the common description
adapter with the same sensor selection and namespace:

```sh
ros2 launch wolf_description_utils planner.launch.py \
  robot_model:=vision60 robot_name:=vision60 sensors:=true period:=0.004 \
  autostart:=false
```

This advanced launch creates only the planner and defaults to no automatic MPC
admission. File arguments
can override `task.info`, `reference.info`, gait definitions and additional ROS
parameters. Direct goal/gait commands use `wolf_planner/goal`
(`geometry_msgs/msg/PoseStamped`) and `wolf_planner/gait` (`std_msgs/msg/String`);
read `wolf_planner/available_gaits` for accepted names. Managed paired launches
disable those subscriptions and consume only the controller-selected
`wolf_planner/twist` (`geometry_msgs/msg/Twist`, metres/second and radians/second).

## Reference and testing

- [Runtime configuration and ROS 2 interface](docs/runtime.md)
- [Native test procedures and qualification boundaries](docs/testing.md)
- [Numerical backend, dependency versions and source provenance](wolf_planner_mpc/README.md)
- [Vision60 configuration](wolf_planner/config/robots/vision60/README.md)

Successful numerical and native-package tests do not establish a robot's
stability or its real-time deadline margin. Complete the documented simulation
and target-machine checks before deployment.

The original implementation builds on
[OCS2](https://github.com/leggedrobotics/ocs2) and
[legged_control](https://github.com/qiayuanl/legged_control).
Original source notices and the embedded dependencies' license terms are
preserved in `wolf_planner_mpc/licenses/` and the source snapshot.
