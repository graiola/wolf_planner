# Vision60 configuration consolidation — 2026-12-02

Vision60 now uses the same package and launch structure as Spot and Go1.
`vision60_description` lives in `wolf_descriptions` and reuses the common
description and sensor helpers. This repository owns its MPC tuning. The
controller remains a ros2_control plugin and the planner remains a separate
ROS 2 node, started together by the robot launch.

This change moves configuration and removes duplicate description adapters.
It does not change the MPC algorithms, controller behavior, numerical tuning,
joint limits or robot inertias.

## Ownership and normal entry points

| Data or behavior | Owner |
| --- | --- |
| Vision60 geometry, SRDF, sensor mounts, controller/Nav2 parameters | `wolf_descriptions/vision60_description` |
| Model export, parameter preparation and common launch support | `wolf_description_utils` |
| Reusable sensor implementations and shared LiDAR mesh/texture | `sensors_description` |
| Vision60 `task.info`, `reference.info`, `gait.info` | `wolf_planner/config/robots/vision60` |
| Workspace installation and selected WoLF revisions | `wolf-setup`, or Tactix C2's managed source graph |

After the normal coordinated `wolf-setup` installation:

```sh
source "$HOME/wolf_ws/install/setup.bash"
ros2 launch vision60_description controller.launch.xml robot_name:=vision60
```

The robot launch supplies its selected physical model through the existing
`wolf_description_utils/planner.launch.py` exporter. MPC configuration resolves
from `planner_config_package:=wolf_planner` and
`planner_config_directory:=config/robots/vision60`; the empty directory default
also resolves to `config/robots/<robot_model>`. The planner's existing resolver
requires all four files and rejects a missing generated URDF. No Vision60 URDF
is duplicated in the planner repository.

The `sensors` option must match the controller and planner. Vision60 defaults to
its sensor-equipped model and a 0.004 s controller period. Namespace, simulation
clock and `world` planning frame retain their existing contract. The planner
consumes only the controller-selected velocity stream in managed use.
`launch_planner:=false` and `planner_autostart:=false` remain explicit opt-outs.
Launching never requests stand-up or motion.

For inspection against an already running controller, the shared adapter can
export the matching model and start only the planner:

```sh
ros2 launch wolf_description_utils planner.launch.py \
  robot_model:=vision60 robot_name:=vision60 sensors:=true period:=0.004 \
  autostart:=false
```

Tactix C2's `nav2:ugv_ros2` manifest selects a recursive WoLF checkout at
`source/nav2/wolf`. Controller, planner and descriptions come from that same
coordinated tree. C2 owns workspace staging and simulator/bridge composition;
there is no separate Vision60 or planner workspace to import.

## Configuration and model preservation

The three INFO files came from the previously tested
`vision60_description/config/planner`. `reference.info` and `gait.info` are
byte-identical. `task.info` changes only its ownership comment; every numerical
value, joint/contact name, initial posture and gait schedule is unchanged.
The nominal 0.49296885 m reference and twelve leg-joint positions retain the
original SRDF-based simulation tuning.

The original description was captured before migration, with both sensor
choices. The common-exporter models preserve every link and joint field,
including inertias, visuals, collision shapes, origins, axes and limits.
Comparison expands named material definitions and resolves mesh URIs to actual
geometry-file hashes, so moving an identical mesh to a common package does not
hide a geometry change. Equivalent numeric formatting and element order are
normalized. The controlled simulation model and the exported planner model
have the same physical elements.

| Physical model | Links / joints | Mass | Resolved mesh, material and texture files |
| --- | --- | --- | --- |
| Sensors disabled | 20 / 19 | 48.8 kg | 201 |
| Sensors enabled | 24 / 23 | 49.91 kg | 203 |

Sensor names, types, topic names, frames and update rates are preserved. The
comparison normalizes only the leading absolute topic slash already used by
C2's IMU bridge. No extra contact-sensor streams are introduced for Vision60.

The resource audit found an existing problem in the old sensor model:
`meshes/accessories/lidar.dae` referenced a missing `spot_mat.png`. The shared
sensor package now supplies the original, byte-identical LiDAR geometry with
its matching existing Spot texture. This repairs visual-resource closure
without changing dynamics. The failed original inspection is retained as
evidence. The first consolidation comparison also caught unintended contact
sensors from a shared helper; the description owner made their inclusion
optional and kept Vision60's original sensor set.

## Verification scope

The planner configuration resolver suite passes all seven cases, including
Vision60's required generated model and the existing explicit external-package
configuration path. Native ROS 2 Jazzy launch/xacro evaluation exercises the
actual shared exporter and resolves the moved configuration from this package.
Both sensor choices pass physical-model, frame/topic and resource-closure
comparisons against the original description.

Both generated models also pass the existing native
[`wolf_planner_model_test`](../tests/model.cpp):

| Generated model | Result | Elapsed time, including cold derivative generation |
| --- | --- | --- |
| Sensors disabled, 48.8 kg | PASS | 54.832 s |
| Sensors enabled, 49.91 kg | PASS | 54.515 s |

Each run builds the actual default, adaptive and hard-adaptive optimal-control
problems, checks collision geometry and finite dynamics, compares state/input
Jacobians with central differences, solves a real SQP horizon, and exercises
synchronized sloped-plane constraints. These times are test durations, not
control-loop deadline measurements.

The executable and all six numerical library fingerprints match the previously
tested paired-deployment installation. No numerical library or C++ test was
rebuilt. Execution uses the same coherent RoboStack Jazzy SDK, Pinocchio 2.7.0,
HPP-FCL 2.4.4 and pinned HPIPM/BLASFEO generation as that baseline. The generated
URDF inputs have SHA256:

```text
sensors=false  db497414cd4ffb2ce8b7d04eb64cfaa60a0ed2253681c597af9426735c9c3c74
sensors=true   9d35e61d5687c7cc6136d2b9293b5aba6dc87111f57917d80b2aac65309fe83d
```

To repeat the numerical gate, place the generated physical `vision60.urdf`
and the three INFO files in a temporary directory named `vision60`, then pass
that directory to the existing test executable:

```sh
build/model/wolf_planner_model_test /path/to/generated/vision60
```

The test uses a private temporary code-generation directory and removes it on
exit. Repeat with each sensor selection; do not substitute a different robot's
URDF or a controller model with a floating root.

The [modernization integration record](ROS2_ONLY_VALIDATION.md) and
[paired-deployment record](PAIRED_DEPLOYMENT_VALIDATION.md) retain their original
source identities and execution scope. Their controller/DDS results are not
relabeled as new executions by this configuration move.

The models remain simulation candidates with approximate, unidentified
dynamics. Native model checks do not qualify a complete Ubuntu Jazzy/Harmonic
image, physical walking, the installed Tactix command path, target timing or
hardware. Those acceptance gates remain separate. Moving arms or additional
actuated payloads still require a reviewed dynamics and command-authority
extension beyond the current twelve-leg-joint/four-contact contract.
