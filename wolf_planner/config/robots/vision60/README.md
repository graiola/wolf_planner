# Vision60 MPC tuning

This directory owns Vision60's simulation MPC task, reference and gait settings.
The model, semantic description, controller/Nav2 parameters and sensor mounts
belong to `vision60_description` in `wolf_descriptions`. The shared description
launch exports the actual physical model and supplies its path as `urdf_file`;
there is deliberately no generated URDF copy here.

The paired launch uses the existing package-relative configuration convention:

```text
planner_config_package:=wolf_planner
planner_config_directory:=config/robots/vision60
```

The leg/contact order is LF, LH, RF, RH. Nominal joint positions match the
description's SRDF stand-up state. The 0.49296885 m reference is the average
vertical distance from the base to the foot frames at that posture, without
adding the foot collision radius. Initialization and rearm use stance; managed
velocity commands select trot through the existing guarded controller contract.

The description's `sensors` option must match the controller and planner. The
sensor-equipped model is 49.91 kg; the sensorless model is 48.8 kg. These are
simulation dynamics, not identified hardware parameters. Arms and additional
actuated payloads require a reviewed model and control contract.

The settings were moved from `vision60_description/config/planner` without
changing numerical values or gait schedules. See
[the consolidation record](../../../../docs/VISION60_CONSOLIDATION.md) for
model provenance, verification and qualification limits.
