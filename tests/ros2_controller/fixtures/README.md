# Spot controller fixture provenance

`spot.srdf` is an unmodified copy (renamed only) of
`spot_description/robots/spot.srdf.xacro` from
<https://github.com/graiola/wolf_descriptions/tree/a83f413f959f48c3e9dea913b0d251c56bc91de3>.
The source blob is `c939cffa5835d816fc477af215ab93d15a362c7a`.
Despite its original extension, this file contains plain SRDF XML and requires
no xacro processing.

`upstream-package.xml` preserves that commit's `spot_description/package.xml`,
including its maintainer attribution and exact `BSD` license declaration.
The upstream Spot package does not supply a separate license file or specify a
BSD variant; this fixture preserves its declaration without assigning a different
license. The GPL license in the separate `wolf_description_utils` package does
not describe this fixture and is not copied here.

The numerical gains in `controllerOptions()` come from
`spot_description/params/spot_params.ros2.yaml` at the same commit (blob
`be6a00548f4f42d29ac33e9418670a50536eb244`). They are explicit ROS 2 parameters,
so running this test requires neither the descriptions package nor placeholder
substitution. Fixture-specific changes select ground-truth pose input, disable
step/push reflexes, set zero velocity commands, use 30 Hz sensor filters at a
200 Hz controller sampling period, and give reference freshness a 0.5-second
deadline. These settings are for deterministic integration testing and are not
robot deployment parameters.

The URDF is the existing bundled `wolf_planner/config/robots/spot/spot.urdf`.
No meshes, simulator plugins, or descriptions utilities are vendored.
