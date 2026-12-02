# Paired deployment refinement — 2026-12-02

The normal setup now installs the controller and planner together. Existing
robot entry points start both components, with guarded planner autostart after
the operator's stand-up action. Direct planner launches remain available for
development. This follow-up changes deployment packaging and guidance; the
licensed numerical solver and previously qualified controller behavior are
unchanged.

This record retains the paired-deployment inputs and results. The subsequent
[Vision60 consolidation](VISION60_CONSOLIDATION.md) moves its tuning into this
repository and uses the common description exporter; its checks are recorded
separately rather than changing the scope of the results below.

## Numerical environment hook

`WOLF_PLANNER_MPC_NUMERICAL_PREFIX` names the coherent numerical installation.
The package checks actual package-configuration and imported-library locations,
then registers standard ament shell/DSV hooks. The workspace's normal
`install/setup.bash` supplies the numerical CMake, loader and pkg-config paths.
This works with an external prefix as well as `<workspace>/numerical`; the
configured location must remain stable.

The focused [native packaging test](../tests/runtime_environment/README.md)
passed with the same coherent RoboStack Jazzy SDK and source-built numerical
pair recorded in [the modernization baseline](ROS2_ONLY_VALIDATION.md):

| Check | Result |
| --- | --- |
| Isolated colcon install, fresh workspace source | PASS |
| Merged colcon install, fresh workspace source | PASS |
| Direct package-level shell hook in both layouts | PASS |
| Repeated sourcing, preserved existing environment, no duplicate paths | PASS |
| Real Pinocchio/HPP-FCL loading by SONAME, exact configured file identity | PASS |
| Unsourced runtime probe | Expected library-not-found failure |
| Cached dependency configuration from another prefix | Expected configure rejection |
| Copied dependency configuration retaining an external imported library | Expected configure rejection |
| Actual `wolf_planner_mpc` ament configuration with the new option | PASS |
| Standalone numerical-only CMake configuration without the hook | PASS |
| Deployed ROS package graph | PASS: five maintained packages; native fixture excluded |

The runtime probe does not link numerical targets or embed their directories
in its RPATH. Its clean child shells inherit no numerical/ROS/library/Python
paths. It verifies both the colcon DSV path and the ament shell path. The probe
uses the real installed libraries and loads their transitive closure; it does
not replace numerical behavior with test stubs. The supported native SDK's
existing system-library RPATHs remain part of that recorded environment.

## Generated public robot models

The companion description launch now supplies a planner model generated from
the same robot xacro and sensor selection as the controller. These model inputs
were exercised through the existing native model test, with unchanged task,
reference and gait configuration. Each run checks default, adaptive and hard
adaptive models, self-collision geometry, dynamics Jacobians, a real SQP horizon
and synchronized sloped-plane constraints.

| Generated model | Mass | Result | Elapsed |
| --- | --- | --- | --- |
| Spot, sensors off | 22.637 kg | PASS | 57.722 s |
| Spot, sensors on | 22.638 kg | PASS | 58.465 s |
| Go1, sensors off | 12.012 kg | PASS | 57.052 s |
| Go1, sensors on | 12.709 kg | PASS | 54.305 s |

| Generated URDF | SHA256 |
| --- | --- |
| Spot, sensors off | `5adf3bb59aa92f7491268e5a85c346a01db9dc71e08ee46a82b962af53f7df4f` |
| Spot, sensors on | `39f3b690848f3797dca12fb49bc88d0fc182ebf6436fbcb5041dc9c1b33f3b43` |
| Go1, sensors off | `62a20848560d93790c19d8493dfec8874b5ede1b8cd561c5230b9c70be15425a` |
| Go1, sensors on | `34edd9d6d548108fdfd4e18dd162181b9fffd1ec45037fb338ec986a32203d57` |

The exact model-test executable and shared numerical libraries are reused from
the native baseline because their sources are unchanged. Each run cold-generates
model derivatives for its new input. The test only changes the generated-code
cache directory and code-generation verbosity in its temporary task copy.
Elapsed times include that generation and are not control-loop timing claims.

Vision60's managed export/model configuration did not change in this refinement;
its existing 49.91 kg numerical and controller transport results remain scoped
to the input hashes in the baseline record. The description/controller owners
separately exercise the changed paired launch defaults, namespace/clock/model
forwarding, explicit opt-outs and model lifetime/error paths.

## Evidence and limits

The supplemental receipt records the exact source commit, generated hooks, probe
executables, reused model-test binary/libraries, public model/config hashes and
the allowlisted logs. Existing modernization receipts are preserved separately.

These gates establish environment installation and numerical compatibility of
the exported public models. They do not add physical walking, Gazebo transport,
installed Tactix image or hardware qualification. No physical-plant check or
unchanged full numerical/controller suite is claimed as rerun here.
