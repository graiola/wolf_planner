# Historical perceptive planner audit and future requirements

## Status and scope

The ROS 1 `wolf_planner_perceptive` experiment was removed from the supported
source tree on 2026-12-02. It was never part of the native ROS 2 build. The
remaining five planner packages have no external OCS2, ANYbotics, grid-map,
elevation-mapping or convex-plane dependency. This removal does not change the
default or adaptive planner algorithms.

This document preserves the 2026-11-24 audit as design input for a future
perception implementation. Historical source links point to the exact archived
revision `fb9ab75922720641e4b5c011dd65a82aa8e31a4a`; they are not current build
instructions. Any new perception support must consume a documented ROS 2
terrain contract through the shared planner interface, with independent model,
geometry and failure tests. Restoring the old dependency graph is not supported.

## Verified terrain sources

GitHub branch and source inspection found the following user forks. Each had
only the branch listed below. These exact revisions use catkin; none provides a
ready ROS 2 branch in the inspected fork.

| Fork and revision | Relevant source and declared dependencies |
| --- | --- |
| [graiola/grid_map, master, 8be23b79bf79b178f9e8b9564996817c8cdf4fb9](https://github.com/graiola/grid_map/tree/8be23b79bf79b178f9e8b9564996817c8cdf4fb9) | [grid_map_sdf/package.xml](https://github.com/graiola/grid_map/blob/8be23b79bf79b178f9e8b9564996817c8cdf4fb9/grid_map_sdf/package.xml): version 1.7.11, catkin, `grid_map_core`, gtest for tests. The repository also contains grid-map ROS conversion and message packages. |
| [graiola/elevation_mapping, master, f4b082c64a3e660980da53b33c7936a8f2a2ea22](https://github.com/graiola/elevation_mapping/tree/f4b082c64a3e660980da53b33c7936a8f2a2ea22) | [elevation_mapping/package.xml](https://github.com/graiola/elevation_mapping/blob/f4b082c64a3e660980da53b33c7936a8f2a2ea22/elevation_mapping/package.xml): catkin; Boost/Eigen; `eigen_conversions`; `grid_map_core`, `grid_map_filters`, `grid_map_msgs`, `grid_map_ros`; `kindr`, `kindr_ros`; `message_filters`, `message_logger`; `pcl_ros`, `roscpp`, `sensor_msgs`, `std_msgs`, `tf`, `tf_conversions`. |
| [graiola/elevation_mapping_cupy, main, 8093dfb6090f449bafc878198fafb025870532b6](https://github.com/graiola/elevation_mapping_cupy/tree/8093dfb6090f449bafc878198fafb025870532b6) | Contains the required convex-decomposition packages under `plane_segmentation/`; a separate convex-decomposition repository is not required. Their dependency closure is detailed below. |

Within that pinned CuPy repository:

- [convex_plane_decomposition](https://github.com/graiola/elevation_mapping_cupy/blob/8093dfb6090f449bafc878198fafb025870532b6/plane_segmentation/convex_plane_decomposition/CMakeLists.txt)
  requires catkin, `cgal5_catkin`, `grid_map_core`, `grid_map_cv`, and
  `grid_map_filters_rsl`. Its build also finds OpenCV, Eigen, GMP, MPFR, and
  Boost, and links GMP/MPFR.
- [convex_plane_decomposition_msgs](https://github.com/graiola/elevation_mapping_cupy/blob/8093dfb6090f449bafc878198fafb025870532b6/plane_segmentation/convex_plane_decomposition_msgs/package.xml)
  uses catkin, `message_generation`, `message_runtime`, `std_msgs`,
  `geometry_msgs`, and `grid_map_msgs`.
- [convex_plane_decomposition_ros](https://github.com/graiola/elevation_mapping_cupy/blob/8093dfb6090f449bafc878198fafb025870532b6/plane_segmentation/convex_plane_decomposition_ros/package.xml)
  uses catkin, `roscpp`, `grid_map_core`, `grid_map_ros`, `grid_map_cv`,
  `grid_map_msgs`, `geometry_msgs`, both convex-decomposition packages,
  `tf2_ros`, and `visualization_msgs`; it also declares `grid_map_demos` at
  runtime.

The local planner and controller ROS 2 validation environments had no grid-map,
convex-decomposition, or elevation-mapping packages in their ament indexes.
This audit did not install dependencies or run a perceptive build.

## Minimum ROS 2 graph

The following is a proposed dependency boundary, not an implemented package
graph. Select and pin compatible ROS 2 terrain sources before enabling it.

| Component | Minimum role and dependency boundary |
| --- | --- |
| `wolf_planner_perceptive` | Ament/pluginlib plugin using `wolf_planner_interface` and the existing `wolf_planner_mpc` imported targets. Keep the existing numerical namespace and vendor provenance. |
| Terrain geometry and SDF | Grid-map core/SDF plus convex-region representation, projection, and growth. The current upstream convex library also includes segmentation, OpenCV, and filter dependencies; reducing that closure would require an explicit later split and validation. |
| ROS 2 terrain adapter | `rclcpp`, ROS 2 planar-terrain/grid-map messages, required geometry/std messages, and grid-map conversion. Port the needed conversion code or select a compatible ROS 2 `convex_plane_decomposition_ros`; do not retain its ROS1 package. |
| Diagnostics | ROS 2 visualization messages for foot regions and references, published from a coherent solver snapshot. Reuse the shared planner visualization for robot/policy output. |
| External terrain producer | A node publishing the validated planar-terrain contract. Deterministic fixtures can supply it during testing; a production mapper/segmenter must be selected separately. GPU elevation mapping is not a required planner dependency merely because the geometry sources share its repository. |

The existing [package manifest](https://github.com/graiola/wolf_planner/blob/fb9ab75922720641e4b5c011dd65a82aa8e31a4a/wolf_planner_perceptive/package.xml) and
[CMake build](https://github.com/graiola/wolf_planner/blob/fb9ab75922720641e4b5c011dd65a82aa8e31a4a/wolf_planner_perceptive/CMakeLists.txt) instead depend on catkin,
`roscpp`, separate OCS2 packages, and ROS1 terrain conversion. Replace those
wrappers with the boundaries above. Do not restore OCS2 ROS messages, gait
receivers, or ROS reference managers: the common planner already owns those
commands. Convert the old launch/YAML wiring only after a terrain producer is
available; the current ROS1 elevation-mapping configuration is not a ROS 2
launchable stack.

### Body sphere dependency can be omitted initially

[PerceptivePlannerRobotInterface.cpp](https://github.com/graiola/wolf_planner/blob/fb9ab75922720641e4b5c011dd65a82aa8e31a4a/wolf_planner_perceptive/src/PerceptivePlannerRobotInterface.cpp)
constructs lower-leg sphere kinematics and `SphereSdfConstraint`, but the call
adding that constraint to the optimal control problem is commented out. Its
visualizer is constructed separately. Omitting this inactive construction and
visualization path preserves the enabled optimization terms and avoids adding
`ocs2_sphere_approximation` to the embedded subset. It does not provide body
collision avoidance. Enabling that feature later requires explicit collision
geometry configuration and validation.

## Confirmed source defects and required corrections

| Finding | Evidence and required correction |
| --- | --- |
| Reference input overwritten with state | [PerceptivePlannerReferenceManager.cpp](https://github.com/graiola/wolf_planner/blob/fb9ab75922720641e4b5c011dd65a82aa8e31a4a/wolf_planner_perceptive/src/PerceptivePlannerReferenceManager.cpp) calls `getDesiredState(time)` for both `state` and `input`. Use `getDesiredInput(time)` and verify values, because equal state/input dimensions can hide the error. |
| Wrong map-position dimension | The same function takes a three-element base position, adds two-element `grid_map::Position` offsets, and supplies the result to XY map lookup. Extract XY explicitly and validate lookup coverage. No perceptive compilation was performed in this audit. |
| Inconsistent leg ordering | [ConvexRegionSelector.cpp](https://github.com/graiola/wolf_planner/blob/fb9ab75922720641e4b5c011dd65a82aa8e31a4a/wolf_planner_perceptive/src/ConvexRegionSelector.cpp) uses upstream `modeNumber2StanceLeg`. Use the shared [ContactMode.h](../wolf_planner_interface/include/wolf_planner_interface/ContactMode.h) mapping for Wolf's LF, LH, RF, RH vector order. |
| Missing event-boundary handling | The selector indexes `eventTimes` unconditionally for stance start/end. A valid constant-mode schedule with no events cannot satisfy these accesses. Represent initial/final interval boundaries explicitly. |
| Missing projection guards and ineffective reuse | The selector dereferences `projection.regionPtr` without a success check. `lastStandMiddleTime` is never updated, so its reuse branch is ineffective. Reject missing regions and retain one projection per stance interval. |
| Inset margin lost during region growth | The selector projects into an inset, then grows the feasible polygon inside `boundaryWithInset.boundary`. Preserve the configured inset/foot margin in the feasible region. |
| Swing initialization/boundary errors | The reference manager can use `lastLiftoffPos_` before a stance sample initializes it; a backward loop accesses `contactFlagStocks[i + 1]` without an upper-bound guard. Initial/final swing height propagation can retain zero defaults. Define these boundary cases explicitly. |
| Soft-constraint cache not updated for soft-only requests | [PerceptivePlannerPreComputation.cpp](https://github.com/graiola/wolf_planner/blob/fb9ab75922720641e4b5c011dd65a82aa8e31a4a/wolf_planner_perceptive/src/PerceptivePlannerPreComputation.cpp) updates placement parameters only for `Request::Constraint`, although placement is registered as `StateSoftConstraint`. Include the corresponding soft-constraint request and avoid stale parameters on failed projection. |
| Verbosity selects friction behavior | [PerceptivePlanner.cpp](https://github.com/graiola/wolf_planner/blob/fb9ab75922720641e4b5c011dd65a82aa8e31a4a/wolf_planner_perceptive/src/PerceptivePlanner.cpp) passes `verbose` into the robot-interface constructor's `useHardFrictionConeConstraint` argument. Use the explicit ROS 2 hard-friction parameter as the active plugins do. |
| Obsolete runtime integration | The plugin still installs ROS1 gait/reference adapters, uses old visualization overrides and private members removed from the common interface, and hardcodes an absolute terrain topic. Reuse current command/runtime ownership, configured topics, and the actual planning frame. |

### Apply terrain before reference generation

[SolverBase::preRun](../wolf_planner_mpc/third_party/ocs2/ocs2_oc/src/oc_solver/SolverBase.cpp)
calls the reference manager before ordinary synchronized modules. The old
[PlanarTerrainReceiver](https://github.com/graiola/wolf_planner/blob/fb9ab75922720641e4b5c011dd65a82aa8e31a4a/wolf_planner_perceptive/src/synchronized_module/PlanarTerrainReceiver.cpp)
is an ordinary module, so it can install new regions/SDF after references were
computed from the previous map. Adopt one complete snapshot before reference
generation, following the ordering already used by
[AdaptivePlannerReferenceManager](../wolf_planner_adaptive/src/AdaptivePlannerReferenceManager.cpp).
Retain snapshot ownership for projection pointers throughout a solve.

The callback currently marks an update pending before conversion/SDF creation
succeeds, and holds the adoption mutex throughout that expensive work. Build and
validate a complete candidate first, then publish it through a short synchronized
handoff. A failed candidate must not replace either half of the prior snapshot.

### Coverage and unknown terrain require explicit policy

The receiver does not validate frames, required layers, map age, region geometry,
or finite coverage. It replaces unknown elevations with the minimum finite
height and does not handle all-invalid maps. Reference generation assumes a
`smooth_planar` layer and samples an unchecked XY neighborhood.

The pinned SDF implementation
[clamps node indices](https://github.com/graiola/grid_map/blob/8be23b79bf79b178f9e8b9564996817c8cdf4fb9/grid_map_sdf/include/grid_map_sdf/Gridmap3dLookup.hpp)
and [extrapolates the value from the nearest node](https://github.com/graiola/grid_map/blob/8be23b79bf79b178f9e8b9564996817c8cdf4fb9/grid_map_sdf/src/SignedDistanceField.cpp).
A finite SDF result outside map coverage is therefore not evidence of measured
clearance. Check required map coverage independently and define unknown-cell
handling before enabling perceptive references.

The current robot interface supplies a synthetic flat 5 m map at startup. A
production plugin needs explicit valid-map readiness and expiry behavior;
synthetic terrain should be a deliberate test configuration. Terrain validity
and faults must feed the existing planner/controller startup and failure
contract.

## Validation concerns and corrected preliminary claims

- **No flag-read data race was established.** The receiver's `updated_` member
  is `std::atomic_bool`, as shown in its
  [header](https://github.com/graiola/wolf_planner/blob/fb9ab75922720641e4b5c011dd65a82aa8e31a4a/wolf_planner_perceptive/include/wolf_planner_perceptive/synchronized_module/PlanarTerrainReceiver.h).
  The confirmed problems concern update transactionality, lock duration, and
  application order.
- **Fixed constraint cardinality is consistent with the checked dependency.**
  The pinned
  [convex-growth implementation](https://github.com/graiola/elevation_mapping_cupy/blob/8093dfb6090f449bafc878198fafb025870532b6/plane_segmentation/convex_plane_decomposition/src/ConvexRegionGrowing.cpp)
  retains the requested vertex count. The fixed 16-row placement constraint is
  not an established cardinality bug. Finite/nondegenerate polygons, zero-radius
  growth, winding, holes, and inset behavior still need tests.
- **Terrain attitude and clearance behavior remain unvalidated.** Current
  reference generation adjusts pitch but not roll and uses hardcoded height,
  foot-radius, and clearance choices. Verify both slope axes, yaw, contact
  heights, and robot-specific dimensions before generalizing the adaptive
  terrain utilities.
- **Concurrent diagnostic access needs a design check.** The old visualizer
  reads selector state directly. The new integration should publish a copied or
  immutable diagnostic snapshot; this audit did not execute a race detector.

## Acceptance gates for a future ROS 2 perception implementation

1. **Dependency/build gate:** pin a compatible ROS 2 terrain graph; build the
   plugin using ament and existing embedded MPC targets, without separate OCS2
   packages or ROS1 transport. Preserve upstream licenses and provenance for any
   later extracted sources.
2. **Reference/geometry gate:** test desired-input preservation, all 16 contact
   modes, constant stance, initial/terminal swing, absent feasible regions,
   holes/insets, degenerate polygons, and soft-only precomputation. Check plane
   translation/rotation and collision derivatives against analytic/finite-
   difference results.
3. **Snapshot/coverage gate:** test missing layers, wrong frames, NaN-only maps,
   stale maps, out-of-coverage queries, failed conversion, and updates arriving
   during a solve. References and all collision terms must consume the same
   accepted terrain generation.
4. **Solver gate:** run the actual supported robot model on deterministic flat,
   slope, and step terrain; check finite outputs, stance/swing consistency,
   clearance, and recoverable rejection of unusable terrain.
5. **ROS/controller gate:** validate plugin discovery, namespaced launch,
   remapping, initial-map readiness, stream/fault behavior, and restart through
   the existing controller contract. Run native same-process tests first and
   cross-process/simulation tests on an environment supporting the required DDS
   networking and physics stack.

All perceptive gates remain open. Current default/adaptive validation results
do not establish perceptive correctness. Keep the historical plugin removed and its launch
selection unavailable until the relevant gates are met; the main
[migration plan](ROS2_MPC_MIGRATION.md) owns overall sequencing.
