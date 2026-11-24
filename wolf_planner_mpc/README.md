# Wolf MPC numerical backend

`wolf_planner_mpc` embeds the numerical closure used by Wolf's default and adaptive legged planners. It builds with ament for ROS 2 or as an ordinary CMake project. No external OCS2 package, catkin, ROS message, visualizer, simulator or robot-asset repository is needed to build this package.

## Architecture and dependency boundary

- `wolf_planner_mpc::solver`: OCS2 core, optimal-control transcription, SQP, MPC/MRT, the HPIPM adapter and coordinate utilities. ROS-independent.
- `wolf_planner_mpc::robotics`: Pinocchio model/kinematics, centroidal dynamics, self-collision constraints, legged gait and spline support.
- `wolf_planner_mpc::mpc`: public aggregate of the two. Link this target from Wolf planner packages.

The actual algorithm remains **multiple-shooting SQP**, with **HPIPM** solving each quadratic subproblem using **BLASFEO**. Automatic differentiation and generated model code remain **CppAD + CppADCodeGen**. Removing these dependencies would require changing the algorithm or derivative implementation; they are not ROS integration baggage. The unused OCS2 nonlinear IPM solver is different from HPIPM's required QP interior-point algorithm.

The copied mathematical sources remain in their original namespaces and header paths. That preserves traceability and avoids a gratuitous rename across numerical code. `hpipm_catkin` in a C++ include path is only an upstream namespace/directory name; the catkin package is not present.

## Required dependencies

| Dependency | Why it remains | Acquisition |
| --- | --- | --- |
| Eigen >= 3.3 | Matrix/vector algebra | System or environment package |
| Boost headers and Filesystem | Existing property-tree configuration and generated-library file operations | System or environment package |
| Threads and platform `dl` | SQP workers and generated-library loading | Toolchain |
| CppAD + CppADCodeGen | Differentiated dynamics/costs/constraints | Matched header snapshot embedded in this package |
| HPIPM + BLASFEO | SQP quadratic subproblem | Installed libraries, or explicit pinned fetch below |
| Pinocchio + HPP-FCL | Robot dynamics/kinematics and self-collision | System or environment package; robotics mode only |
| C compiler at runtime | First-use code generation for robot models | Toolchain (`gcc` in the retained upstream generator) |

There is no mandatory OpenMP, Boost.Log, Python, Raisim, MPC-Net, external QP-test library, robot-assets package, DDP/SLQ or nonlinear OCS2-IPM dependency. Existing task/reference `.info` files remain the configuration format.

## Build with ROS 2

From a sourced ROS 2 workspace with the regular Wolf dependencies:

```sh
colcon build --packages-up-to wolf_planner \
  --cmake-args -DWOLF_PLANNER_MPC_FETCH_QP_DEPS=ON
```

The fetch flag is an explicit network opt-in. Omit it when HPIPM and BLASFEO are already installed and discoverable through `CMAKE_PREFIX_PATH`. An offline build uses the same installed-library mode. The package deliberately fails with an actionable message rather than silently downloading missing software.

The fetched revisions are the exact pair declared by the pinned Wolf OCS2 fork:

| Component | Repository | Revision |
| --- | --- | --- |
| OCS2 | https://github.com/graiola/ocs2 | `0b54fe64361199f205884c3d38ad537e33ee9ace` |
| BLASFEO | https://github.com/giaf/blasfeo | `ae6e2d1dea015862a09990b95905038a756ffc7d` |
| HPIPM | https://github.com/giaf/hpipm | `255ffdf38d3a5e2c3285b29568ce65ae286e5faf` |

BLASFEO defaults to the portable `GENERIC` architecture. Set `-DWOLF_PLANNER_MPC_BLASFEO_TARGET=<target>` explicitly for deployment performance benchmarks. Do not assume the build host and deployed robot have the same instruction set. A change of BLASFEO architecture, compiler, dependency version or optimization flags requires repeating the numerical and timing validation.

The retained CppAD interface generates model libraries with its original `-march=native`, `-mtune=native` and `-ffast-math` defaults. This behavior has not been silently changed by extraction. Generated model caches therefore belong to the runtime host and configuration; regenerate them on the deployed architecture rather than copying a cache from a different development machine. The ordinary Wolf MPC CMake targets do not add these flags.

The legacy numerical fork uses Pinocchio/HPP-FCL APIs from its original generation. A ROS 2 application migration alone does not prove compatibility with every newer Pinocchio/Coal version. Use a compatible pinned dependency set and run the robot-level verification described in the repository migration document.

## Standalone numerical regression

```sh
cmake -S wolf_planner_mpc -B build/mpc \
  -DWOLF_PLANNER_MPC_STANDALONE=ON \
  -DWOLF_PLANNER_MPC_BUILD_ROBOTICS=OFF \
  -DWOLF_PLANNER_MPC_FETCH_QP_DEPS=ON \
  -DWOLF_PLANNER_MPC_BUILD_TESTS=ON \
  -DCMAKE_BUILD_TYPE=Release
cmake --build build/mpc --parallel 2
ctest --test-dir build/mpc --output-on-failure
```

For dependencies installed in a custom environment, activate that environment for runtime library discovery as well as setting `CMAKE_PREFIX_PATH` at configure time. The installed package does not bake development-machine paths into its CMake exports.

With CMake 4, the old pinned QP dependencies also need `-DCMAKE_POLICY_VERSION_MINIMUM=3.5`; this is a CMake policy compatibility setting, not a numerical change.

The test solves an analytically known LQR problem through the real SQP/HPIPM path, checks dynamics defects and shifted-horizon warm starts, compares one/two worker threads and feedback/feedforward policies, checks a switched equality-constrained problem through both projection and explicit HPIPM equalities, and compiles/loads CppAD models to check values, Jacobians, Hessians and sparse Gauss-Newton accumulation against explicit Jacobian products. With robotics enabled, a second test loads the checked-in Go1 URDF and task/reference configuration, generates the actual centroidal dynamics, checks gravity cancellation by balanced contact forces, and compares state/input derivatives against central finite differences.

These are numerical smoke/regression gates; they do not establish robot stability, runtime deadlines, contact correctness, or safe deployment.

## Provenance and maintenance

`third_party/ocs2/upstream_manifest.json` records original source paths and hashes. `cmake/sources.cmake` is the explicit source allowlist; no source globbing can silently reintroduce demos or unused solvers. `python3 tools/verify_vendor.py` checks the snapshot against the manifest. Two recorded patches provide Pinocchio header compatibility and prevent an out-of-bounds read in the upstream sparse Gauss-Newton row scan. The latter adds a loop bound without changing the intended derivative arithmetic. CMake and package wrappers are maintained by Wolf outside the copied source tree.

OCS2 is BSD-3-Clause. The copied CppAD tree includes its EPL-2.0 terms and alternative-license notice; CppADCodeGen includes EPL-1.0 and its alternative-license notice. HPIPM and BLASFEO have their own BSD terms. Original headers and complete notices are retained and installed. Do not label the complete dependency set as exclusively BSD.

## Verified configurations (2026-11-24)

- Numerical-only: GCC 14.2, CMake 4.4.5, Eigen 3.4.1, Boost 1.90.0, the pinned QP backend with `GENERIC` BLASFEO. Configure/build and numerical regression passed.
- Full numerical/robotics: GCC 14.2, Eigen 3.4.1, Boost 1.83.0, Pinocchio 2.7.0, HPP-FCL 2.4.4 and URDFDOM headers 1.1.2. Both numerical and Go1 dynamics regression tests passed.
- Installed consumption: separate CMake consumers found the installed package, linked `wolf_planner_mpc::mpc` and passed the numerical/Go1 tests using only installed includes/exports. Export files contain no checkout or original build paths.
- Ament packaging: actual ament-mode configure/build/install passed with the ROS 2 Humble SDK (ament_cmake 1.3.15). A separate installed ament consumer resolved all three exported targets, linked and ran symbols from both numerical libraries, and found the package through the sourced ament resource index. Ament exports register `HAS_LIBRARY_TARGET` for the standard ROS runtime library-path hook.
- Snapshot verification: 854 copied files with original hashes; two recorded patches for Pinocchio distance-header compatibility and sparse Gauss-Newton row bounds. SQP/HPIPM algorithms remain unchanged; the derivative implementation has the documented memory-safety correction.

The local full-build test environment used cmeel wheels. Their Octomap 1.10 library aliases were shipped as separate, identical files; HPP-FCL and its CMake dependencies loaded both names, causing duplicate static destructors. Converting those verified-identical aliases to ordinary symlinks in the temporary dependency environment resolved the error. This was an environment packaging fix, not a production MPC workaround or numerical source change.

The local RoboStack SDK deliberately suppresses ament library-path environment hooks. The ament consumer's runtime check therefore supplied its isolated library prefixes explicitly; package indexing and target exports were verified through the actual generated ament files. This SDK behavior does not remove the package's standard ament hook registration.

These results cover this package. ROS 2 executor/topic/lifecycle behavior, whole-body-controller integration, live robot stability and real-time deadline compliance require their own integration tests. Pinocchio/Coal versions beyond the tested configuration have not been certified by these checks.
