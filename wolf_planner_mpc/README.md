# Wolf MPC numerical backend

`wolf_planner_mpc` embeds the numerical closure used by Wolf's default and adaptive legged planners. It builds with ament for ROS 2 or as an ordinary CMake project. No external OCS2 package, catkin, ROS message, visualizer, simulator or robot-asset repository is needed to build this package.

## Coherent ROS 2 Jazzy image dependencies

The normal [wolf-setup image build](../README.md#install-and-launch-the-paired-stack)
compiles these dependencies, the controller and planner into the `wolf-app:jazzy`
Docker image. Its entrypoint sources `/opt/wolf_ws/install/setup.bash`; the
installed environment hook selects `/opt/wolf_ws/numerical` automatically.
WoLF deployment uses compiled Docker images. The source-build commands below
are for maintainers preparing an image layer or working inside a development
container with a custom numerical prefix.

Use one numerical ABI throughout the ROS process. The source-owned installer
builds the retained HPP-FCL/Pinocchio pair against the same system Eigen, Boost,
Assimp and URDFDOM used by the controller. It performs no system package changes:

```sh
source /opt/ros/jazzy/setup.bash
./wolf_planner_mpc/tools/install_numerical_dependencies.sh \
  --prefix "$HOME/wolf_ws/numerical" --build-root /tmp/wolf-numerics-build \
  --jobs 2 --fetch
```

The prefix must be writable by the invoking user. A user workspace prefix works
as well. Install `cmake`, `g++`, `make`, `git`, `patch`, `pkg-config`, `libeigen3-dev`,
`libboost-chrono-dev`, `libboost-filesystem-dev`, `libboost-serialization-dev`,
`libassimp-dev`, `liburdfdom-dev` and `liburdfdom-headers-dev` in the image's base
layer before calling it. Optional OctoMap must come from that same layer.
HPP-FCL is pinned to `1c6f0a1d9c8d47914ab2196845327b3836de4b32` and Pinocchio
to `0caf0ca4d07e63834cdc420c703993662c59e01b`; their required CMake submodules
stay pinned. Optional robot-example assets and Qhull source are not fetched.
Offline builds omit `--fetch` and reuse clean exact source checkouts beneath
`<build-root>/sources/`.

The prefix's `setup.bash` is available for standalone CMake consumers and
dependency provisioning. ROS packages use the ament hook described below, so a
normal paired deployment does not require sourcing it separately. The installer stores
source revisions, compatibility patch digests, CMake caches, library hashes and the resolved runtime shared
library closure beneath `share/wolf_planner_mpc/numerical-toolchain/`. Keep the
same base-system libraries in builder and runtime images; copying the two
numerical `.so` files alone does not supply their dependency closure. Do not mix
unrelated cmeel/Conda numerical binaries with the ROS process's URDFDOM ABI.

HPIPM and BLASFEO remain owned by the package's existing pinned CMake fetch path
(`WOLF_PLANNER_MPC_FETCH_QP_DEPS=ON`) or its installed dependency discovery.
The runtime also needs its configured native C compiler for first-use CppADCodeGen and a writable
model cache. Cache keys include model/configuration contents and the numerical
build ABI; DDS domains and ROS node identities isolate concurrent generation. ROS nodes default
to `$XDG_CACHE_HOME/wolf_planner`, then `$HOME/.cache/wolf_planner`, with a
per-user temporary directory as the last fallback. Set the absolute
`codegen_cache_directory` launch/ROS parameter for a writable mounted cache.
These caches are local-machine artifacts and must not be copied between unlike CPUs. Prewarming
a selected robot/configuration in the target image is a separate deployment step.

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
| C compiler at runtime | First-use code generation for robot models | Configured native C compiler; see `WOLF_PLANNER_MPC_CODEGEN_C_COMPILER` |

There is no mandatory OpenMP, Boost.Log, Python, Raisim, MPC-Net, external QP-test library, robot-assets package, DDP/SLQ or nonlinear OCS2-IPM dependency. Existing task/reference `.info` files remain the configuration format.

## Build with ROS 2

`wolf-setup/support/build_workspace.sh` is an image-build helper that selects the
paired package closure and passes the numerical prefix automatically. For a
manually managed workspace inside a builder/development container, with ROS
and the regular Wolf dependencies available:

```sh
colcon build --packages-up-to wolf_controller wolf_planner \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DWOLF_PLANNER_MPC_NUMERICAL_PREFIX="$HOME/wolf_ws/numerical" \
  -DWOLF_PLANNER_MPC_FETCH_QP_DEPS=ON
source install/setup.bash
```

`WOLF_PLANNER_MPC_NUMERICAL_PREFIX` selects an existing absolute numerical
installation. CMake prioritizes it during dependency discovery and verifies
that the actual Pinocchio/HPP-FCL package configurations and imported libraries
resolve within that same prefix. A mismatched cached package or copied config
with an external library path fails configuration.

The installed ament hook exports the prefix through `CMAKE_PREFIX_PATH`, its
actual imported library directories through `LD_LIBRARY_PATH`, and existing
pkg-config directories through `PKG_CONFIG_PATH`. Both isolated and merged
colcon installs use the standard `install/setup.bash`; repeated sourcing does
not duplicate paths or discard an existing environment. An external prefix
such as `/opt/wolf_numerics` works the same way. Leave the option empty for
libraries already supplied by a system/ROS underlay, or for standalone CMake
builds that do not need a ROS environment hook.

The selected prefix is an installation contract, not a relocation feature.
The retained Pinocchio export and configured code-generation compiler can
contain absolute paths. Preserve their locations between image builder and
runtime layers, and rebuild after moving the numerical installation. This hook
does not copy system libraries, replace the system ABI, or change solver code.
The [native installation gate](../tests/runtime_environment/README.md) checks
fresh-shell loading of the real libraries and rejects mismatched prefixes.

The fetch flag is an explicit network opt-in. Omit it when HPIPM and BLASFEO are already installed and discoverable through `CMAKE_PREFIX_PATH`. An offline build uses the same installed-library mode. The package deliberately fails with an actionable message rather than silently downloading missing software.

The fetched revisions are the exact pair declared by the pinned Wolf OCS2 fork:

| Component | Repository | Revision |
| --- | --- | --- |
| OCS2 | https://github.com/graiola/ocs2 | `0b54fe64361199f205884c3d38ad537e33ee9ace` |
| BLASFEO | https://github.com/giaf/blasfeo | `ae6e2d1dea015862a09990b95905038a756ffc7d` |
| HPIPM | https://github.com/giaf/hpipm | `255ffdf38d3a5e2c3285b29568ce65ae286e5faf` |

BLASFEO defaults to the portable `GENERIC` architecture. Set `-DWOLF_PLANNER_MPC_BLASFEO_TARGET=<target>` explicitly for deployment performance benchmarks. Do not assume the build host and deployed robot have the same instruction set. A change of BLASFEO architecture, compiler, dependency version or optimization flags requires repeating the numerical and timing validation.

`WOLF_PLANNER_MPC_CODEGEN_C_COMPILER` is a CMake `FILEPATH` cache option that defaults to `CMAKE_C_COMPILER`. It must be an absolute native GCC-compatible C compiler path available both during the build and at runtime. Set it explicitly for a deployment image if its compiler location differs from the builder. The retained generator now preserves that absolute path as `argv[0]`, so a second compiler on `PATH` cannot redirect GCC’s internal executable lookup. Generated sources are C; installing `g++` on Ubuntu also provides the needed GCC driver.

The retained CppAD interface generates model libraries with its original `-march=native`, `-mtune=native` and `-ffast-math` defaults. This behavior has not been silently changed by extraction. Generated model caches therefore belong to the runtime host and configuration; regenerate them on the deployed architecture rather than copying a cache from a different development machine. The ordinary Wolf MPC CMake targets do not add these flags.

The legacy numerical fork uses Pinocchio/HPP-FCL APIs from its original generation. A ROS 2 application migration alone does not prove compatibility with every newer Pinocchio/Coal version. Use a compatible pinned dependency set and run the robot-level verification described in the repository migration document.

The planner and controller must also agree on the URDFDOM **binary interface**
when loaded into one process. A prebuilt Pinocchio library from a Python-wheel
environment may use an older URDFDOM generation than a ROS SDK. Matching
Pinocchio version numbers alone does not establish compatibility: the checked
URDFDOM3/headers1.1.2 and URDFDOM6/headers3.0.1 environments have different
`urdf::JointLimits` layouts but overlapping C++ symbol names. Do not combine
those parser libraries and headers in a shared process.

Use the source-owned installer above when constructing the supported image.
It builds both libraries against the already selected system dependencies,
records the actual link closure, and supplies the same prefix to every
consumer. The prior Humble experiment and its deliberately isolated dependency
selection remain documented in [the historical validation record](../docs/VALIDATION.md).
They are not the current installation recipe.

The installer applies two recorded build/header compatibility patches in separate
prepared source trees; verified upstream Git checkouts stay untouched:

- HPP-FCL exports OctoMap as a required downstream dependency only when OctoMap
  was present during its own build. It remains optional for this planner.
- Pinocchio requires Boost 1.69 or newer and omits the obsolete compiled
  Boost.System target. System has been header-only since 1.69; its empty stub
  library was removed in [Boost 1.89](https://www.boost.org/releases/1.89.0/).
  Its automatic-differentiation header also explicitly includes the Boost MPL
  integer declaration it uses, instead of relying on transitive includes.

Patch files and their SHA256 digests are included in the installation receipt.
These changes affect dependency discovery and header completeness, not robot dynamics or collision
algorithms. The retained SQP source has its separate five-patch provenance
chain described below.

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

The test solves an analytically known LQR problem through the real SQP/HPIPM path, checks dynamics defects and shifted-horizon warm starts, compares one/two worker threads and feedback/feedforward policies, checks a switched equality-constrained problem through both projection and explicit HPIPM equalities, and compiles/loads CppAD models to check values, Jacobians, Hessians and sparse Gauss-Newton accumulation against explicit Jacobian products. With robotics enabled, a second test loads the checked-in Go1 URDF and task/reference configuration, generates the actual centroidal dynamics, checks gravity cancellation by balanced contact forces, and compares state/input derivatives against central finite differences. It also constructs collision geometry directly from an original sphere URDF, checks full and reduced models at nonzero locked/active joint angles against independent analytic distances, and exercises named-link expansion and index-based pairs without requiring a stored URDF tree.

These are numerical smoke/regression gates; they do not establish robot stability, runtime deadlines, contact correctness, or safe deployment.

## Provenance and maintenance

`third_party/ocs2/upstream_manifest.json` records original source paths and hashes. `cmake/sources.cmake` is the explicit source allowlist; no source globbing can silently reintroduce demos or unused solvers. `python3 tools/verify_vendor.py` checks the snapshot against the manifest. Five recorded patches provide Pinocchio distance-header compatibility, prevent an out-of-bounds read in the upstream sparse Gauss-Newton row scan, replace the removed URDFDOM XML-export/TinyXML path with Pinocchio's original-file geometry parser, supply explicit standard assertion includes for Eigen 5, and preserve the configured compiler identity during runtime model generation. The verifier checks all hashes and reverses/replays the ordered patches in a temporary directory. The row fix adds a bound without changing the intended derivative arithmetic; the geometry fix preserves reduced-model BODY-frame placements and requires the original URDF filename at construction. Original hashes, final patched hashes and the ordered patch chain remain recorded. CMake and package wrappers are maintained by Wolf outside the copied source tree.

OCS2 is BSD-3-Clause. The copied CppAD tree includes its EPL-2.0 terms and alternative-license notice; CppADCodeGen includes EPL-1.0 and its alternative-license notice. HPIPM and BLASFEO have their own BSD terms. Original headers and complete notices are retained and installed. Do not label the complete dependency set as exclusively BSD.

## Historical verified configurations (2026-11-24)

- Numerical-only: GCC 14.2, CMake 4.4.5, Eigen 3.4.1, Boost 1.90.0, the pinned QP backend with `GENERIC` BLASFEO. Configure/build and numerical regression passed.
- Historical full numerical/robotics gate, before patch 0003: GCC 14.2, Eigen 3.4.1, Boost 1.83.0, Pinocchio 2.7.0, HPP-FCL 2.4.4, URDFDOM 3 and urdfdom_headers 1.1.2. Both numerical and Go1 dynamics regressions passed in that separate numerical environment. This is not evidence for mixing its URDF parser with the newer controller SDK.
- Historical coherent numerical/robotics gate, including patch 0003: unmodified official Pinocchio 2.7.0 rebuilt with the same Eigen/Boost/HPP-FCL versions and the controller SDK's URDFDOM 6.0.2/headers 3.0.1. Fresh Release build/install passed; **2/2** numerical/robotics tests passed in **14.17 seconds**. The robotics test includes original-file full/reduced sphere distances, nonzero locked and active coordinates, named-link expansion and the index-pair constructor. Runtime dependency inspection and the four-URDF parser/model probe also passed.
- Historical installed consumption gate, before patch 0003: separate CMake consumers found the installed package, linked `wolf_planner_mpc::mpc` and passed the numerical/Go1 tests using only installed includes/exports. Export files contained no checkout or original build paths.
- Historical ament packaging gate, before patch 0003: actual ament-mode configure/build/install passed with the ROS 2 Humble SDK (ament_cmake 1.3.15). A separate installed ament consumer resolved all three exported targets, linked and ran symbols from both numerical libraries, and found the package through the sourced ament resource index. Ament exports register `HAS_LIBRARY_TARGET` for the standard ROS runtime library-path hook.
- Snapshot verification: 854 copied files with preserved original hashes and three recorded patches. Reverse/replay of the ordered patch series reproduces all three modified files and their original/final hashes. SQP/HPIPM algorithms remain unchanged; the derivative implementation has the documented memory-safety correction.

The local full-build test environment used cmeel wheels. Their Octomap 1.10 library aliases were shipped as separate, identical files; HPP-FCL and its CMake dependencies loaded both names, causing duplicate static destructors. Converting those verified-identical aliases to ordinary symlinks in the temporary dependency environment resolved the error. This was an environment packaging fix, not a production MPC workaround or numerical source change.

The local RoboStack SDK deliberately suppresses ament library-path environment hooks. The ament consumer's runtime check therefore supplied its isolated library prefixes explicitly; package indexing and target exports were verified through the actual generated ament files. This SDK behavior does not remove the package's standard ament hook registration.

The current ROS 2-only work and fresh checks are recorded in [ROS2_ONLY_VALIDATION.md](../docs/ROS2_ONLY_VALIDATION.md). These historical results cover this package. ROS 2 executor/topic/lifecycle behavior, whole-body-controller integration, live robot stability and real-time deadline compliance require their own integration tests. Pinocchio/Coal versions beyond the tested configuration have not been certified by these checks.
