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

The planner and controller must also agree on the URDFDOM **binary interface**
when loaded into one process. A prebuilt Pinocchio library from a Python-wheel
environment may use an older URDFDOM generation than a ROS SDK. Matching
Pinocchio version numbers alone does not establish compatibility: the checked
URDFDOM3/headers1.1.2 and URDFDOM6/headers3.0.1 environments have different
`urdf::JointLimits` layouts but overlapping C++ symbol names. Do not combine
those parser libraries and headers in a shared process.

For the native controller integration gate, official Pinocchio 2.7.0 at
[`0caf0ca`](https://github.com/stack-of-tasks/pinocchio/tree/0caf0ca4d07e63834cdc420c703993662c59e01b)
was rebuilt without source patches against the controller SDK's URDFDOM6.0.2
and headers3.0.1, retaining Eigen3.4.1, Boost1.83 and HPP-FCL2.4.4. The MPC
robotics library and its planner consumers must then be rebuilt against that
same underlay. Prefer one consistent dependency installation for a deployment;
changing library search paths cannot repair incompatible object layouts.
The complete integration result and its scope are recorded in
[the validation record](../docs/VALIDATION.md).

### Reproduce the coherent robotics underlay

The following Linux recipe reproduces the dependency selection used for the
URDFDOM 6 qualification. Supply existing prefixes containing **URDFDOM 6.0.2,
urdfdom_headers 3.0.1 and console_bridge 1.0.2** in the controller SDK, and
**Eigen 3.4.1, Boost 1.83.0, HPP-FCL 2.4.4 and Octomap 1.10** in the numerical
prefix. The paths below use the tested SDK/cmeel CMake-directory layout; adapt
directory locations to another installation without mixing dependency versions.
The qualified compiler was GCC 14.2.0 and CMake was 4.5.1.

```sh
MPC_SDK_PREFIX=/absolute/path/to/controller-sdk
MPC_NUMERIC_PREFIX=/absolute/path/to/numerical-prefix
MPC_PIN_WORK="$PWD/build/pinocchio-2.7-urdf6"
MPC_PIN_INSTALL="$MPC_PIN_WORK/install"
mkdir -p "$MPC_PIN_WORK"

git clone --no-checkout https://github.com/stack-of-tasks/pinocchio \
  "$MPC_PIN_WORK/source"
git -C "$MPC_PIN_WORK/source" checkout --detach \
  0caf0ca4d07e63834cdc420c703993662c59e01b
git -C "$MPC_PIN_WORK/source" submodule update --init cmake

cat > "$MPC_PIN_WORK/dependencies.cmake" <<EOF
set(CMAKE_POLICY_DEFAULT_CMP0167 OLD CACHE STRING "" FORCE)
set(Eigen3_DIR "$MPC_NUMERIC_PREFIX/share/eigen3/cmake" CACHE PATH "" FORCE)
set(BOOST_ROOT "$MPC_NUMERIC_PREFIX" CACHE PATH "" FORCE)
set(Boost_DIR "$MPC_NUMERIC_PREFIX/lib/cmake/Boost-1.83.0" CACHE PATH "" FORCE)
set(Boost_INCLUDE_DIR "$MPC_NUMERIC_PREFIX/include" CACHE PATH "" FORCE)
set(Boost_LIBRARY_DIR_RELEASE "$MPC_NUMERIC_PREFIX/lib" CACHE PATH "" FORCE)
set(Boost_LIBRARY_DIR_DEBUG "$MPC_NUMERIC_PREFIX/lib" CACHE PATH "" FORCE)
set(Boost_NO_SYSTEM_PATHS ON CACHE BOOL "" FORCE)
set(Boost_NO_BOOST_CMAKE ON CACHE BOOL "" FORCE)
set(hpp-fcl_DIR "$MPC_NUMERIC_PREFIX/lib/cmake/hpp-fcl" CACHE PATH "" FORCE)
set(octomap_DIR "$MPC_NUMERIC_PREFIX/share/octomap" CACHE PATH "" FORCE)
set(urdfdom_DIR "$MPC_SDK_PREFIX/lib/urdfdom/cmake" CACHE PATH "" FORCE)
set(urdfdom_headers_DIR "$MPC_SDK_PREFIX/lib/urdfdom_headers/cmake" CACHE PATH "" FORCE)
set(console_bridge_DIR "$MPC_SDK_PREFIX/lib/console_bridge/cmake" CACHE PATH "" FORCE)
EOF

export PATH="$MPC_SDK_PREFIX/bin:/usr/bin:/bin"
export LD_LIBRARY_PATH="$MPC_SDK_PREFIX/lib:$MPC_PIN_INSTALL/lib:$MPC_NUMERIC_PREFIX/lib"
export PKG_CONFIG_PATH="$MPC_SDK_PREFIX/lib/pkgconfig:$MPC_NUMERIC_PREFIX/lib/pkgconfig:$MPC_NUMERIC_PREFIX/share/pkgconfig"
cmake -S "$MPC_PIN_WORK/source" -B "$MPC_PIN_WORK/build" \
  -C "$MPC_PIN_WORK/dependencies.cmake" -UBoost_ROOT \
  -G 'Unix Makefiles' -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_COMPILER=/usr/bin/g++ -DCMAKE_CXX_STANDARD=17 \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.10 \
  -DCMAKE_INSTALL_PREFIX="$MPC_PIN_INSTALL" \
  -DCMAKE_PREFIX_PATH="$MPC_SDK_PREFIX;$MPC_NUMERIC_PREFIX" \
  -DBUILD_PYTHON_INTERFACE=OFF -DBUILD_TESTING=OFF \
  -DBUILD_ADVANCED_TESTING=OFF -DBUILD_BENCHMARK=OFF -DBUILD_UTILS=OFF \
  -DBUILD_DOCUMENTATION=OFF -DINSTALL_DOCUMENTATION=OFF \
  -DBUILD_WITH_URDF_SUPPORT=ON -DBUILD_WITH_COLLISION_SUPPORT=ON \
  -DBUILD_WITH_OPENMP_SUPPORT=OFF -DBUILD_WITH_AUTODIFF_SUPPORT=OFF \
  -DBUILD_WITH_CODEGEN_SUPPORT=OFF -DBUILD_WITH_CASADI_SUPPORT=OFF \
  -DPKG_CONFIG_EXECUTABLE=/usr/bin/pkg-config
cmake --build "$MPC_PIN_WORK/build" --target pinocchio --parallel 1
cmake --install "$MPC_PIN_WORK/build"
```

The pinned commit is the official `v2.7.0` source and pins its `cmake` submodule
to `fff972a050d2f8812c3c55bea92b6a67d71f615b`. No Pinocchio source patch,
replacement header or compatibility alias was used. Its tests, Python bindings,
benchmarks and examples are outside this library-only build. Disabling
Pinocchio's own optional autodiff/codegen targets does not disable OCS2's retained
CppAD dynamics generation.

Use a fresh build directory and the same initial cache for the MPC library and
each planner consumer. After the `-C` argument, pass
`-DBoost_NO_BOOST_CMAKE=OFF` so these consumers use the explicitly pinned
Boost 1.83 package configuration in `Boost_DIR`; retaining the Pinocchio-only
build's module-lookup setting selected the SDK's Boost 1.90 in the backend
configure. Also pass
`-Dpinocchio_DIR="$MPC_PIN_INSTALL/lib/cmake/pinocchio"` and put that install
ahead of any older Pinocchio prefix in `CMAKE_PREFIX_PATH`. Explicit package
directories and this Boost lookup mode matter because the SDK also contains
newer Eigen/Boost packages; prefix order alone did not specify the intended
numerical dependency set.
The initial cache is local build configuration, not an installed export or an
instruction to overwrite the controller SDK. The `-UBoost_ROOT` spelling clears
an incompatible mixed-case hint while the intended `BOOST_ROOT` stays pinned.

For example, from this repository's root with the previously pinned QP pair
installed in `MPC_QP_PREFIX`, rebuild and exercise the complete backend:

```sh
MPC_QP_PREFIX=/absolute/path/to/pinned-qp-install
export LD_LIBRARY_PATH="$MPC_SDK_PREFIX/lib:$MPC_PIN_INSTALL/lib:$MPC_QP_PREFIX/lib:$MPC_NUMERIC_PREFIX/lib"
cmake -S wolf_planner_mpc -B build/mpc-urdf6 \
  -C "$MPC_PIN_WORK/dependencies.cmake" -UBoost_ROOT \
  -DBoost_NO_BOOST_CMAKE=OFF \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.10 -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$MPC_PIN_INSTALL;$MPC_QP_PREFIX;$MPC_SDK_PREFIX;$MPC_NUMERIC_PREFIX" \
  -Dpinocchio_DIR="$MPC_PIN_INSTALL/lib/cmake/pinocchio" \
  -DWOLF_PLANNER_MPC_STANDALONE=ON -DWOLF_PLANNER_MPC_BUILD_ROBOTICS=ON \
  -DWOLF_PLANNER_MPC_BUILD_TESTS=ON -DWOLF_PLANNER_MPC_FETCH_QP_DEPS=OFF
cmake --build build/mpc-urdf6 --parallel 1
ctest --test-dir build/mpc-urdf6 --output-on-failure
```

Inspect both CMake's resolved directories and the actual runtime libraries.
The qualified Pinocchio DSO has SONAME `libpinocchio.so.2.7.0` and requires
`liburdfdom_model.so.6`; recursive `ldd` resolution selected the SDK parser and
no URDFDOM 3 parser. A compile/run probe checked the 56-byte `urdf::JointLimits`
layout, exact numerical header versions and SDK-parser-to-Pinocchio conversion
of all four retained robot URDFs. The freshly rebuilt backend then passed both
numerical and robotics regressions, including the original-file collision test.
Rebuild the planner interface/plugins as well: their headers and generated
models must belong to the same dependency set. Shared-library inspection and
these regressions qualify this tested combination; they do not replace the
controller's integration gate.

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

`third_party/ocs2/upstream_manifest.json` records original source paths and hashes. `cmake/sources.cmake` is the explicit source allowlist; no source globbing can silently reintroduce demos or unused solvers. `python3 tools/verify_vendor.py` checks the snapshot against the manifest. Three recorded patches provide Pinocchio distance-header compatibility, prevent an out-of-bounds read in the upstream sparse Gauss-Newton row scan, and replace the removed URDFDOM XML-export/TinyXML path with Pinocchio's original-file geometry parser. The row fix adds a bound without changing the intended derivative arithmetic; the geometry fix preserves reduced-model BODY-frame placements and requires the original URDF filename at construction. Original hashes, final patched hashes and the ordered patch chain remain recorded. CMake and package wrappers are maintained by Wolf outside the copied source tree.

OCS2 is BSD-3-Clause. The copied CppAD tree includes its EPL-2.0 terms and alternative-license notice; CppADCodeGen includes EPL-1.0 and its alternative-license notice. HPIPM and BLASFEO have their own BSD terms. Original headers and complete notices are retained and installed. Do not label the complete dependency set as exclusively BSD.

## Verified configurations (2026-11-24)

- Numerical-only: GCC 14.2, CMake 4.4.5, Eigen 3.4.1, Boost 1.90.0, the pinned QP backend with `GENERIC` BLASFEO. Configure/build and numerical regression passed.
- Historical full numerical/robotics gate, before patch 0003: GCC 14.2, Eigen 3.4.1, Boost 1.83.0, Pinocchio 2.7.0, HPP-FCL 2.4.4, URDFDOM 3 and urdfdom_headers 1.1.2. Both numerical and Go1 dynamics regressions passed in that separate numerical environment. This is not evidence for mixing its URDF parser with the newer controller SDK.
- Current coherent numerical/robotics gate, including patch 0003: unmodified official Pinocchio 2.7.0 rebuilt with the same Eigen/Boost/HPP-FCL versions and the controller SDK's URDFDOM 6.0.2/headers 3.0.1. Fresh Release build/install passed; **2/2** numerical/robotics tests passed in **14.17 seconds**. The robotics test includes original-file full/reduced sphere distances, nonzero locked and active coordinates, named-link expansion and the index-pair constructor. Runtime dependency inspection and the four-URDF parser/model probe also passed.
- Historical installed consumption gate, before patch 0003: separate CMake consumers found the installed package, linked `wolf_planner_mpc::mpc` and passed the numerical/Go1 tests using only installed includes/exports. Export files contained no checkout or original build paths.
- Historical ament packaging gate, before patch 0003: actual ament-mode configure/build/install passed with the ROS 2 Humble SDK (ament_cmake 1.3.15). A separate installed ament consumer resolved all three exported targets, linked and ran symbols from both numerical libraries, and found the package through the sourced ament resource index. Ament exports register `HAS_LIBRARY_TARGET` for the standard ROS runtime library-path hook.
- Current snapshot verification: 854 copied files with preserved original hashes and three recorded patches. Reverse/replay of the ordered patch series reproduces all three modified files and their original/final hashes. SQP/HPIPM algorithms remain unchanged; the derivative implementation has the documented memory-safety correction.

The local full-build test environment used cmeel wheels. Their Octomap 1.10 library aliases were shipped as separate, identical files; HPP-FCL and its CMake dependencies loaded both names, causing duplicate static destructors. Converting those verified-identical aliases to ordinary symlinks in the temporary dependency environment resolved the error. This was an environment packaging fix, not a production MPC workaround or numerical source change.

The local RoboStack SDK deliberately suppresses ament library-path environment hooks. The ament consumer's runtime check therefore supplied its isolated library prefixes explicitly; package indexing and target exports were verified through the actual generated ament files. This SDK behavior does not remove the package's standard ament hook registration.

These results cover this package. ROS 2 executor/topic/lifecycle behavior, whole-body-controller integration, live robot stability and real-time deadline compliance require their own integration tests. Pinocchio/Coal versions beyond the tested configuration have not been certified by these checks.
