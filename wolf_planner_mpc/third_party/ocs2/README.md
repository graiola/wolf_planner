# OCS2 numerical source snapshot

Source: https://github.com/graiola/ocs2
Revision: `0b54fe64361199f205884c3d38ad537e33ee9ace`

This is the source closure used by Wolf's SQP planners, not an independent ROS package. The original `ocs2` namespaces and include names are retained to keep the mathematical implementation traceable. `hpipm_catkin` is the upstream wrapper's include name only; no catkin build or runtime dependency remains.

Retained: core numerical types, automatic differentiation, costs and constraints, optimal-control transcription/rollout/reference support, MPC/MRT, SQP, HPIPM adapter, robot-coordinate utilities, Pinocchio/centroidal interfaces, self-collision and legged dynamics/gait/spline support. CppAD and CppADCodeGen headers are preserved as the compatible pair from the same revision, including their independent licenses.

Excluded: ROS transports/messages/visualizers, robot assets and examples, DDP/SLQ, OCS2-IPM, SLP, Frank-Wolfe, learning/MPC-Net, Python bindings, Raisim, loopshaping, unused Boost.Log and QP test utilities. HPIPM's interior-point QP algorithm remains required by SQP; it is distinct from the removed OCS2-IPM nonlinear solver.

Every copied file is listed with its original path and SHA-256 in `upstream_manifest.json`. The explicit compiled allowlist is `../../cmake/sources.cmake`. Local edits, if required, must be recorded as patches and listed below rather than silently changing provenance. Retain `LICENCE.txt` and each file's copyright header when redistributing.

## Local modifications

`patches/0001-pinocchio-distance-header-compat.patch` conditionally includes
Pinocchio 3's `collision/distance.hpp`; Pinocchio 2 exposes the same API through
`algorithm/geometry.hpp`. This is a header-location compatibility fix, with no
numerical algorithm change. The manifest preserves the original hash and records
the patched hash and patch-file hash.

`patches/0002-gauss-newton-sparse-row-bounds.patch` bounds the sparse Jacobian
row scan before reading its next element. The upstream loop read one element
past the final nonzero while constructing the Gauss-Newton Hessian. The fix
preserves the intended arithmetic and is covered by generated single-row and
multi-row residual tests against explicit Jacobian products.

`patches/0003-original-urdf-collision-geometry.patch` passes the original URDF
filename to Pinocchio's public geometry parser. Both geometry constructors now
require that filename immediately after the Pinocchio interface. This removes
the URDFDOM XML-export/TinyXML round trip, which is unavailable in URDFDOM 6,
and the requirement for a stored URDF tree. `LeggedInterface` supplies the same
original file used to construct the robot model. Pinocchio attaches collision
objects through that model's BODY frames: reduced models retain the transform
of each locked joint there. The robotics regression checks full and reduced
models against analytic sphere distances at nonzero locked and active joint
angles, including multiple collision objects on a named link and index-based
pairs. The parser still needs the original file and any referenced mesh assets
when the interface is constructed.

`patches/0004-explicit-standard-includes.patch` adds explicit `<cassert>`
includes wherever retained solver/model sources use the standard assertion
macro. Earlier Eigen headers happened to supply that declaration transitively;
Eigen 5 no longer does. This patch changes includes only, with no arithmetic
or assertion-condition changes.

`patches/0005-codegen-compiler-identity.patch` selects the native C compiler
configured by Wolf's CMake wrapper and passes its absolute executable path as
`argv[0]`. GCC uses that identity to locate its internal `cc1` executable. The
upstream basename-only invocation could select a different compiler directory
from `PATH`, even when `execv()` launched the intended absolute binary. The
generated C sources, optimization flags and numerical calculations are unchanged.

Apply patches in the listed order. The manifest preserves every original hash,
records each modified file's final hash, and lists the ordered patch chain when
more than one patch changes the same file. `tools/verify_vendor.py` verifies
all files and reverses/replays the complete series in a temporary directory.

Build and packaging files are Wolf-owned and live outside the snapshot.
