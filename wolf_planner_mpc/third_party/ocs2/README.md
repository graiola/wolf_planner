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
multi-row residual tests against explicit Jacobian products. These are the only
two modified copied files; the manifest records both original and patched hashes.

Build and packaging files are Wolf-owned and live outside the snapshot.
