# Numerical environment installation gate

Run this focused gate from the same Jazzy/system environment used to build the
coherent numerical pair:

```sh
python3 tests/runtime_environment/check.py \
  --numerical-prefix "$HOME/wolf_ws/numerical" \
  --output /tmp/wolf-runtime-environment-check
```

The output directory must be new. The test builds a small actual ament package
with the production hook generator, using the installed Pinocchio/HPP-FCL
packages. It does not rebuild or replace the solver. It verifies:

- Isolated and merged colcon installs.
- A fresh shell can source only the workspace `install/setup.bash` and resolve
  both numerical libraries by SONAME, including their transitive dependencies.
- The loaded files match the exact configured imported libraries.
- Package-level shell hooks and colcon DSV hooks both preserve existing paths
  and remain duplicate-free when sourced twice.
- Missing hooks fail the same runtime probe, and cached package configurations
  or imported library paths from another numerical prefix fail configuration.

The native probe deliberately does not link numerical targets or embed their
directories as an RPATH. This prevents a successful build from masking missing
runtime environment paths. The test assumes the supported source-installed
Pinocchio 2.7/HPP-FCL 2.4 pair and its `lib/cmake` layout. It uses their real
installed libraries; no replacement solver or numerical stubs are involved.

The parent `tests/COLCON_IGNORE` excludes this fixture from the deployed source
graph. This packaging gate does not repeat the separate numerical, controller,
robot-model or physical-plant acceptance checks.
