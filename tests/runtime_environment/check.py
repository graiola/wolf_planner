#!/usr/bin/env python3
"""Exercise the real ament hook and installed numerical libraries, without SQP rebuilds."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


PROBE = Path(__file__).resolve().parent / "probe"
PACKAGE = "wolf_mpc_environment_probe"


def run(command, log, *, env=None, expected=0):
    result = subprocess.run(command, env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    log.write_text(result.stdout)
    if (result.returncode == 0) != (expected == 0):
        raise AssertionError(f"Unexpected exit {result.returncode}: {command}\n{result.stdout}")
    return result.stdout


def clean_environment():
    # No inherited numerical prefix, loader path, ROS overlay or Python path.
    return {"HOME": str(Path.home()), "PATH": "/usr/bin:/bin", "LANG": "C.UTF-8"}


def check_layout(prefix, output, merged):
    layout = "merged" if merged else "isolated"
    root = output / layout
    root.mkdir()
    install = root / "install"
    build = root / "build"
    command = ["colcon", "--log-base", str(root / "log"), "build", "--base-paths", str(PROBE),
               "--build-base", str(build), "--install-base", str(install), "--executor", "sequential"]
    if merged:
        command.append("--merge-install")
    command.extend(["--cmake-args", "-DCMAKE_BUILD_TYPE=Release",
                    f"-DWOLF_PLANNER_MPC_NUMERICAL_PREFIX={prefix}"])
    run(command, root / "build.log")
    package_prefix = install if merged else install / PACKAGE
    executable = package_prefix / "lib" / PACKAGE / "numerical_runtime_probe"
    libraries = (build / PACKAGE / "numerical-libraries.txt").read_text().splitlines()
    assert len(libraries) == 2
    assert all(Path(library).is_file() for library in libraries)
    baseline = run([str(executable), *libraries], root / "unsourced.log",
                   env=clean_environment(), expected=1)
    assert "Unable to load numerical library" in baseline, baseline

    # Workspace setup uses colcon's DSV path; package local_setup exercises the
    # POSIX shell hook. Both must work without the numerical setup.bash.
    setup_files = {"workspace": install / "setup.bash",
                   "package": package_prefix / "share" / PACKAGE / "local_setup.bash"}
    expected_paths = {"CMAKE_PREFIX_PATH": {str(prefix)},
                      "LD_LIBRARY_PATH": {str(Path(library).resolve().parent) for library in libraries},
                      "PKG_CONFIG_PATH": {str(prefix / "lib" / "pkgconfig")}}
    script = '''set -e
source "$1"
source "$1"
"$2" -c 'import json, os; print(json.dumps({key: os.environ.get(key, "") for key in ("CMAKE_PREFIX_PATH", "LD_LIBRARY_PATH", "PKG_CONFIG_PATH")}))'
"$3" "$4" "$5"
'''
    for mode, setup in setup_files.items():
        environment = clean_environment()
        environment.update({key: f"/existing/{key.lower()}" for key in expected_paths})
        text = run(["bash", "--noprofile", "--norc", "-c", script, "runtime-hook-test",
                    str(setup), sys.executable, str(executable), *libraries],
                   root / f"{mode}-sourced.log", env=environment)
        exported = json.loads(next(line for line in text.splitlines() if line.startswith("{")))
        for key, paths in expected_paths.items():
            entries = exported[key].split(os.pathsep)
            for path in paths:
                assert entries.count(path) == 1, (layout, mode, key, entries)
            assert f"/existing/{key.lower()}" in entries, (layout, mode, key, entries)
        assert text.count("Loaded ") == 2, text
    print(f"PASS: {layout} workspace/package sourcing, idempotency, exact runtime libraries", flush=True)


def check_mismatched_configuration(prefix, output):
    wrong = output / "wrong-prefix"
    wrong.mkdir()
    text = run(["cmake", "-S", str(PROBE), "-B", str(output / "wrong-config-build"),
                f"-DWOLF_PLANNER_MPC_NUMERICAL_PREFIX={wrong}",
                f"-Dpinocchio_DIR={prefix / 'lib/cmake/pinocchio'}",
                f"-Dhpp-fcl_DIR={prefix / 'lib/cmake/hpp-fcl'}"],
               output / "wrong-config.log", expected=1)
    assert "Pinocchio package configuration resolves outside" in text, text
    print("PASS: a cached package configuration from another prefix is rejected", flush=True)


def check_stale_imported_library(prefix, output):
    copied = output / "copied-prefix"
    shutil.copytree(prefix / "lib/cmake", copied / "lib/cmake")
    (copied / "include").mkdir()
    # The supported Pinocchio export retains an absolute library location.
    # Its copied config must not make a copied prefix appear self-contained.
    for library in (prefix / "lib").glob("libhpp-fcl.so*"):
        shutil.copyfile(library, copied / "lib" / library.name)
    text = run(["cmake", "-S", str(PROBE), "-B", str(output / "copied-config-build"),
                f"-DWOLF_PLANNER_MPC_NUMERICAL_PREFIX={copied}"],
               output / "copied-config.log", expected=1)
    assert "pinocchio::pinocchio IMPORTED_LOCATION_RELEASE resolves outside" in text, text
    print("PASS: copied config with an external imported library is rejected", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--numerical-prefix", type=Path, required=True)
    parser.add_argument("--output", type=Path, help="New directory for preserved build and test logs")
    args = parser.parse_args()
    prefix = args.numerical_prefix.resolve(strict=True)
    temporary = None
    if args.output is None:
        temporary = tempfile.TemporaryDirectory(prefix="wolf-runtime-environment-")
        output = Path(temporary.name)
    else:
        output = args.output.resolve()
        output.mkdir(parents=True, exist_ok=False)
    try:
        for merged in (False, True):
            check_layout(prefix, output, merged)
        check_mismatched_configuration(prefix, output)
        check_stale_imported_library(prefix, output)
    finally:
        if temporary:
            temporary.cleanup()


if __name__ == "__main__":
    main()
