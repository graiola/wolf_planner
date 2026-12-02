#!/usr/bin/env bash
# Build the supported robotics pair against one existing compiler/system ABI.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: install_numerical_dependencies.sh --prefix PATH [--build-root PATH]
       [--jobs N] [--fetch]

Build HPP-FCL 2.4.4 and Pinocchio 2.7.0 from pinned source. No sudo, apt or pip
operations are performed. Source the same ROS 2/system environment used by the
controller build. Required system development packages: Eigen3, Boost chrono/
serialization/filesystem, Assimp, URDFDOM and URDFDOM headers. OctoMap is optional.
An existing source checkout must be clean and at the exact pinned revision.
Downloads and submodule initialization require --fetch; offline builds reuse
<build-root>/sources/{hpp-fcl,pinocchio} with initialized pinned cmake submodules.
Optional robot-example assets and Qhull source are not downloaded or built.
HPIPM/BLASFEO are separately built by wolf_planner_mpc's explicit fetch option.
EOF
}

fail() { printf '%s\n' "ERROR: $*" >&2; exit 1; }
prefix=""
build_root=""
jobs=2
fetch=false
while (($#)); do
  case "$1" in
    --prefix|--build-root|--jobs)
      (($# >= 2)) || fail "$1 needs a value"
      case "$1" in
        --prefix) prefix=$2 ;;
        --build-root) build_root=$2 ;;
        --jobs) jobs=$2 ;;
      esac
      shift 2 ;;
    --fetch) fetch=true; shift ;;
    -h|--help) usage; exit 0 ;;
    *) fail "Unknown argument: $1" ;;
  esac
done
[[ -n "$prefix" ]] || { usage >&2; exit 2; }
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || fail "--jobs must be a positive integer"
cmake_command=${WOLF_CMAKE:-cmake}
command -v "$cmake_command" >/dev/null || fail "CMake is required"
command -v git >/dev/null || fail "Git is required"
command -v patch >/dev/null || fail "patch is required for recorded compatibility fixes"
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
prefix=$(realpath -m "$prefix")
build_root=$(realpath -m "${build_root:-$prefix/build-numerics}")
mkdir -p "$prefix" "$build_root/sources"

checkout() {
  local name=$1 url=$2 revision=$3 source="$build_root/sources/$1"
  if [[ ! -d "$source/.git" ]]; then
    [[ ! -e "$source" ]] || fail "$source exists but is not a Git checkout"
    "$fetch" || fail "Missing $name source; supply its pinned checkout or use --fetch"
    git clone --filter=blob:none --no-checkout "$url" "$source"
    git -C "$source" checkout --detach "$revision"
  fi
  [[ $(git -C "$source" remote get-url origin) == "$url" ]] || fail "$source has an unexpected origin"
  [[ $(git -C "$source" rev-parse HEAD) == "$revision" ]] || fail "$source is not at $revision"
  [[ -z $(git -C "$source" status --porcelain --untracked-files=normal) ]] || fail "$source contains local changes"
  if "$fetch"; then
    git -C "$source" submodule update --init --recursive -- cmake
  fi
  if git -C "$source" submodule status --recursive -- cmake | cut -c1 | tr -d ' ' | grep -q .; then
    fail "$source has uninitialized or mismatched submodules; initialize the pinned graph with --fetch"
  fi
}

hpp_fcl_revision=1c6f0a1d9c8d47914ab2196845327b3836de4b32
pinocchio_revision=0caf0ca4d07e63834cdc420c703993662c59e01b
checkout hpp-fcl https://github.com/humanoid-path-planner/hpp-fcl.git "$hpp_fcl_revision"
checkout pinocchio https://github.com/stack-of-tasks/pinocchio.git "$pinocchio_revision"

# Preserve verified upstream Git checkouts. Small build compatibility patches
# are applied to separate trees keyed by source revision and patch content.
declare -A source_directories build_directories dependency_patches
prepare_dependency() {
  local name=$1 patch_file=$2 source="$build_root/sources/$1"
  local digest key prepared
  digest=$(sha256sum "$patch_file" | cut -d ' ' -f1)
  key="$(git -C "$source" rev-parse --short=12 HEAD)-$digest"
  prepared="$build_root/prepared/$name-$key"
  if [[ ! -f "$prepared/.wolf-patch-applied" ]]; then
    [[ ! -e "$prepared" ]] || fail "Incomplete prepared source: $prepared; use a clean build root"
    mkdir -p "$prepared"
    tar -C "$source" --exclude=.git --exclude=./models/example-robot-data \
      --exclude=./third-parties/qhull -cf - . | tar -C "$prepared" -xf -
    patch --batch --forward -d "$prepared" -p1 < "$patch_file"
    printf '%s\n' "$digest" > "$prepared/.wolf-patch-applied"
  fi
  source_directories[$name]=$prepared
  build_directories[$name]="$build_root/build/$name-$key"
  dependency_patches[$name]=$patch_file
}
prepare_dependency hpp-fcl "$script_dir/patches/hpp-fcl-2.4-optional-octomap.patch"
prepare_dependency pinocchio "$script_dir/patches/pinocchio-2.7-modern-boost.patch"

build_dependency() {
  local name=$1
  shift
  local source=${source_directories[$name]} build=${build_directories[$name]}
  CMAKE_PREFIX_PATH="$prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}" \
    "$cmake_command" -S "$source" -B "$build" \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$prefix" \
      -DCMAKE_INSTALL_LIBDIR=lib '-DCMAKE_INSTALL_RPATH=$ORIGIN' \
      -DCMAKE_CXX_STANDARD=17 -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
      -DBUILD_SHARED_LIBS=ON -DBUILD_PYTHON_INTERFACE=OFF \
      -DBUILD_TESTING=OFF -DINSTALL_DOCUMENTATION=OFF "$@"
  "$cmake_command" --build "$build" --parallel "$jobs"
  "$cmake_command" --install "$build"
}

build_dependency hpp-fcl -DHPP_FCL_HAS_QHULL=OFF
build_dependency pinocchio -DBUILD_WITH_COLLISION_SUPPORT=ON \
  -DBUILD_WITH_URDF_SUPPORT=ON -DBUILD_BENCHMARK=OFF -DBUILD_UTILS=OFF

receipt="$prefix/share/wolf_planner_mpc/numerical-toolchain"
mkdir -p "$receipt"
printf 'hpp-fcl %s\npinocchio %s\n' "$hpp_fcl_revision" "$pinocchio_revision" > "$receipt/sources.txt"
: > "$receipt/patches.sha256"
for name in hpp-fcl pinocchio; do
  printf '%s cmake %s\n' "$name" "$(git -C "$build_root/sources/$name/cmake" rev-parse HEAD)" >> "$receipt/sources.txt"
  patch_file=${dependency_patches[$name]}
  cp "$patch_file" "$receipt/"
  printf '%s  %s\n' "$(sha256sum "$patch_file" | cut -d ' ' -f1)" "$(basename "$patch_file")" >> "$receipt/patches.sha256"
  cp "${build_directories[$name]}/CMakeCache.txt" "$receipt/$name-CMakeCache.txt"
done
LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
  ldd "$prefix/lib/libhpp-fcl.so" "$prefix/lib/libpinocchio.so" > "$receipt/runtime-libraries.txt"
if grep -q 'not found' "$receipt/runtime-libraries.txt"; then
  cat "$receipt/runtime-libraries.txt" >&2
  fail "A numerical runtime library is missing"
fi
sha256sum "$prefix/lib/libhpp-fcl.so" "$prefix/lib/libpinocchio.so" > "$receipt/libraries.sha256"
{
  printf '# Generated by the Wolf numerical dependency installer.\n'
  printf 'export CMAKE_PREFIX_PATH=%q${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}\n' "$prefix"
  printf 'export LD_LIBRARY_PATH=%q${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}\n' "$prefix/lib"
  printf 'export PKG_CONFIG_PATH=%q${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}\n' "$prefix/lib/pkgconfig"
} > "$prefix/setup.bash"
printf 'Installed coherent numerical pair at %s\n' "$prefix"
printf 'For ROS builds, set WOLF_PLANNER_MPC_NUMERICAL_PREFIX=%s; source the workspace install/setup.bash at runtime.\n' "$prefix"
printf 'Standalone consumers can source %s/setup.bash.\n' "$prefix"
