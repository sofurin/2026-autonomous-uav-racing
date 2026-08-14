#!/usr/bin/env bash
set -euo pipefail

run_tests=false
stage_root="${UAV_BUILD_STAGE:-}"

usage() {
  cat <<'EOF'
Usage: scripts/build_workspace.sh [--test] [--stage PATH]

Build the NUC-authoritative uav_*, OpenVINS and vendored PX4 ROS 2 dependency
closure from the repository's src/ directory. Every invocation uses an empty
isolated build/install/log stage unless --stage or UAV_BUILD_STAGE is supplied.
EOF
}

while (($# > 0)); do
  case "$1" in
    --test)
      run_tests=true
      shift
      ;;
    --stage)
      (($# >= 2)) || {
        printf '%s\n' '--stage requires a path' >&2
        exit 2
      }
      stage_root="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      printf 'Unknown argument: %s\n' "$1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repository_root="$(cd -- "$script_dir/.." && pwd)"
source_root="${ROS2_SOURCE_ROOT:-$repository_root/src}"
source_root="$(realpath -m -- "$source_root")"
ros_setup="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

package_selection=(--packages-up-to uav_bringup)
project_test_packages=(uav_perception uav_controller)
expected_packages=(
  px4_msgs
  px4_ros2_cpp
  ov_core
  ov_init
  ov_msckf
  uav_perception
  uav_controller
  uav_bringup
)

[[ -f "$ros_setup" ]] || {
  printf 'Required ROS underlay does not exist: %s\n' "$ros_setup" >&2
  exit 2
}
[[ -d "$source_root" ]] || {
  printf 'ROS 2 source directory does not exist: %s\n' "$source_root" >&2
  exit 2
}

if [[ -z "$stage_root" ]]; then
  temporary_parent="${TMPDIR:-/tmp}/uav-racing-builds"
  mkdir -p -- "$temporary_parent"
  stage_root="$(mktemp -d --tmpdir="$temporary_parent" nuc.XXXXXXXX)"
else
  stage_root="$(realpath -m -- "$stage_root")"
  case "$stage_root/" in
    "$source_root/"*)
      printf 'Build stage must not be inside the source tree: %s\n' "$stage_root" >&2
      exit 2
      ;;
  esac
  if [[ -d "$stage_root" ]] &&
    find "$stage_root" -mindepth 1 -print -quit | grep -q .; then
    printf 'Build stage is not empty: %s\n' "$stage_root" >&2
    exit 2
  fi
  mkdir -p -- "$stage_root"
fi

python3 "$repository_root/scripts/verify_nuc_baseline.py" \
  --root "$repository_root" \
  --manifest \
    "$repository_root/nuc_baseline/20260814/metadata/flight-baseline.sha256" \
  --allow-unexpected

# A caller may already have sourced the legacy NUC install. Remove every common
# overlay variable before sourcing the sole allowed build underlay.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
unset LD_LIBRARY_PATH PKG_CONFIG_PATH PYTHONPATH ROS_PACKAGE_PATH
set +u
source "$ros_setup"
set -u

export CMAKE_BUILD_PARALLEL_LEVEL="${UAV_BUILD_JOBS:-1}"
export MAKEFLAGS="-j${UAV_BUILD_JOBS:-1} -l${UAV_BUILD_JOBS:-1}"
export CTEST_PARALLEL_LEVEL="${UAV_BUILD_JOBS:-1}"

# `colcon test` discovers packages from the current directory. Anchor every
# invocation to this checkout so callers cannot expose sibling workspaces or
# /proc/*/cwd links merely by launching the helper from another directory.
cd -- "$repository_root"

mkdir -p -- "$stage_root/build" "$stage_root/install" "$stage_root/log"
colcon --log-base "$stage_root/log" build \
  --executor sequential \
  --base-paths "$source_root" \
  --build-base "$stage_root/build" \
  --install-base "$stage_root/install" \
  "${package_selection[@]}" \
  --cmake-args -DBUILD_TESTING=OFF

[[ -f "$stage_root/install/setup.bash" ]] || {
  printf 'Build did not create an install setup: %s\n' \
    "$stage_root/install/setup.bash" >&2
  exit 1
}

set +u
source "$stage_root/install/setup.bash"
set -u
for package in "${expected_packages[@]}"; do
  package_prefix="$(ros2 pkg prefix "$package")"
  case "$package_prefix/" in
    "$stage_root/install/"*) ;;
    *)
      printf 'Package %s resolved outside the isolated install: %s\n' \
        "$package" "$package_prefix" >&2
      exit 1
      ;;
  esac
done

if find "$stage_root/install" -type f -name gate_crossing_flight_node \
  -print -quit | grep -q .; then
  printf '%s\n' \
    'Stale gate_crossing_flight_node appeared without matching active source.' >&2
  exit 1
fi

if [[ "$run_tests" == true ]]; then
  # Keep exact upstream dependencies byte-identical and offline. Their test
  # suites include FMU/SITL integration cases and upstream-specific linters;
  # the deployment gate owns only the two project packages changed here.
  colcon --log-base "$stage_root/log" build \
    --executor sequential \
    --base-paths "$source_root" \
    --build-base "$stage_root/build" \
    --install-base "$stage_root/install" \
    --packages-select "${project_test_packages[@]}" \
    --cmake-args -DBUILD_TESTING=ON

  set +u
  source "$stage_root/install/setup.bash"
  set -u

  colcon --log-base "$stage_root/log" test \
    --executor sequential \
    --build-base "$stage_root/build" \
    --install-base "$stage_root/install" \
    --packages-select "${project_test_packages[@]}" \
    --event-handlers console_cohesion+
  for package in "${project_test_packages[@]}"; do
    colcon test-result \
      --test-result-base "$stage_root/build/$package" \
      --verbose
  done
fi

printf 'Source root: %s\n' "$source_root"
printf 'Isolated install: %s/install/setup.bash\n' "$stage_root"
