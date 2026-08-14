#!/usr/bin/env bash
set -euo pipefail

profile=nuc
run_tests=false
stage_root="${UAV_BUILD_STAGE:-}"

usage() {
  cat <<'EOF'
Usage: scripts/build_workspace.sh [--test] [--profile nuc|donor] [--stage PATH]

The default NUC profile builds only the NUC-authoritative uav_*, OpenVINS and
vendored PX4 ROS 2 dependency closure. Every invocation uses an empty isolated
build/install/log stage unless --stage or UAV_BUILD_STAGE is supplied.
EOF
}

while (($# > 0)); do
  case "$1" in
    --test)
      run_tests=true
      shift
      ;;
    --profile)
      (($# >= 2)) || {
        printf '%s\n' '--profile requires a value' >&2
        exit 2
      }
      profile="$2"
      shift 2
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
workspace="${ROS2_WORKSPACE:-$repository_root/ros2_ws}"
ros_setup="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

case "$profile" in
  nuc)
    package_selection=(--packages-up-to uav_bringup)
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
    ;;
  donor)
    package_selection=(--packages-up-to racing_bringup racing_simulation)
    expected_packages=(racing_bringup racing_simulation)
    ;;
  *)
    printf 'Unknown build profile: %s\n' "$profile" >&2
    exit 2
    ;;
esac

[[ -f "$ros_setup" ]] || {
  printf 'Required ROS underlay does not exist: %s\n' "$ros_setup" >&2
  exit 2
}
[[ -d "$workspace/src" ]] || {
  printf 'ROS 2 workspace source directory does not exist: %s/src\n' "$workspace" >&2
  exit 2
}

if [[ -z "$stage_root" ]]; then
  temporary_parent="${TMPDIR:-/tmp}/uav-racing-builds"
  mkdir -p -- "$temporary_parent"
  stage_root="$(mktemp -d --tmpdir="$temporary_parent" "$profile.XXXXXXXX")"
else
  stage_root="$(realpath -m -- "$stage_root")"
  case "$stage_root/" in
    "$workspace/src/"*)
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

if [[ "$profile" == nuc ]]; then
  python3 "$repository_root/scripts/verify_nuc_baseline.py" \
    --root "$repository_root" \
    --manifest \
      "$repository_root/nuc_baseline/20260814/metadata/flight-baseline.sha256" \
    --allow-unexpected
fi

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
cmake_testing=OFF
if [[ "$run_tests" == true ]]; then
  cmake_testing=ON
fi

mkdir -p -- "$stage_root/build" "$stage_root/install" "$stage_root/log"
colcon --log-base "$stage_root/log" build \
  --executor sequential \
  --base-paths "$workspace/src" \
  --build-base "$stage_root/build" \
  --install-base "$stage_root/install" \
  --symlink-install \
  "${package_selection[@]}" \
  --cmake-args "-DBUILD_TESTING=$cmake_testing"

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

if [[ "$profile" == nuc ]] &&
  find "$stage_root/install" -type f -name gate_crossing_flight_node \
    -print -quit | grep -q .; then
  printf '%s\n' \
    'Stale gate_crossing_flight_node appeared without matching active source.' >&2
  exit 1
fi

if [[ "$run_tests" == true ]]; then
  colcon --log-base "$stage_root/log" test \
    --executor sequential \
    --build-base "$stage_root/build" \
    --install-base "$stage_root/install" \
    "${package_selection[@]}" \
    --event-handlers console_cohesion+
  colcon test-result \
    --test-result-base "$stage_root/build" \
    --verbose
fi

printf 'Build profile: %s\n' "$profile"
printf 'Isolated install: %s/install/setup.bash\n' "$stage_root"
