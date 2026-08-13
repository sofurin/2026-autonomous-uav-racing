#!/usr/bin/env bash
set -euo pipefail

duration_seconds="${1:-10800}"
output_root="${VIO_BAG_ROOT:-$PWD/bags}"
timestamp="$(date +%Y%m%d-%H%M%S)"
output_path="${output_root}/allan-imu-${timestamp}"

if ! [[ "${duration_seconds}" =~ ^[0-9]+$ ]] || (( duration_seconds < 60 )); then
  echo "Duration must be an integer of at least 60 seconds." >&2
  exit 2
fi

command -v ros2 >/dev/null || {
  echo "ros2 is not available in this shell." >&2
  exit 2
}
command -v timeout >/dev/null || {
  echo "timeout is not available in this shell." >&2
  exit 2
}

status="$(
  timeout 5s ros2 topic echo --once /fmu/out/vehicle_status_v1 2>/dev/null || true
)"
if ! grep -q "^arming_state: 1$" <<<"${status}"; then
  echo "Refusing to record: PX4 is not confirmed disarmed (arming_state: 1)." >&2
  exit 3
fi

if ! ros2 topic list | grep -Fxq '/px4/imu'; then
  echo "Required topic /px4/imu is not available." >&2
  exit 3
fi

mkdir -p "${output_root}"
echo "Recording stationary IMU only for ${duration_seconds}s to ${output_path}"
echo "Keep the aircraft completely still and do not arm it."

set +e
timeout --signal=INT --kill-after=15s "${duration_seconds}s" \
  ros2 bag record --output "${output_path}" /px4/imu
record_status=$?
set -e

if (( record_status != 0 && record_status != 124 )); then
  echo "ros2 bag record failed with exit code ${record_status}." >&2
  exit "${record_status}"
fi

test -f "${output_path}/metadata.yaml" || {
  echo "Recording ended without metadata.yaml." >&2
  exit 4
}

echo "Recording complete: ${output_path}"
ros2 bag info "${output_path}"
