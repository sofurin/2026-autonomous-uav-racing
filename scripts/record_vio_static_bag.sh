#!/usr/bin/env bash
set -euo pipefail

duration_seconds="${1:-300}"
output_root="${2:-${VIO_BAG_ROOT:-$PWD/bags}}"

if [[ ! "$duration_seconds" =~ ^[0-9]+$ ]] \
  || (( duration_seconds < 10 || duration_seconds > 3600 )); then
  echo "Duration must be an integer between 10 and 3600 seconds." >&2
  exit 2
fi

for command_name in ros2 timeout; do
  if ! command -v "$command_name" >/dev/null 2>&1; then
    echo "Required command is missing: $command_name" >&2
    exit 2
  fi
done

status="$(
  timeout 10s ros2 topic echo \
    /fmu/out/vehicle_status_v1 --once 2>/dev/null || true
)"
if ! grep -q "^arming_state: 1$" <<<"$status"; then
  echo "Flight controller is not confirmed disarmed; refusing to record." >&2
  exit 3
fi

topics=(
  /px4/imu
  /camera/realsense2_camera/infra1/image_rect_raw
  /camera/realsense2_camera/infra2/image_rect_raw
  /camera/realsense2_camera/infra1/camera_info
  /camera/realsense2_camera/infra2/camera_info
  /fmu/out/timesync_status
)

available_topics="$(timeout 10s ros2 topic list)"
for topic in "${topics[@]}"; do
  if ! grep -Fxq "$topic" <<<"$available_topics"; then
    echo "Required topic is unavailable: $topic" >&2
    exit 4
  fi
done

mkdir -p "$output_root"
output_path="$output_root/vio-static-$(date +%Y%m%d-%H%M%S)"
echo "Recording ${duration_seconds}s static VIO bag to $output_path"

set +e
timeout --signal=INT --kill-after=15s "${duration_seconds}s" \
  ros2 bag record -o "$output_path" "${topics[@]}"
record_status=$?
set -e

if [[ "$record_status" -ne 0 && "$record_status" -ne 124 \
  && "$record_status" -ne 130 ]]; then
  echo "ros2 bag record failed with status $record_status" >&2
  exit "$record_status"
fi
if [[ ! -f "$output_path/metadata.yaml" ]]; then
  echo "Recording ended without metadata.yaml: $output_path" >&2
  exit 5
fi

echo "Static VIO bag complete: $output_path"
