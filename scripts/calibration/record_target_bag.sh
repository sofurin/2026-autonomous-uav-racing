#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "Usage: $0 {stereo|imu-camera} [DURATION_SECONDS] [OUTPUT_ROOT]" >&2
}

if (( $# < 1 || $# > 3 )); then
  usage
  exit 2
fi

profile="$1"
duration_seconds="${2:-120}"
output_root="${3:-${VIO_BAG_ROOT:-$PWD/bags}}"

if [[ -z "${ROS_DOMAIN_ID:-}" ]]; then
  export ROS_DOMAIN_ID=0
fi

if ! [[ "${duration_seconds}" =~ ^[0-9]+$ ]] \
  || (( duration_seconds < 30 || duration_seconds > 600 )); then
  echo "Duration must be an integer between 30 and 600 seconds." >&2
  exit 2
fi

image_topics=(
  /camera/realsense2_camera/infra1/image_rect_raw
  /camera/realsense2_camera/infra2/image_rect_raw
)
case "${profile}" in
  stereo)
    topics=("${image_topics[@]}")
    ;;
  imu-camera)
    if [[ "${CALIBRATION_ESC_POWER_CONFIRMED_OFF:-no}" != "yes" ]]; then
      echo "Set CALIBRATION_ESC_POWER_CONFIRMED_OFF=yes only after ESC/main battery power is physically disconnected." >&2
      exit 3
    fi
    topics=(/px4/imu "${image_topics[@]}")
    ;;
  *)
    usage
    exit 2
    ;;
esac

status="$(
  timeout 5s ros2 topic echo --once /fmu/out/vehicle_status_v1 2>/dev/null || true
)"
if ! grep -q "^arming_state: 1$" <<<"${status}"; then
  echo "PX4 is not confirmed disarmed; refusing to record." >&2
  exit 3
fi

available_topics="$(timeout 10s ros2 topic list)"
for topic in "${topics[@]}"; do
  if ! grep -Fxq "${topic}" <<<"${available_topics}"; then
    echo "Required topic is unavailable: ${topic}" >&2
    exit 4
  fi
done

mkdir -p "${output_root}"
output_path="${output_root}/${profile}-$(date +%Y%m%d-%H%M%S)"
echo "Recording ${profile} calibration data for ${duration_seconds}s."
timeout --signal=INT --kill-after=60s "${duration_seconds}s" \
  ros2 bag record --output "${output_path}" "${topics[@]}" </dev/null || {
    status=$?
    (( status == 124 || status == 130 )) || exit "${status}"
  }
test -f "${output_path}/metadata.yaml"
echo "Recording complete: ${output_path}"
