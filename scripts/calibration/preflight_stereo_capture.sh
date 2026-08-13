#!/usr/bin/env bash
set -eo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f "${repo_root}/ros2_ws/install/setup.bash" ]]; then
  source "${repo_root}/ros2_ws/install/setup.bash"
fi
if [[ -z "${ROS_DOMAIN_ID:-}" ]]; then
  export ROS_DOMAIN_ID=0
fi
set -u

status="$(
  timeout 5s ros2 topic echo --once /fmu/out/vehicle_status_v1 2>/dev/null || true
)"
if ! grep -q "^arming_state: 1$" <<<"${status}"; then
  observed="$(
    grep -E "^arming_state:|^failsafe:" <<<"${status}" || true
  )"
  if [[ -z "${observed}" ]]; then
    observed="no vehicle_status sample received"
  fi
  echo "FAIL: PX4 is not confirmed disarmed (expected arming_state: 1)." >&2
  echo "Observed: ${observed}" >&2
  exit 3
fi

if pgrep -af "ros2 bag record" >/dev/null; then
  echo "FAIL: another ros2 bag recording is already running." >&2
  exit 3
fi

topics=(
  /camera/realsense2_camera/infra1/image_rect_raw
  /camera/realsense2_camera/infra2/image_rect_raw
)
available="$(ros2 topic list)"
for topic in "${topics[@]}"; do
  if ! grep -Fxq "${topic}" <<<"${available}"; then
    echo "FAIL: missing topic ${topic}" >&2
    exit 4
  fi
done

echo "PASS: PX4 is disarmed and both infrared topics are present."
for topic in "${topics[@]}"; do
  echo
  echo "Rate sample: ${topic}"
  timeout 4s ros2 topic hz --window 30 "${topic}" || true
done
echo
echo "No command topic was published. Ready for stereo recording."
