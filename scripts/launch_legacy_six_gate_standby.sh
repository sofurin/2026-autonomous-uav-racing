#!/usr/bin/env bash
# Source the pinned device runtime/controller/shadow overlays before this script.
# New parameters are inherited through gate_alignment -> hardware -> offboard.
# Starts the stack in standby only; no mission-start service or arm command.
set -euo pipefail
# Reject an old overlay that would silently ignore the 3+3 parameter and fly
# six gates in a straight line. --show-args does not execute launch processes.
controller_arguments="$(ros2 launch racing_px4_control offboard_mission.launch.py --show-args)"
if [[ "$controller_arguments" != *enable_three_plus_three* ||
      "$controller_arguments" != *row_gate_extra_clearance_m* ]]; then
  printf 'Load the verified turn-first six-gate controller overlay before starting.\n' >&2
  exit 2
fi
launch_arguments=()
inspection_arguments=()
for argument in "$@"; do
  case "$argument" in
    --check-only|--show-args) inspection_arguments=(--show-args) ;;
    *) launch_arguments+=("$argument") ;;
  esac
done
# ROS CLI options must come after the complete name:=value argument list.
# Explicit inspection works even through exec (unlike shell-function stubs).
exec ros2 launch racing_bringup gate_alignment.launch.py \
  "${launch_arguments[@]}" \
  enable_three_plus_three:=true gate_count:=6 \
  enable_gate_crossing:=true enable_circle_detection:=true hold_takeoff_yaw:=true \
  enable_continuous_gate_trajectory:=false \
  gate_search_full_rotation:=false gate_search_yaw_amplitude_rad:=0.0 \
  post_gate_local_search_amplitude_rad:=0.0 \
  use_landing_target:=false record_bag:=true \
  auto_start:=false allow_arming_command:=false \
  "${inspection_arguments[@]}"
