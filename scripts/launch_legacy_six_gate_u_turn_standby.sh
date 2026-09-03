#!/usr/bin/env bash
# Load the newly built control overlay first. No mission start or arming here.
# Gate 4 is on takeoff-body RIGHT; use the direction-corrected build, not cb8cedc.
set -euo pipefail
arguments="$(ros2 launch racing_px4_control offboard_mission.launch.py --show-args)"
if [[ "$arguments" != *enable_compact_u_turn* ]]; then
  printf 'Load the compact U-turn controller overlay before launching.\n' >&2
  exit 2
fi
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$script_dir/launch_legacy_six_gate_standby.sh" \
  enable_compact_u_turn:=true row_shift_right_m:=2.5 \
  row_u_turn_standoff_m:=1.2 row_u_turn_bulge_m:=0.45 \
  row_u_turn_max_forward_m:=1.6 row_u_turn_speed_m_s:=0.65 \
  row_u_turn_acceleration_m_s2:=0.60 row_turn_yaw_rate_rad_s:=0.60 \
  row_cross_max_speed_m_s:=0.90 row_cross_max_acceleration_m_s2:=0.60 "$@"
