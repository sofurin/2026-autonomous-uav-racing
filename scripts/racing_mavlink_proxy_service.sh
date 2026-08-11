#!/usr/bin/env bash
set -euo pipefail

gcs_port="${MAVLINK_GCS_PORT:-14550}"
px4_address="${PX4_MAVLINK_ADDRESS:-10.41.10.2}"
px4_port="${PX4_MAVLINK_PORT:-14550}"

validate_port() {
  local name="$1"
  local value="$2"
  if [[ ! "$value" =~ ^[0-9]+$ ]] ||
    ((value < 1 || value > 65535)); then
    printf '%s must be between 1 and 65535: %s\n' \
      "$name" "$value" >&2
    exit 2
  fi
}

validate_port MAVLINK_GCS_PORT "$gcs_port"
validate_port PX4_MAVLINK_PORT "$px4_port"

if [[ ! "$px4_address" =~ ^[A-Za-z0-9.-]+$ ]]; then
  printf 'PX4_MAVLINK_ADDRESS is invalid: %s\n' "$px4_address" >&2
  exit 2
fi

if ! command -v socat >/dev/null 2>&1; then
  printf 'socat is required for the MAVLink UDP proxy.\n' >&2
  exit 3
fi

exec socat -d -d \
  "UDP4-LISTEN:${gcs_port},reuseaddr,fork" \
  "UDP4:${px4_address}:${px4_port}"
