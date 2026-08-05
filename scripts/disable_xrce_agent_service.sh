#!/usr/bin/env bash
set -euo pipefail

if ((EUID != 0)); then
  printf 'Run this migration as root.\n' >&2
  exit 2
fi

container_name="${XRCE_CONTAINER_NAME:-ros2_humble_main}"
if [[ ! "$container_name" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]]; then
  printf 'XRCE_CONTAINER_NAME is invalid: %s\n' "$container_name" >&2
  exit 2
fi

systemctl disable --now racing-xrce-agent.service
systemctl reset-failed racing-xrce-agent.service || true

if docker inspect "$container_name" >/dev/null 2>&1; then
  docker exec "$container_name" sh -c 'pkill -x MicroXRCEAgent || true'
fi

if systemctl is-enabled --quiet racing-xrce-agent.service; then
  printf 'Legacy XRCE Agent service is still enabled.\n' >&2
  exit 3
fi

if systemctl is-active --quiet racing-xrce-agent.service; then
  printf 'Legacy XRCE Agent service is still active.\n' >&2
  exit 4
fi

printf 'Legacy XRCE Agent boot service is disabled and stopped.\n'
printf 'Start DDS through racing_bringup/low_hover.launch.py.\n'
