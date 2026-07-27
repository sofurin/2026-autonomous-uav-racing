#!/usr/bin/env bash
set -euo pipefail

action="${1:-}"
container_name="${XRCE_CONTAINER_NAME:-ros2_humble_main}"
udp_port="${PX4_XRCE_UDP_PORT:-8888}"
ros_environment_file="${XRCE_ROS_ENVIRONMENT_FILE:-/etc/racing/racing-ros-environment.sh}"

if [[ ! "$container_name" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]]; then
  printf 'XRCE_CONTAINER_NAME is invalid: %s\n' "$container_name" >&2
  exit 2
fi

if [[ ! "$udp_port" =~ ^[0-9]+$ ]] ||
  ((udp_port < 1 || udp_port > 65535)); then
  printf 'PX4_XRCE_UDP_PORT must be between 1 and 65535: %s\n' \
    "$udp_port" >&2
  exit 2
fi

case "$action" in
  prepare)
    if ! docker inspect "$container_name" >/dev/null 2>&1; then
      printf 'ROS 2 container does not exist: %s\n' "$container_name" >&2
      exit 3
    fi
    docker start "$container_name" >/dev/null
    if [[ ! -r "$ros_environment_file" ]]; then
      printf 'ROS environment file is not readable: %s\n' \
        "$ros_environment_file" >&2
      exit 4
    fi
    docker cp \
      "$ros_environment_file" \
      "$container_name:/etc/profile.d/racing-ros-environment.sh"
    docker exec "$container_name" sh -c \
      'pkill -x MicroXRCEAgent || true'
    ;;
  run)
    exec docker exec "$container_name" \
      MicroXRCEAgent udp4 -p "$udp_port"
    ;;
  stop)
    if docker inspect "$container_name" >/dev/null 2>&1; then
      docker exec "$container_name" sh -c \
        'pkill -x MicroXRCEAgent || true'
    fi
    ;;
  *)
    printf 'Usage: %s {prepare|run|stop}\n' "$0" >&2
    exit 2
    ;;
esac
