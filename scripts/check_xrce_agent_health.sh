#!/usr/bin/env bash
set -euo pipefail

if [[ -r /etc/default/racing-xrce-agent ]]; then
  # This root-owned file is the shared site configuration for the service.
  # shellcheck disable=SC1091
  source /etc/default/racing-xrce-agent
fi

service_name="${XRCE_SERVICE_NAME:-racing-xrce-agent.service}"
container_name="${XRCE_CONTAINER_NAME:-ros2_humble_main}"
px4_address="${PX4_ADDRESS:-10.41.10.2}"
health_topic="${XRCE_HEALTH_TOPIC:-/fmu/out/vehicle_status_v1}"
timeout_seconds="${XRCE_HEALTH_TIMEOUT_SEC:-10}"
ros_domain_id="${ROS_DOMAIN_ID:-0}"
rmw_implementation="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

is_ipv4() {
  local address="$1"
  local -a octets
  local octet

  [[ "$address" =~ ^[0-9]+(\.[0-9]+){3}$ ]] || return 1
  IFS=. read -r -a octets <<<"$address"
  for octet in "${octets[@]}"; do
    ((10#$octet <= 255)) || return 1
  done
}

if [[ ! "$service_name" =~ ^[A-Za-z0-9@_.:-]+$ ]] ||
  [[ ! "$container_name" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] ||
  ! is_ipv4 "$px4_address" ||
  [[ ! "$health_topic" =~ ^/[A-Za-z0-9_~/]+$ ]] ||
  [[ ! "$timeout_seconds" =~ ^[0-9]+$ ]] ||
  ((timeout_seconds < 1 || timeout_seconds > 60)) ||
  [[ ! "$ros_domain_id" =~ ^[0-9]+$ ]] ||
  ((ros_domain_id > 232)) ||
  [[ ! "$rmw_implementation" =~ ^rmw_[A-Za-z0-9_]+$ ]]; then
  printf 'Invalid XRCE-DDS health-check configuration.\n' >&2
  exit 2
fi

if ! systemctl is-active --quiet "$service_name"; then
  printf '%s is not active.\n' "$service_name" >&2
  exit 3
fi

if [[ "$(docker inspect -f '{{.State.Running}}' "$container_name")" != true ]]; then
  printf 'ROS 2 container is not running: %s\n' "$container_name" >&2
  exit 4
fi

if ! docker exec "$container_name" pgrep -x MicroXRCEAgent >/dev/null; then
  printf 'MicroXRCEAgent is not running in %s.\n' "$container_name" >&2
  exit 5
fi

if ! ping -c 1 -W 1 "$px4_address" >/dev/null; then
  printf 'PX4 Ethernet endpoint is unreachable: %s\n' "$px4_address" >&2
  exit 6
fi

if ! topics="$(
  docker exec \
    -e "ROS_DOMAIN_ID=$ros_domain_id" \
    -e "RMW_IMPLEMENTATION=$rmw_implementation" \
    "$container_name" \
    timeout "$timeout_seconds" \
    bash -lc \
    'source /opt/ros/humble/setup.bash &&
      ros2 topic list --no-daemon --spin-time 2.0'
)"; then
  printf 'ROS 2 DDS discovery did not complete within %s seconds.\n' \
    "$timeout_seconds" >&2
  exit 7
fi

if ! grep -Fqx "$health_topic" <<<"$topics"; then
  printf 'Required PX4 topic is not visible: %s\n' "$health_topic" >&2
  exit 8
fi

printf 'XRCE-DDS health check passed: %s is visible.\n' "$health_topic"
