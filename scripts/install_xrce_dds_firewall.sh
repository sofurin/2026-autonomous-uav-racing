#!/usr/bin/env bash
set -euo pipefail

action="${1:-install}"

if [[ -r /etc/default/racing-xrce-agent ]]; then
  # This root-owned file is the shared site configuration for the service.
  # shellcheck disable=SC1091
  source /etc/default/racing-xrce-agent
fi

interface="${DDS_INTERFACE:-enp86s0}"
local_address="${DDS_LOCAL_ADDRESS:-10.41.10.1}"
multicast_address="${DDS_MULTICAST_ADDRESS:-239.255.0.1}"
port_range="${DDS_PORT_RANGE:-7400:7500}"
comment="ROS 2 DDS self multicast"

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

if [[ ! "$interface" =~ ^[A-Za-z0-9][A-Za-z0-9_.:-]*$ ]]; then
  printf 'DDS_INTERFACE is invalid: %s\n' "$interface" >&2
  exit 2
fi

if ! is_ipv4 "$local_address"; then
  printf 'DDS_LOCAL_ADDRESS is invalid: %s\n' "$local_address" >&2
  exit 2
fi

if ! is_ipv4 "$multicast_address" ||
  [[ ! "$multicast_address" =~ ^23[4-9]\. ]]; then
  printf 'DDS_MULTICAST_ADDRESS is invalid: %s\n' \
    "$multicast_address" >&2
  exit 2
fi

if [[ ! "$port_range" =~ ^([0-9]+):([0-9]+)$ ]] ||
  ((10#${BASH_REMATCH[1]} < 1)) ||
  ((10#${BASH_REMATCH[2]} > 65535)) ||
  ((10#${BASH_REMATCH[1]} > 10#${BASH_REMATCH[2]})); then
  printf 'DDS_PORT_RANGE is invalid: %s\n' "$port_range" >&2
  exit 2
fi

print_rule() {
  printf "ufw allow in on %s proto udp from %s to %s port %s comment '%s'\n" \
    "$interface" \
    "$local_address" \
    "$multicast_address" \
    "$port_range" \
    "$comment"
}

case "$action" in
  print)
    print_rule
    ;;
  install)
    if ((EUID != 0)); then
      printf 'Run this installer as root.\n' >&2
      exit 3
    fi
    if ! command -v ufw >/dev/null 2>&1; then
      printf 'ufw is not installed.\n' >&2
      exit 4
    fi
    ufw allow in on "$interface" proto udp \
      from "$local_address" to "$multicast_address" \
      port "$port_range" comment "$comment"
    ;;
  *)
    printf 'Usage: %s {print|install}\n' "$0" >&2
    exit 2
    ;;
esac
