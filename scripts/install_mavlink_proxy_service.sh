#!/usr/bin/env bash
set -euo pipefail

enable_now=false
case "${1:-}" in
  "") ;;
  --enable-now) enable_now=true ;;
  -h|--help)
    printf '%s\n' 'Usage: install_mavlink_proxy_service.sh [--enable-now]'
    exit 0
    ;;
  *)
    printf 'Unknown argument: %s\n' "$1" >&2
    exit 2
    ;;
esac

if ((EUID != 0)); then
  printf 'Run this installer as root.\n' >&2
  exit 2
fi

repository_root="$(
  cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
  pwd
)"

install -m 0755 \
  "$repository_root/scripts/mavlink_udp_proxy.py" \
  /usr/local/sbin/racing-mavlink-proxy
install -m 0644 \
  "$repository_root/systemd/racing-mavlink-proxy.service" \
  /etc/systemd/system/racing-mavlink-proxy.service

if [[ ! -e /etc/default/racing-mavlink-proxy ]]; then
  install -m 0644 \
    "$repository_root/systemd/racing-mavlink-proxy.default" \
    /etc/default/racing-mavlink-proxy
fi

systemctl daemon-reload
if [[ "$enable_now" == true ]]; then
  (
    set -a
    # The systemd EnvironmentFile contains trusted root-owned assignments.
    # shellcheck disable=SC1091
    source /etc/default/racing-mavlink-proxy
    set +a
    /usr/local/sbin/racing-mavlink-proxy --check-config
  )
  systemctl enable --now racing-mavlink-proxy.service
  systemctl --no-pager --full status racing-mavlink-proxy.service
else
  systemctl disable --now racing-mavlink-proxy.service
  printf '%s\n' \
    'Installed but left disabled. Review /etc/default/racing-mavlink-proxy,' \
    'then rerun with --enable-now after a propeller-off network test.'
fi
