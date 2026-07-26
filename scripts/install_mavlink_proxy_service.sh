#!/usr/bin/env bash
set -euo pipefail

if ((EUID != 0)); then
  printf 'Run this installer as root.\n' >&2
  exit 2
fi

repository_root="$(
  cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
  pwd
)"

install -m 0755 \
  "$repository_root/scripts/racing_mavlink_proxy_service.sh" \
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
systemctl enable --now racing-mavlink-proxy.service
systemctl --no-pager --full status racing-mavlink-proxy.service
