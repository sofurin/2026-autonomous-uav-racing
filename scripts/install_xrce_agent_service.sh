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
  "$repository_root/scripts/racing_xrce_agent_service.sh" \
  /usr/local/sbin/racing-xrce-agent
install -m 0644 \
  "$repository_root/systemd/racing-xrce-agent.service" \
  /etc/systemd/system/racing-xrce-agent.service

if [[ ! -e /etc/default/racing-xrce-agent ]]; then
  install -m 0644 \
    "$repository_root/systemd/racing-xrce-agent.default" \
    /etc/default/racing-xrce-agent
fi

systemctl daemon-reload
systemctl enable --now racing-xrce-agent.service
systemctl --no-pager --full status racing-xrce-agent.service
