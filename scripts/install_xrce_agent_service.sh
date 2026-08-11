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
install -m 0755 \
  "$repository_root/scripts/install_xrce_dds_firewall.sh" \
  /usr/local/sbin/racing-xrce-dds-firewall
install -m 0755 \
  "$repository_root/scripts/check_xrce_agent_health.sh" \
  /usr/local/bin/racing-xrce-health
install -d -m 0755 /etc/racing
install -m 0644 \
  "$repository_root/systemd/racing-ros-environment.sh" \
  /etc/racing/racing-ros-environment.sh
install -m 0644 \
  "$repository_root/systemd/racing-xrce-agent.service" \
  /etc/systemd/system/racing-xrce-agent.service

if [[ ! -e /etc/default/racing-xrce-agent ]]; then
  install -m 0644 \
    "$repository_root/systemd/racing-xrce-agent.default" \
    /etc/default/racing-xrce-agent
fi

# shellcheck disable=SC1091
source /etc/default/racing-xrce-agent
if [[ "${XRCE_CONFIGURE_UFW:-1}" == 1 ]]; then
  /usr/local/sbin/racing-xrce-dds-firewall install
elif [[ "${XRCE_CONFIGURE_UFW:-1}" != 0 ]]; then
  printf 'XRCE_CONFIGURE_UFW must be 0 or 1.\n' >&2
  exit 2
fi

systemctl daemon-reload
systemctl enable --now racing-xrce-agent.service
systemctl --no-pager --full status racing-xrce-agent.service
