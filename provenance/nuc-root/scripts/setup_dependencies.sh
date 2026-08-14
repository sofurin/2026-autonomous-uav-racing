#!/usr/bin/env bash
set -euo pipefail

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
openvins_dir="${workspace_dir}/src/open_vins"

git -C "${workspace_dir}" submodule update --init --recursive

if git -C "${openvins_dir}" apply --check "${workspace_dir}/patches/open_vins.patch"; then
  git -C "${openvins_dir}" apply "${workspace_dir}/patches/open_vins.patch"
elif ! git -C "${openvins_dir}" apply --reverse --check "${workspace_dir}/patches/open_vins.patch"; then
  echo "OpenVINS patch does not apply cleanly; inspect the submodule state." >&2
  exit 1
fi

install -d "${openvins_dir}/config/d435"
install -m 0644 "${workspace_dir}"/config/openvins/d435/*.yaml \
  "${openvins_dir}/config/d435/"

echo "Dependencies are ready."
