#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
venv_dir="${UAV_CALIBRATION_VENV:-${XDG_CACHE_HOME:-$HOME/.cache}/uav-calibration/venv}"

if [[ ! -x "${venv_dir}/bin/python" ]]; then
  if ! python3 -m venv "${venv_dir}"; then
    echo "Failed to create Python venv. Install python3-venv and retry." >&2
    exit 2
  fi
fi

"${venv_dir}/bin/python" -m pip install --disable-pip-version-check \
  --requirement "${script_dir}/requirements.txt"

echo "${venv_dir}"
