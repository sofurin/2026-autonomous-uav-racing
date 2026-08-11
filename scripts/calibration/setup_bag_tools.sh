#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
venv_dir="${UAV_CALIBRATION_VENV:-${XDG_CACHE_HOME:-$HOME/.cache}/uav-calibration/venv}"

if [[ ! -x "${venv_dir}/bin/python" ]] \
  || ! "${venv_dir}/bin/python" -m pip --version >/dev/null 2>&1; then
  if ! python3 -m venv "${venv_dir}"; then
    if ! python3 -m pip --version >/dev/null 2>&1; then
      echo "Failed to create a venv: install python3-venv or run inside the ROS2 container." >&2
      exit 2
    fi
    echo "python3-venv is unavailable; bootstrapping pinned virtualenv." >&2
    python3 -m pip install --user --disable-pip-version-check \
      virtualenv==21.7.0
    python3 -m virtualenv "${venv_dir}"
  fi
fi

"${venv_dir}/bin/python" -m pip install --disable-pip-version-check \
  --requirement "${script_dir}/requirements.txt"

echo "${venv_dir}"
