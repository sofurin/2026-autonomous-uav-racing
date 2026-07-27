#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
image="${UAV_CALIBRATION_IMAGE:-uav-calibration:kalibr-1f602274-allan-1d54b602}"

docker build \
  --file "${repo_root}/docker/calibration/Dockerfile" \
  --tag "${image}" \
  "${repo_root}"

echo "Built ${image}"
