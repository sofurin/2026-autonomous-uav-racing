#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
image="${UAV_CALIBRATION_IMAGE:-uav-calibration:kalibr-1f602274-allan-1d54b602}"
source_dir="${repo_root}/docker/calibration/.sources"
kalibr_ref="1f60227442d25e36365ef5f72cd80b9666d73467"
allan_ref="1d54b602ee7f2ba0427865d63afe4945d913ed24"

fetch_verified() {
  local url="$1"
  local destination="$2"
  local expected_sha256="$3"
  local temporary="${destination}.partial"

  if [[ -f "${destination}" ]] \
    && echo "${expected_sha256}  ${destination}" | sha256sum --check --status
  then
    return
  fi
  rm -f "${temporary}"
  curl --fail --location \
    --retry 8 --retry-all-errors --retry-delay 3 \
    --output "${temporary}" "${url}"
  echo "${expected_sha256}  ${temporary}" | sha256sum --check --status
  mv "${temporary}" "${destination}"
}

mkdir -p "${source_dir}"
fetch_verified \
  "https://codeload.github.com/ethz-asl/kalibr/tar.gz/${kalibr_ref}" \
  "${source_dir}/kalibr.tar.gz" \
  "72c02e46817a5da232b3dd3c77550590625c6f8691e8046a36e3f3958947ac61"
fetch_verified \
  "https://codeload.github.com/ori-drs/allan_variance_ros/tar.gz/${allan_ref}" \
  "${source_dir}/allan_variance_ros.tar.gz" \
  "a2e221aeb2b76612b33da135867352c07780e652e4e1fefbea21d455f513ab17"

docker build \
  --file "${repo_root}/docker/calibration/Dockerfile" \
  --tag "${image}" \
  "${repo_root}"

echo "Built ${image}"
