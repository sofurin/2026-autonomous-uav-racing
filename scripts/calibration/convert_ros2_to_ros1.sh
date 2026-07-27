#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "Usage: $0 {allan|stereo|imu-camera} ROS2_BAG_DIR ROS1_BAG_FILE" >&2
}

if (( $# != 3 )); then
  usage
  exit 2
fi

profile="$1"
source_bag="$(realpath "$2")"
destination_parent="$(realpath -m "$(dirname "$3")")"
destination_bag="${destination_parent}/$(basename "$3")"
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

case "${profile}" in
  allan)
    topics=(/vio/imu)
    ;;
  stereo)
    topics=(
      /camera/camera/infra1/image_rect_raw
      /camera/camera/infra2/image_rect_raw
    )
    ;;
  imu-camera)
    topics=(
      /vio/imu
      /camera/camera/infra1/image_rect_raw
      /camera/camera/infra2/image_rect_raw
    )
    ;;
  *)
    usage
    exit 2
    ;;
esac

if [[ ! -f "${source_bag}/metadata.yaml" ]]; then
  echo "Not a ROS2 bag directory: ${source_bag}" >&2
  exit 2
fi
if [[ -e "${destination_bag}" ]]; then
  echo "Destination already exists; refusing to overwrite: ${destination_bag}" >&2
  exit 2
fi

set +e
python3 "${script_dir}/bag_quality.py" "${profile}" "${source_bag}"
quality_status=$?
set -e
if (( quality_status == 2 )); then
  echo "Bag is structurally invalid for profile ${profile}; conversion aborted." >&2
  exit 3
elif (( quality_status == 1 )); then
  echo "Warning: bag is valid but below the recommended calibration duration/rate." >&2
fi

mkdir -p "${destination_parent}"
venv_dir="$("${script_dir}/setup_bag_tools.sh" | tail -n 1)"

convert_args=(
  "${source_bag}"
  --dst "${destination_bag}"
)
for topic in "${topics[@]}"; do
  convert_args+=(--include-topic "${topic}")
done

"${venv_dir}/bin/rosbags-convert" "${convert_args[@]}"
test -s "${destination_bag}" || {
  echo "Conversion did not produce a non-empty ROS1 bag." >&2
  exit 4
}

echo "Converted ${profile} bag: ${destination_bag}"
