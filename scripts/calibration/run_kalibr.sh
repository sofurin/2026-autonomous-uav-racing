#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat >&2 <<'EOF'
Usage:
  run_kalibr.sh stereo DATA_DIR BAG_FILE TARGET_YAML [BAG_FREQ]
  run_kalibr.sh imu-camera DATA_DIR BAG_FILE CAMCHAIN_YAML IMU_YAML TARGET_YAML

All file arguments after DATA_DIR must be paths relative to DATA_DIR.
EOF
}

if (( $# < 1 )); then
  usage
  exit 2
fi

mode="$1"
shift
image="${UAV_CALIBRATION_IMAGE:-uav-calibration:kalibr-1f602274-allan-1d54b602}"

run_container() {
  local data_dir="$1"
  shift
  data_dir="$(realpath "${data_dir}")"
  docker run --rm --network none \
    --volume "${data_dir}:/data:rw" \
    "${image}" "$@"
}

case "${mode}" in
  stereo)
    if (( $# < 3 || $# > 4 )); then
      usage
      exit 2
    fi
    data_dir="$1"
    bag_file="$2"
    target_yaml="$3"
    bag_freq="${4:-10}"
    run_container "${data_dir}" rosrun kalibr kalibr_calibrate_cameras \
      --bag "/data/${bag_file}" \
      --target "/data/${target_yaml}" \
      --models pinhole-radtan pinhole-radtan \
      --topics /camera/realsense2_camera/infra1/image_rect_raw \
        /camera/realsense2_camera/infra2/image_rect_raw \
      --bag-freq "${bag_freq}" \
      --dont-show-report
    ;;
  imu-camera)
    if (( $# != 5 )); then
      usage
      exit 2
    fi
    data_dir="$1"
    bag_file="$2"
    camchain_yaml="$3"
    imu_yaml="$4"
    target_yaml="$5"
    run_container "${data_dir}" rosrun kalibr kalibr_calibrate_imu_camera \
      --bag "/data/${bag_file}" \
      --cams "/data/${camchain_yaml}" \
      --imu "/data/${imu_yaml}" \
      --target "/data/${target_yaml}" \
      --imu-models calibrated \
      --dont-show-report
    ;;
  *)
    usage
    exit 2
    ;;
esac
