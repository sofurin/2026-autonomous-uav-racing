#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "Usage: $0 DATA_DIR ROS1_BAG_FILE [CONFIG_YAML]" >&2
  echo "All file arguments must be relative to DATA_DIR." >&2
}

if (( $# < 2 || $# > 3 )); then
  usage
  exit 2
fi

data_dir="$(realpath "$1")"
bag_file="$2"
config_file="${3:-px4_imu_allan.yaml}"
image="${UAV_CALIBRATION_IMAGE:-uav-calibration:kalibr-1f602274-allan-1d54b602}"

if [[ ! -f "${data_dir}/${bag_file}" ]]; then
  echo "ROS1 bag does not exist: ${data_dir}/${bag_file}" >&2
  exit 2
fi
if [[ ! -f "${data_dir}/${config_file}" ]]; then
  echo "Allan config does not exist: ${data_dir}/${config_file}" >&2
  exit 2
fi

docker run --rm --network none \
  --env MPLBACKEND=Agg \
  --volume "${data_dir}:/data:rw" \
  "${image}" bash -lc "
    set -euo pipefail
    mkdir -p /data/allan-results

    export ROS_MASTER_URI=http://127.0.0.1:11311
    export ROS_HOSTNAME=127.0.0.1
    roscore >/tmp/roscore.log 2>&1 &
    roscore_pid=\$!
    trap 'kill \"\${roscore_pid}\" 2>/dev/null || true' EXIT

    ros_master_ready=false
    for _ in \$(seq 1 50); do
      if rosparam list >/dev/null 2>&1; then
        ros_master_ready=true
        break
      fi
      sleep 0.1
    done
    if [[ \"\${ros_master_ready}\" != true ]]; then
      cat /tmp/roscore.log >&2
      echo 'ROS master did not become ready.' >&2
      exit 5
    fi

    rosrun allan_variance_ros cookbag.py \
      --input '/data/${bag_file}' \
      --output /data/allan-results/cooked.bag
    cd /data/allan-results
    rosrun allan_variance_ros allan_variance \
      /data/allan-results '/data/${config_file}'
    awk 'NF >= 7 && \$1 > 0 && \$2 > 0 && \$3 > 0 && \$4 > 0 && \
      \$5 > 0 && \$6 > 0 && \$7 > 0 { print }' \
      allan_variance.csv > allan_variance_valid.csv
    test -s allan_variance_valid.csv
    rosrun allan_variance_ros analysis.py \
      --data allan_variance_valid.csv \
      --config '/data/${config_file}' \
      --output imu.yaml
  "

test -s "${data_dir}/allan-results/imu.yaml"
echo "Allan results: ${data_dir}/allan-results"
