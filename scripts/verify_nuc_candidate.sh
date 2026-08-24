#!/usr/bin/env bash

set -eo pipefail

if [[ $# -ne 1 ]]; then
  echo "usage: $0 /absolute/path/to/candidate/ros2_ws" >&2
  exit 2
fi

candidate_ws=$1
case "$candidate_ws" in
  /root/docker_ws/candidate_worktrees/*/ros2_ws) ;;
  *)
    echo "refusing non-candidate workspace: $candidate_ws" >&2
    exit 2
    ;;
esac

if [[ ! -d "$candidate_ws/src" ]]; then
  echo "candidate workspace has no src directory: $candidate_ws" >&2
  exit 2
fi

source /opt/ros/humble/setup.bash
source /root/docker_ws/uav/install/setup.bash
set -u

cd "$candidate_ws"
colcon build \
  --symlink-install \
  --executor sequential \
  --cmake-args -DBUILD_TESTING=ON
colcon test --event-handlers console_direct+
colcon test-result --verbose
