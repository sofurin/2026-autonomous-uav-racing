#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash

export PX4_AUTOPILOT_DIR="${PX4_AUTOPILOT_DIR:-/opt/upstream/PX4-Autopilot}"

exec "$@"
