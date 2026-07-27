#!/usr/bin/env bash
set -e

command_args=("$@")
set --
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
exec "${command_args[@]}"
