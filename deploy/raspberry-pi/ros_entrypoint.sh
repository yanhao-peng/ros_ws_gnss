#!/usr/bin/env bash
set -euo pipefail

# ROS setup scripts inspect their own positional parameters. Keep the
# container command separate so flags such as --execute are not consumed.
container_command=("$@")
set --
source /opt/ros/noetic/setup.bash
source /opt/ros_ws_gnss/devel/setup.bash

exec "${container_command[@]}"
