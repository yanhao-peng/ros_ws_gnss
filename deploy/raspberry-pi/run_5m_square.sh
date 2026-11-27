#!/usr/bin/env bash
set -euo pipefail

# Explicit invocation starts the whole experiment, including takeoff.
# Deployment/boot never invokes this file.
compose_dir="${ROS_WS_GNSS_COMPOSE_DIR:-/home/pi/ros_ws_gnss/deploy/raspberry-pi}"
workspace_dir="$(cd "${compose_dir}/../.." && pwd)"
# The runner uses ROS services; it needs no direct access to the FCU UART.
# Mount the synced source so Python runner updates require no bridge restart.
exec docker run --rm --init --network host \
    --read-only --cap-drop ALL --security-opt no-new-privileges:true \
    --tmpfs /tmp:rw,nosuid,nodev,size=128m \
    -e ROS_IP=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11311 \
    -e ROS_HOME=/tmp/square_runner_ros \
    -v "${workspace_dir}/src/fcu_core_v2/scripts:/opt/ros_ws_gnss/src/fcu_core_v2/scripts:ro" \
  ros-ws-gnss:eskf-control-20261025-model-noise \
    rosrun fcu_core pi_square_flight.py --execute
