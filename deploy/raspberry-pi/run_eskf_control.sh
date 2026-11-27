#!/usr/bin/env bash
set -euo pipefail
control_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
export PYTHONPATH="${control_root}/src/gnss_filter/src:${PYTHONPATH:-}"
export ROS_PACKAGE_PATH="${control_root}/src:${ROS_PACKAGE_PATH:-}"
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
exec roslaunch --wait "${control_root}/src/gnss_filter/launch/eskf_flight_control.launch" "$@"
