#!/usr/bin/env bash
set -euo pipefail

# Run with the existing image's /ros_entrypoint.sh. This starts only an
# estimator: it opens no serial device and advertises no flight commands.
validation_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
export PYTHONPATH="${validation_root}/src/gnss_filter/src:${PYTHONPATH:-}"
export ROS_PACKAGE_PATH="${validation_root}/src:${ROS_PACKAGE_PATH:-}"
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
exec roslaunch --wait "${validation_root}/src/gnss_filter/launch/imu_position_eskf.launch" "$@"
