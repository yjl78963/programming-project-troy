#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_safety:$PWD/src/pp_integration:${PYTHONPATH:-}"
export ROS_DOMAIN_ID="${RECORDED_REPLAY_DOMAIN_ID:-96}" ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
exec "${P0_PYTHON:-/usr/bin/python3}" -u scripts/replay_full_sensor_bag.py "$@"
