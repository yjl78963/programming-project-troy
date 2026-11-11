#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_safety:$PWD/src/pp_integration:${PYTHONPATH:-}"
export ROS_DOMAIN_ID="${RECORDED_REPLAY_DOMAIN_ID:-91}" ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS="${RECORDED_REPLAY_BLAS_THREADS:-1}"
exec "${P0_PYTHON:-/usr/bin/python3}" -u scripts/replay_shared_recordings.py "$@"
