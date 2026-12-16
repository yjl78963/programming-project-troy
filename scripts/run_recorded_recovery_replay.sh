#!/usr/bin/env bash
set -e
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_safety:$PWD/src/pp_integration:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
replay_python="${P0_PYTHON:-/usr/bin/python3}"
"$replay_python" -u scripts/replay_recorded_recovery.py "$@"
