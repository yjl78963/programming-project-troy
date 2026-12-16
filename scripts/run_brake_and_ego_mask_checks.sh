#!/usr/bin/env bash
set -e
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_tracking/test:$PWD/src/pp_safety:$PWD/src/pp_integration:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
fix_python="${P0_PYTHON:-/usr/bin/python3}"
"$fix_python" src/pp_safety/test/test_aeb_brake_hold.py
"$fix_python" src/pp_planning/test/test_ego_mask.py
"$fix_python" src/pp_tracking/test/test_partial_position.py
"$fix_python" scripts/check_brake_and_ego_mask_ros.py "$@"
