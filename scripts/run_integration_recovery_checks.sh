#!/usr/bin/env bash
set -e
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_tracking/test:$PWD/src/pp_safety:$PWD/src/pp_integration:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=90 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
recovery_python="${P0_PYTHON:-/usr/bin/python3}"
recovery_root="${RECOVERY_OUTPUT_ROOT:-$HOME/pp_notes/integration_recovery}"
mkdir -p "$recovery_root"
recovery_log=$(mktemp "$recovery_root/integration_recovery.XXXXXX.log")
printf 'LOG_FILE=%s\n' "$recovery_log"
"$recovery_python" src/pp_planning/test/test_lidar_recovery.py 2>&1 | tee "$recovery_log"
"$recovery_python" src/pp_tracking/test/test_partial_position.py 2>&1 | tee -a "$recovery_log"
"$recovery_python" -u scripts/check_integration_recovery_ros.py --output-root "$recovery_root" "$@" 2>&1 | tee -a "$recovery_log"
