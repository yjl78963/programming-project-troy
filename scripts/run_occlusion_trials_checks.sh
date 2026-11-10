#!/usr/bin/env bash
set -e
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_safety:$PWD/src/pp_integration:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
trial_python="${P0_PYTHON:-/usr/bin/python3}"
trial_root="${OCCLUSION_OUTPUT_ROOT:-$HOME/pp_notes/occlusion_trials}"
mkdir -p "$trial_root"
trial_log=$(mktemp "$trial_root/occlusion_trials.XXXXXX.log")
printf 'LOG_FILE=%s\n' "$trial_log"
"$trial_python" src/pp_planning/test/test_occlusion_creep.py 2>&1 | tee "$trial_log"
"$trial_python" src/pp_planning/test/test_lidar_occluders.py 2>&1 | tee -a "$trial_log"
"$trial_python" -u scripts/check_occlusion_trials_ros.py --output-root "$trial_root" "$@" 2>&1 | tee -a "$trial_log"
