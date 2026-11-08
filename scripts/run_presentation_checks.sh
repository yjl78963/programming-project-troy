#!/usr/bin/env bash
set -e
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_tracking:$PWD/src/pp_safety:$PWD/src/pp_integration:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=89
export ROS_LOCALHOST_ONLY=1
trial_python="${PRESENTATION_PYTHON:-/usr/bin/python3}"
trial_root="${PRESENTATION_OUTPUT_ROOT:-$HOME/pp_notes/presentation_fixes}"
mkdir -p "$trial_root"
trial_log=$(mktemp "$trial_root/check.XXXXXX.log")
printf 'LOG_FILE=%s\n' "$trial_log"
"$trial_python" src/pp_planning/test/test_presentation_yield.py 2>&1 | tee -a "$trial_log"
"$trial_python" src/pp_tracking/test/test_presentation_range.py 2>&1 | tee -a "$trial_log"
"$trial_python" -u scripts/check_presentation_ros.py --output-root "$trial_root" "$@" 2>&1 | tee -a "$trial_log"
