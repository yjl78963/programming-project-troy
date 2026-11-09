#!/usr/bin/env bash
set -e
set -o pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning:$PWD/src/pp_safety:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID=89
export ROS_LOCALHOST_ONLY=1
trial_python="${P0_PYTHON:-$HOME/pp_venvs/detector_cpu/bin/python}"
trial_root="${RESPONSE_GRACE_OUTPUT_ROOT:-$HOME/pp_notes/supervisor_response_grace}"
mkdir -p "$trial_root"
trial_log=$(mktemp "$trial_root/response_grace.XXXXXX.log")
printf 'LOG_FILE=%s\n' "$trial_log"
"$trial_python" src/pp_planning/test/test_response_grace.py 2>&1 | tee "$trial_log"
"$trial_python" -u scripts/check_supervisor_response_grace.py --output-root "$trial_root" "$@" 2>&1 | tee -a "$trial_log"
