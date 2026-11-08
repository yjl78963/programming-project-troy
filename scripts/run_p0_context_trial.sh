#!/usr/bin/env bash
set -e
set -o pipefail
cd "$(dirname "$0")/.."
trial_python="${P0_PYTHON:-$HOME/pp_venvs/detector_cpu/bin/python}"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=89
export ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$PWD/src/pp_planning${PYTHONPATH:+:$PYTHONPATH}"
trial_root="${P0_CONTEXT_OUTPUT_ROOT:-$HOME/pp_notes/day46}"
mkdir -p "$trial_root"
trial_log=$(mktemp "$trial_root/p0_context.XXXXXX.log")
printf 'LOG_FILE=%s\n' "$trial_log"
"$trial_python" -u scripts/check_p0_context_ros.py --output-root "$trial_root" 2>&1 | tee "$trial_log"
