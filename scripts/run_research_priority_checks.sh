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
trial_root="${RESEARCH_PRIORITY_OUTPUT_ROOT:-$HOME/pp_notes/research_priority}"
mkdir -p "$trial_root"
trial_log=$(mktemp "$trial_root/research_priority.XXXXXX.log")
printf 'LOG_FILE=%s\n' "$trial_log"
"$trial_python" -u scripts/check_research_priority.py --output-root "$trial_root" "$@" 2>&1 | tee "$trial_log"
