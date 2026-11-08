#!/usr/bin/env bash
set -e
set -o pipefail
cd "$(dirname "$0")/.."
trial_python="${P0_PYTHON:-$HOME/pp_venvs/detector_cpu/bin/python}"
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_planning${PYTHONPATH:+:$PYTHONPATH}"
trial_root="${P0_PREFLIGHT_OUTPUT_ROOT:-$HOME/pp_notes/day47}"
mkdir -p "$trial_root"
trial_log=$(mktemp "$trial_root/p0_preflight.XXXXXX.log")
printf 'LOG_FILE=%s\n' "$trial_log"
"$trial_python" -u scripts/prepare_p0_launch.py --output-root "$trial_root" "$@" 2>&1 | tee "$trial_log"
