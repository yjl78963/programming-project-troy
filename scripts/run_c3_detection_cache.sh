#!/usr/bin/env bash
set -e
set -o pipefail
cd "$(dirname "$0")/.."
trial_python="${P0_PYTHON:-$HOME/pp_venvs/detector_cpu/bin/python}"
source /opt/ros/humble/setup.bash
source install/setup.bash
trial_root="${C3_CACHE_OUTPUT_ROOT:-$HOME/pp_notes/day49}"
mkdir -p "$trial_root"
trial_log=$(mktemp "$trial_root/c3_cache.XXXXXX.log")
printf 'LOG_FILE=%s\n' "$trial_log"
"$trial_python" -u scripts/build_c3_detection_cache.py --output-root "$trial_root" "$@" 2>&1 | tee "$trial_log"
