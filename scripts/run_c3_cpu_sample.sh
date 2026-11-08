#!/usr/bin/env bash
set -e
set -o pipefail
cd "$(dirname "$0")/.."
trial_python="${P0_PYTHON:-$HOME/pp_venvs/detector_cpu/bin/python}"
source /opt/ros/humble/setup.bash
source install/setup.bash
trial_root="${C3_SAMPLE_OUTPUT_ROOT:-$HOME/pp_notes/day48}"
mkdir -p "$trial_root"
trial_log=$(mktemp "$trial_root/c3_cpu_sample.XXXXXX.log")
printf 'LOG_FILE=%s\n' "$trial_log"
"$trial_python" -u scripts/check_c3_cpu_sample.py --output-root "$trial_root" "$@" 2>&1 | tee "$trial_log"
