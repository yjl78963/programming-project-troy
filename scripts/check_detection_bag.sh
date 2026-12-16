#!/usr/bin/env bash
set -e
set -o pipefail
source /opt/ros/humble/setup.bash
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo_dir"
source install/setup.bash
notes_dir="${PP_NOTES_DIR:-$HOME/pp_notes/day8}"
mkdir -p "$notes_dir"
log_file=$(mktemp "$notes_dir/detection_bag.XXXXXX.log")
program=scripts/check_detection_bag.py
if [ "$#" -gt 0 ]; then program=scripts/evaluate_detection_bag.py; fi
if /usr/bin/python3 "$program" --output-root "$notes_dir" "$@" 2>&1 | tee "$log_file"; then
    printf '검사 로그: %s\n' "$log_file"
else
    printf '확인이 필요합니다. 검사 로그: %s\n' "$log_file"
    exit 1
fi
