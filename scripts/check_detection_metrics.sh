#!/usr/bin/env bash
set -e
set -o pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo_dir"
notes_dir="${PP_NOTES_DIR:-$HOME/pp_notes/day8}"
mkdir -p "$notes_dir"
log_file=$(mktemp "$notes_dir/detection_metrics.XXXXXX.log")
if /usr/bin/python3 scripts/check_detection_metrics.py --output-root "$notes_dir" 2>&1 | tee "$log_file"; then
    printf '검사 로그: %s\n' "$log_file"
else
    printf '실패했습니다. 검사 로그: %s\n' "$log_file"
    exit 1
fi
