#!/usr/bin/env bash
set -e
set -o pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo_dir"
source /opt/ros/humble/setup.bash
source install/setup.bash
notes_dir="${PP_NOTES_DIR:-$HOME/pp_notes/day10}"
mkdir -p "$notes_dir"
log_file=$(mktemp "$notes_dir/mcap_reader.XXXXXX.log")
if /usr/bin/python3 scripts/check_mcap_reader.py "$@" --output-root "$notes_dir" 2>&1 | tee "$log_file"; then
    printf '검사 로그: %s\n' "$log_file"
else
    code=${PIPESTATUS[0]}
    printf '확인 필요. 검사 로그: %s\n' "$log_file"
    exit "$code"
fi
