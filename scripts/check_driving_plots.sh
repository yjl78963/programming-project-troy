#!/usr/bin/env bash
set -e
set -o pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo_dir"
if ! /usr/bin/python3 -c 'import matplotlib' >/dev/null 2>&1; then
    echo 'matplotlib이 없습니다. sudo apt-get install -y python3-matplotlib 실행 후 다시 검사하세요.'
    exit 1
fi
notes_dir="${PP_NOTES_DIR:-$HOME/pp_notes/day9}"
mkdir -p "$notes_dir"
log_file=$(mktemp "$notes_dir/driving_plots.XXXXXX.log")
if /usr/bin/python3 scripts/check_driving_plots.py "$@" --output-root "$notes_dir" 2>&1 | tee "$log_file"; then
    printf '검사 로그: %s\n' "$log_file"
else
    printf '실패했습니다. 검사 로그: %s\n' "$log_file"
    exit 1
fi
