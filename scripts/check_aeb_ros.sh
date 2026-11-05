#!/usr/bin/env bash
set -e
set -o pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo_dir"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=91
export ROS_LOCALHOST_ONLY=1
notes_dir="${PP_NOTES_DIR:-$HOME/pp_notes/day9}"
mkdir -p "$notes_dir"
log_file=$(mktemp "$notes_dir/aeb_ros.XXXXXX.log")
if /usr/bin/python3 scripts/check_aeb_ros.py "$@" --output-root "$notes_dir" 2>&1 | tee "$log_file"; then
    printf '검사 로그: %s\n' "$log_file"
else
    printf '실패했습니다. 검사 로그: %s\n' "$log_file"
    exit 1
fi
