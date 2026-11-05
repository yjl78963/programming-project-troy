#!/usr/bin/env bash
set -e
set -o pipefail
source /opt/ros/humble/setup.bash
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo_dir"
source install/setup.bash
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1
/usr/bin/python3 -c 'import rosbag2_py, yaml'
notes_dir="${PP_NOTES_DIR:-$HOME/pp_notes/day7}"
mkdir -p "$notes_dir"
log_file=$(mktemp "$notes_dir/bag_roundtrip.XXXXXX.log")
if /usr/bin/python3 scripts/check_bag_roundtrip.py --output-root "$notes_dir" 2>&1 | tee "$log_file"; then
    printf '실행 로그: %s\n' "$log_file"
else
    printf '실패했습니다. 실행 로그: %s\n' "$log_file"
    exit 1
fi
