#!/usr/bin/env bash
set -e
set -o pipefail
source /opt/ros/humble/setup.bash
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo_dir"
source install/setup.bash
export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# The XML restricts UDP to loopback and enables same-machine shared memory.
# Use the transport profile and environment combination verified for this test.
export ROS_LOCALHOST_ONLY=0
export FASTRTPS_DEFAULT_PROFILES_FILE="$repo_dir/scripts/fastdds_local.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
notes_dir="${PP_NOTES_DIR:-$HOME/pp_notes/day7}"
mkdir -p "$notes_dir"
log_file=$(mktemp "$notes_dir/multiprocess.XXXXXX.log")
if /usr/bin/python3 scripts/check_multiprocess.py --notes-root "$notes_dir" "$@" 2>&1 | tee "$log_file"; then
    printf '실행 로그: %s\n' "$log_file"
else
    printf '실패했습니다. 실행 로그: %s\n' "$log_file"
    exit 1
fi
