#!/usr/bin/env bash
# Observer only. Start in a separate terminal before each existing live command.
set -e
set -o pipefail
case_label=${1:?S3_proposed_grace_on 같은 기록 이름을 지정하세요}
if [[ ! "$case_label" =~ ^[a-zA-Z0-9_.-]{1,80}$ ]]; then
  printf '기록 이름에는 영문·숫자·밑줄·점·하이픈만 사용하세요.\n' >&2
  exit 1
fi
cd "${INTEGRATION_WORKSPACE:-$HOME/pp_integ}"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY=1
trace_root="${RESPONSE_GRACE_TRACE_ROOT:-$HOME/pp_notes/response_grace_live}"
mkdir -p "$trace_root"
trace_dir=$(mktemp -d "$trace_root/${case_label}.XXXXXX")
git rev-parse HEAD > "$trace_dir/workspace_git_head.txt"
git status --short --untracked-files=no > "$trace_dir/workspace_status.txt"
printf 'ROS_DOMAIN_ID=%s\nROS_LOCALHOST_ONLY=%s\n' "$ROS_DOMAIN_ID" "$ROS_LOCALHOST_ONLY" > "$trace_dir/ros_environment.txt"
printf 'TRACE_DIR=%s\n' "$trace_dir"
printf '시험이 끝나면 이 기록 터미널에서 Ctrl+C로 bag을 마감하세요.\n'
raw_topics=()
if [[ ${RECORD_OCCLUDER_RAW:-0} == 1 ]]; then raw_topics=(/ego/lidar/points); fi
ros2 bag record --storage sqlite3 --output "$trace_dir/bag" \
  /clock /ego/state /control/target_speed /control/cmd /sim/events /system/mode \
  /system/supervisor_response_grace /system/health \
  /planning/speed_requests /planning/zone_info /planning/risk_status \
  /planning/aeb_status /perception/fusion_status /perception/objects \
  /planning/occluder_status /map/route /map/static_obstacles /tf /tf_static "${raw_topics[@]}"
