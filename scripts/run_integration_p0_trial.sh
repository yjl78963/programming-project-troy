#!/usr/bin/env bash
# Isolated synthetic ROS checks; does not select production launch nodes.
set -e
set -o pipefail
case "${1:-}" in
  supervisor|risk|all) trial_part=$1 ;;
  *) printf '사용법: bash scripts/run_integration_p0_trial.sh supervisor|risk|all\n' >&2; exit 2 ;;
esac
cd "$(dirname "$0")/.."
trial_python="${P0_PYTHON:-$HOME/pp_venvs/detector_cpu/bin/python}"
[ -x "$trial_python" ] || { printf 'Python을 찾을 수 없습니다: %s\n' "$trial_python" >&2; exit 1; }
source /opt/ros/humble/setup.bash
[ -f install/setup.bash ] || { printf '먼저 pp_planning과 의존 패키지를 colcon build 하세요.\n' >&2; exit 1; }
source install/setup.bash
export ROS_DOMAIN_ID=89
export ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$PWD/src/pp_planning${PYTHONPATH:+:$PYTHONPATH}"
trial_root="$HOME/pp_notes/integration_p0"
mkdir -p "$trial_root"
trial_log=$(mktemp "$trial_root/${trial_part}.XXXXXX.log")
printf 'PART=%s\nLOG_FILE=%s\n' "$trial_part" "$trial_log"
"$trial_python" -u scripts/check_integration_p0_ros.py --part "$trial_part" --output-root "$trial_root" 2>&1 | tee "$trial_log"
