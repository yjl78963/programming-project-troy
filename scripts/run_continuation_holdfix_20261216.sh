#!/usr/bin/env bash
# Fresh final-source runs after the explicit legacy-hold response regression fix.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u
export PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1
replay_root=${TROY_REPLAY_ROOT:-/home/jaey/pp_notes/rules15_policy_resume_20261216}
archive_root=${TROY_ARCHIVE_ROOT:-/media/jaey/PP_BAGS}
representative="$replay_root/holdfix_s2_01/s2_norule/modified/summary.json"
for ((attempt=0; attempt<60; attempt++)); do test -f "$representative" && break; sleep 5; done
/usr/bin/python3 -B -c 'import json,sys; s=json.load(open(sys.argv[1])); assert s["original_inputs_unchanged"] and s["safe_move_request_ticks"] and s["final_1s_all_move_requests_safe"] and s["missing_rate"]==0' "$representative"
ROS_DOMAIN_ID=126 /usr/bin/python3 -B scripts/run_continuation_originals.py --archive "$archive_root/rules15_pr6_20261216" \
 --only s2_rule lap290_a s6_rule \
 --reuse-copy "s2_rule=$replay_root/expanded_02/s2_rule/original_copy" \
 --reuse-copy "lap290_a=$replay_root/expanded_02/lap290_a/original_copy" \
 --reuse-copy "s6_rule=$replay_root/expanded_02/s6_rule/original_copy" \
 --output "$replay_root/holdfix_A_01" > "$replay_root/holdfix_A_01.log" 2>&1 &
job_pid_a=$!
ROS_DOMAIN_ID=127 /usr/bin/python3 -B scripts/run_continuation_originals.py --archive "$archive_root/rules15_pr6_20261216" \
 --only lap_kids lap290_b \
 --reuse-copy "lap_kids=$replay_root/remaining_final_01/lap_kids/original_copy" \
 --reuse-copy "lap290_b=$replay_root/expanded_02/lap290_b/original_copy" \
 --output "$replay_root/holdfix_B_01" > "$replay_root/holdfix_B_01.log" 2>&1 &
job_pid_b=$!
printf '%s %s\n' "$job_pid_a" "$job_pid_b" > "$replay_root/holdfix_parallel_pids.txt"
status_a=0;status_b=0
wait "$job_pid_a" || status_a=$?
wait "$job_pid_b" || status_b=$?
test "$status_a" = 0 && test "$status_b" = 0
export ROS_DOMAIN_ID=124
/usr/bin/python3 -B scripts/run_continuation_originals.py --archive "$archive_root/rules13_pr5b_20261216" --only s6_rule \
 --reuse-copy "s6_rule=$replay_root/rules13_s6_final_01/s6_rule/original_copy" \
 --comparison-source /home/jaey/programming-project-troy-pr5-replay-base-20261216 \
 --output "$replay_root/holdfix_rules13_01" > "$replay_root/holdfix_rules13_01.log" 2>&1
/usr/bin/python3 -B scripts/run_continuation_originals.py --archive "$archive_root/rules15_pr6_20261216" --only lap_props \
 --comparison-source /home/jaey/programming-project-troy-pr6-replay-base-20261216 \
 --output "$replay_root/holdfix_props_01" > "$replay_root/holdfix_props_01.log" 2>&1
export ROS_DOMAIN_ID=125
for variant in off on; do
 status=0
 /usr/bin/python3 -B scripts/profile_continuation_replay.py --timing-output "$replay_root/holdfix_timing_${variant}_spans" \
 --bag "$replay_root/local_s2_norule/bag" --capture "$replay_root/local_s2_norule/capture.json" \
 --runtime "$replay_root/timing_${variant}.runtime.json" --input-index "$replay_root/verified_cache/input_index.sqlite" \
 --allow-declared-profile --evaluation-start-tick 190547 --output "$replay_root/holdfix_timing_${variant}_replay" \
 > "$replay_root/holdfix_timing_${variant}.log" 2>&1 || status=$?
 test "$status" = 0 || test "$status" = 2
 /usr/bin/python3 -B -c 'import json,sys; s=json.load(open(sys.argv[1])); assert s.get("original_inputs_unchanged") and s.get("ticks")==1200' "$replay_root/holdfix_timing_${variant}_replay/summary.json"
done
