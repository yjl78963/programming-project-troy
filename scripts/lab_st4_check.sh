#!/bin/bash
# restart check after f705c53 (yield restart + stop-and-look at a stationary vehicle front): S2 and S6 van at 1x (~8 min). CARLA must be free.
set -o pipefail
if pgrep -f run_rule_capture > /dev/null || pgrep -f run_final > /dev/null || pgrep -f heldout_wn > /dev/null || pgrep -f CarlaUE4 > /dev/null; then echo "OTHER RUN OR CARLA RUNNING - wait"; exit 1; fi
WS=$HOME/pp_jw_sp_ws
OUT=$HOME/pp_final_runs/st4_$(date +%m%d_%H%M)
mkdir -p $OUT
source /opt/ros/humble/setup.bash
git -C $HOME/pp_jw_ws fetch -q origin claude/project-thread-lyvbng || { echo FETCH_FAILED; exit 1; }
[ -d $WS ] || git -C $HOME/pp_jw_ws worktree add -q --detach $WS FETCH_HEAD
H=$(git -C $HOME/pp_jw_ws rev-parse FETCH_HEAD); git -C $WS checkout -q --detach $H || { echo CHECKOUT_FAILED; exit 1; }
[ "$(git -C $WS rev-parse HEAD)" = "$H" ] || { echo WRONG_COMMIT; exit 1; }; git -C $WS log --oneline -1 | tee $OUT/commit.txt
cd $WS && colcon build --symlink-install > $OUT/build.log 2>&1 || { tail -30 $OUT/build.log; echo BUILD_FAILED; exit 1; }
source $WS/install/setup.bash; export PYTHONDONTWRITEBYTECODE=1
(cd ~/carla && ./CarlaUE4.sh -RenderOffScreen -prefernvidia -quality-level=Epic > /tmp/carla.log 2>&1 &)
until ss -ltnp | grep -q :2000; do sleep 2; done; sleep 10
run() {
  echo "[$(date +%H:%M)] run $1"
  python3 ~/pp_runs/carla_clean.py > /dev/null 2>&1
  python3 -B scripts/run_rule_capture.py --case custom --scenario $2 --output $OUT/$1 \
    --carla-root $HOME/carla --rule-stops true --realtime-rate 1.0 --max-wall-seconds 300 > $OUT/$1.console.log 2>&1
  echo "  exit $?"
}
run s2_8 $WS/scenarios/s2_parked_crossing.yaml
run s6_van $WS/scenarios/s6_van.yaml
pkill -9 -f CarlaUE4
python3 ~/pp_runs/rules_summary.py $OUT/s2_8 $OUT/s6_van > $OUT/summary.txt 2>&1
grep -h "stale restart\|school pass\|no risk result\|hit walker" $OUT/*/launch.log 2>/dev/null | cut -c1-220 | head -20
grep -E '^== |RULE_STALE|HOLD|PASS|decel' $OUT/summary.txt | cut -c1-200
rclone copy $OUT gdrive:pp_runs/integ/$(basename $OUT) --exclude "**/bag/**" --exclude "**/*.mp4" && echo UPLOAD_OK
echo "[$(date +%H:%M)] ST4_DONE $OUT"
