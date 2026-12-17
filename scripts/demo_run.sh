#!/bin/bash
# Native demo in one command (lab PC), Kim Jaewon 12/17:  bash scripts/demo_run.sh [scene, default lap_zone50]
# CARLA -> demo.py (RViz) -> camera + speed window. Ctrl+C in this terminal, or closing the camera window,
# stops everything (demo.py, RViz, windows, CARLA).
W=${1:-lap_zone50}
cd "$(dirname "$0")/.." || exit 1
bash scripts/demo_stop.sh >/dev/null 2>&1
source /opt/ros/humble/setup.bash && source install/setup.bash || exit 1
export PYTHONDONTWRITEBYTECODE=1
stop() { trap - INT TERM EXIT; echo; echo "stopping..."; bash scripts/demo_stop.sh; exit 0; }
trap stop INT TERM EXIT
git log -1 --oneline
echo "[$(date +%H:%M:%S)] CARLA (about 30 s)"
(cd ~/carla && ./CarlaUE4.sh -RenderOffScreen -prefernvidia -quality-level=Epic > /tmp/carla.log 2>&1 &)
until ss -ltnp | grep -q :2000; do sleep 2; done; sleep 10
echo "[$(date +%H:%M:%S)] demo $W (log /tmp/demo.log)"
python3 scripts/demo.py "$W" --no-restart > /tmp/demo.log 2>&1 &
sleep 8
echo "[$(date +%H:%M:%S)] camera + speed window (double-click = full screen). Ctrl+C here stops everything."
ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 python3 scripts/demo_view.py
