#!/bin/bash
# Stop the demo started natively (lab PC): demo.py, its launch, the windows, CARLA. Kim Jaewon 12/17.
pkill -f '[d]emo_view.py'; pkill -f '[s]peed_hud.py'; pkill -INT -f '[d]emo.py'; sleep 3
pkill -f '[d]emo.launch.py'; pkill -f '[r]viz2'; pkill -9 -f '[C]arlaUE4'
# nodes the launch left behind (12/17 dorm: the previous scene's risk node kept publishing into the
# next one). Only processes started from this checkout (its path in their environment), so other
# runs on the same account are not touched.
R=$(cd "$(dirname "$0")/.." && pwd); sleep 1
for p in $(pgrep -u "$(id -u)" -f 'python3|rviz2|_node'); do
  tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -q "$R/" && kill -9 "$p" 2>/dev/null
done
echo "demo stopped"
