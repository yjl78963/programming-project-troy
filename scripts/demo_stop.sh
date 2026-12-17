#!/bin/bash
# Stop the demo started natively (lab PC): demo.py, its launch, the windows, CARLA. Kim Jaewon 12/17.
pkill -f '[d]emo_view.py'; pkill -f '[s]peed_hud.py'; pkill -INT -f '[d]emo.py'; sleep 3
pkill -f '[d]emo.launch.py'; pkill -f '[r]viz2'; pkill -9 -f '[C]arlaUE4'
echo "demo stopped"
