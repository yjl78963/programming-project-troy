#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH="$PWD/src/pp_safety:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1
"${P0_PYTHON:-/usr/bin/python3}" scripts/export_aeb_audit_input.py "$@"
