#!/usr/bin/env bash
set -e
set -o pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo_dir"
source /opt/ros/humble/setup.bash
source install/setup.bash
exec /usr/bin/python3 scripts/check_prototype_checkpoint.py "$@"
