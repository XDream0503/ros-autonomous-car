#!/usr/bin/env bash
# 第一步：建图。跑完后用另一个终端执行 scripts/save_map.sh。
set -euo pipefail

cd "$(dirname "$0")/.."
# shellcheck disable=SC1091
source install/setup.bash

ros2 launch inspection_bringup mapping.launch.py "$@"
