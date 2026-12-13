#!/usr/bin/env bash
# 第三步：完整巡检。启动后另开终端调用 /inspection/start 服务开始跑。
set -euo pipefail

cd "$(dirname "$0")/.."
# shellcheck disable=SC1091
source install/setup.bash

ros2 launch inspection_bringup mission.launch.py "$@"
