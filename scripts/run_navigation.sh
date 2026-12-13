#!/usr/bin/env bash
# 只启动定位导航，不跑任务。用来手动在 RViz 里点目标点验证导航是否正常。
set -euo pipefail

cd "$(dirname "$0")/.."
# shellcheck disable=SC1091
source install/setup.bash

ros2 launch inspection_bringup navigation.launch.py "$@"
