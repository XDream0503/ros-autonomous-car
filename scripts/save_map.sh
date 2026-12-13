#!/usr/bin/env bash
# 建图跑完后保存地图，默认存到 ~/maps/hangar。
set -euo pipefail

cd "$(dirname "$0")/.."
# shellcheck disable=SC1091
source install/setup.bash

TARGET="${1:-$HOME/maps/hangar}"
mkdir -p "$(dirname "${TARGET}")"

ros2 run nav2_map_server map_saver_cli -f "${TARGET}"

echo "已保存：${TARGET}.yaml / ${TARGET}.pgm"
echo "用这张图启动导航："
echo "  ros2 launch inspection_bringup navigation.launch.py map:=${TARGET}.yaml"
