#!/usr/bin/env bash
# 一键编译。首次使用前请确认已 source 对应 ROS 发行版。
set -euo pipefail

cd "$(dirname "$0")"

ROS_DISTRO="${ROS_DISTRO:-jazzy}"

if [ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
  echo "找不到 /opt/ros/${ROS_DISTRO}/setup.bash" >&2
  echo "请先安装 ROS 2 ${ROS_DISTRO}，或用 ROS_DISTRO=humble ./build.sh 指定版本" >&2
  exit 1
fi

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"

echo "== 安装依赖 =="
if command -v rosdep >/dev/null 2>&1; then
  rosdep install --from-paths src --ignore-src -r -y || \
    echo "rosdep 有未解析的依赖，若编译报缺包请手动 apt install"
fi

echo "== 编译 =="
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "== 完成 =="
echo "执行 source install/setup.bash 后即可使用"
