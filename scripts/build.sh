#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/common.sh"
load_ros
# 只在电脑端工作区构建，保留调试符号供 GDB 使用。额外的 colcon 参数可从命令行传入。
cd "$WS"
colcon build --symlink-install --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo "$@"
