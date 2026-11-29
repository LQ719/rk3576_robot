#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/common.sh"
# VS Code 通过此入口启动 GDB，使调试器和被调试的 ROS 节点继承工作区的库路径。
load_overlay
exec /usr/bin/gdb "$@"
