#!/usr/bin/env bash
# 由调用脚本 source。BASH_SOURCE 指向本文件，可从任意工作目录定位电脑端工作区。
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
WS="$PROJECT_ROOT/simulation_ws"
RUNTIME_DIR="$PROJECT_ROOT/.run"
source "$PROJECT_ROOT/scripts/dds_env.sh"

load_ros() {
  if [[ ! -r /opt/ros/humble/setup.bash ]]; then
    echo "缺少 /opt/ros/humble/setup.bash，请检查 docs/environment.md" >&2
    return 1
  fi
  # ROS 的环境钩子会读取未设置的变量。
  source /opt/ros/humble/setup.bash
}

load_overlay() {
  # 先加载系统 Humble，再叠加本次构建的包，让 ros2 launch 能找到工程资源。
  load_ros || return
  if [[ ! -r "$WS/install/setup.bash" ]]; then
    echo "请先执行 scripts/build.sh" >&2
    return 1
  fi
  source "$WS/install/setup.bash"
  # 将 ROS 日志、Gazebo 缓存和客户端配置集中在本工程的 .run 下。
  mkdir -p "$RUNTIME_DIR"/{ros,cache,logs,tmp,xdg-config,data}
  export ROS_HOME="$RUNTIME_DIR/ros" ROS_LOG_DIR="$RUNTIME_DIR/logs"
  export XDG_CONFIG_HOME="$RUNTIME_DIR/xdg-config" XDG_DATA_HOME="$RUNTIME_DIR/data"
  export IGN_LOG_PATH="$RUNTIME_DIR/logs" XDG_CACHE_HOME="$RUNTIME_DIR/cache" TMPDIR="$RUNTIME_DIR/tmp"
}
