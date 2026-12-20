#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/common.sh"
# 查询只读取本工程的会话信息，无需加载 ROS 或启动节点。
if [[ "${1:-}" == --status ]]; then
  if (( $# != 1 )); then
    echo "--status 只能单独使用，不能同时传入启动参数。" >&2
    exit 2
  fi
  exec python3 "$PROJECT_ROOT/scripts/session.py" status
fi
load_overlay
# 交给前台会话管理器转发信号，保留从脚本传入的全部 launch 参数。
exec python3 "$PROJECT_ROOT/scripts/session.py" start "$@"
