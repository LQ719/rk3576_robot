#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/common.sh"
load_overlay
# 交给前台会话管理器转发信号，保留从脚本传入的全部 launch 参数。
exec python3 "$PROJECT_ROOT/scripts/session.py" start "$@"
