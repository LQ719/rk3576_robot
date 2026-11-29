#!/usr/bin/env bash
set -eo pipefail
# 停止操作按工程保存的令牌查找进程，独立终端也可发起。
exec python3 "$(dirname "$0")/session.py" stop
