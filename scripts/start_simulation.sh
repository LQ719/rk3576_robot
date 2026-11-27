#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/common.sh"
load_overlay
exec python3 "$PROJECT_ROOT/scripts/session.py" start "$@"
