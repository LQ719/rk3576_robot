#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/common.sh"
load_overlay
exec /usr/bin/gdb "$@"
