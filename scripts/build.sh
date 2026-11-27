#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/common.sh"
load_ros
cd "$WS"
colcon build --symlink-install --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo "$@"
