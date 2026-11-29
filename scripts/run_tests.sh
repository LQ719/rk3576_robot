#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/common.sh"
cd "$PROJECT_ROOT"
mkdir -p .work/tests
# 离线阶段直接编译纯 C++ 保护逻辑，Python 检查从源码读取场景和桥接契约。
python3 tests/check_project.py
g++ -std=c++17 -Wall -Wextra -Wpedantic -Isimulation_ws/src/robot_sim_control/include \
  simulation_ws/src/robot_sim_control/test/guard_test.cpp -o .work/tests/guard_unit
timeout 15 .work/tests/guard_unit
if [[ "${1:-}" == --offline ]]; then exit 0; fi
"$PROJECT_ROOT/scripts/build.sh"
load_overlay
cd "$WS"
# 用 ament/CTest 再走一次已构建包的测试入口，并汇总包级测试记录。
timeout 120 colcon test --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --verbose
cd "$PROJECT_ROOT"
# 给 SDF 解析器提供本地模型库，验证 Xacro 展开后的车体和构建时生成的世界。
export IGN_GAZEBO_RESOURCE_PATH="$WS/install/robot_gazebo/share/robot_gazebo/models${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
export SDF_PATH="$IGN_GAZEBO_RESOURCE_PATH${SDF_PATH:+:$SDF_PATH}"
xacro "$WS/src/robot_description/urdf/robot.urdf.xacro" > .work/tests/robot.urdf
check_urdf .work/tests/robot.urdf
ign sdf -p .work/tests/robot.urdf > .work/tests/robot.sdf
timeout 15 ign sdf -k .work/tests/robot.sdf
timeout 15 ign sdf -k "$WS/install/robot_gazebo/share/robot_gazebo/worlds/indoor_lab.sdf"
# 原有验收时限外，为第二套配置的启动、闭环检查和有序退出留出时间。
timeout --signal=INT --kill-after=20 590 python3 tests/runtime.py "$@"
