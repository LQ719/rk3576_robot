# RK3576 机器人半实物仿真

电脑端在 WSL2 Ubuntu 22.04 中运行 ROS 2 Humble 和 Gazebo Fortress。一个命令加载 10 m × 10 m 室内实验室、生成双轮差速车并启动 RViz2。Gazebo 提供真实渲染的 RGB、激光扫描、IMU 和轮反馈。开发板或模拟节点通过标准 ROS 2 消息控制车体。实测版本、性能和故障边界见 [测试报告](docs/test_report.md)。

## 启动

在 WSL 侧用 VS Code 打开本工程，以下两个命令从工程根目录编译并启动仿真。

```bash
./scripts/build.sh
./scripts/start_simulation.sh
```

启动脚本在前台运行。在第二个 WSL 终端加载环境后即可遥控，也可以停止这一实例。

```bash
source /opt/ros/humble/setup.bash
source simulation_ws/install/setup.bash
source scripts/dds_env.sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true -p speed:=0.15 -p turn:=0.6
# 退出遥控后
./scripts/stop_simulation.sh
```

脚本生成工程专用实例令牌。直接使用 ros2 launch 启动的实例，在其终端按 Ctrl+C 退出。关闭两个可视化客户端可执行 `./scripts/start_simulation.sh gui:=false rviz:=false`。相机和 GPU LiDAR 仍在服务端渲染。本机默认自动为 Gazebo 选用 llvmpipe。仿真时钟回拨后，保护节点在相机、雷达、IMU 恢复当前时间戳前保持零速。

## 原生 Colcon 及 Launch

```bash
source /opt/ros/humble/setup.bash
source scripts/dds_env.sh
cd simulation_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_bringup simulation.launch.py gui:=true rviz:=true
```

|参数|默认值|用途|
|---|---|---|
|gui、rviz|true、true|独立开关 Gazebo 客户端和 RViz2|
|render_mode|auto|本机 WSLg D3D12 GL 4.2 自动选择 llvmpipe，支持显式 software 或 native|
|world|robot_gazebo/worlds/indoor_lab.sdf|可替换的本地 SDF 路径|
|use_sim_time|true|仿真相关 ROS 节点使用 /clock|
|spawn_x、spawn_y、spawn_yaw|−3.4、0、0|世界初始位置（m）和偏航（rad）|

## 验收和开发

```bash
./scripts/check_environment.sh
./scripts/run_tests.sh              # 构建、单元、模型、闭环、故障与性能
./scripts/run_tests.sh --gui        # 首轮另外启动 Gazebo 窗口和 RViz2
./scripts/run_tests.sh --offline    # 工程契约及独立 C++ 保护逻辑
```

完整测试在随机的专用 Gazebo Transport 分区、本机 DDS 域中进行，运动与故障操作仅作用于该轮实例。报告和日志在 .run/results。也可单独对已运行的实例执行 `python3 tools/mock_rk3576.py`。这会发布运动指令，先退出键盘遥控。VS Code 的“终端 → 运行任务”可检查、编译、运行和测试。GDB 配置支持独立启动控制节点，另有附加配置供系统允许 ptrace 时使用。

|内容|入口|
|---|---|
|实测系统及依赖安装|[环境](docs/environment.md)|
|几何参数与模型|[robot.yaml](simulation_ws/src/robot_description/config/robot.yaml)、[车体](simulation_ws/src/robot_description/urdf/robot.urdf.xacro)|
|场景及本地模型|[室内实验室](simulation_ws/src/robot_gazebo/worlds/indoor_lab.sdf)|
|控制限幅、超时|[控制参数](simulation_ws/src/robot_sim_control/config/control.yaml)|
|主题方向、QoS、TF|[接口说明](docs/interfaces.md)|
|系统职责与 SLAM/Nav2/NPU/PID 接入|[架构](docs/architecture.md)|
|板端确认与 DDS 双向验证|[RK3576 联调](docs/rk3576_integration.md)|
|执行状态与复现|[验收报告](docs/test_report.md)、[排障](docs/troubleshooting.md)|
|所有源文件|[交付目录](docs/files.md)|
