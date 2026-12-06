# RK3576 机器人半实物仿真

电脑端在 WSL2 Ubuntu 22.04 中运行 ROS 2 Humble 和 Gazebo Fortress。一个命令加载 10 m × 10 m 室内实验室、生成双轮差速车并启动 RViz2。Gazebo 提供真实渲染的 RGB、激光扫描、IMU 和轮反馈。开发板或模拟节点通过标准 ROS 2 消息控制车体。实测版本、性能和故障边界见 [测试报告](docs/test_report.md)。

## 启动

第一步：电脑端（VS Code 的 WSL 终端）

执行：
```bash
cd ~/rk3576_robot/simulation_ws

source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=20
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ros2 launch robot_bringup simulation.launch.py
```

保持仿真运行，不要关闭终端。

第二步：RK3576 开发板终端

启动算法：

打开两个终端。
终端 1 启动探索节点，运行后保持这个终端打开

```bash
cd ~/robot_vision/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=20
ros2 launch autonomous_exploration exploration.launch.py
```
终端 2 让小车开始按算法行动。
```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
ros2 service call /exploration/start std_srvs/srv/Trigger '{}'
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
|scene_config|robot_gazebo/config/indoor_lab.yaml|完整场景 YAML，启动时生成世界和本地模型|
|robot_config|空，使用 robot_description/config/robot.yaml|可只包含变更项的机器人 YAML|
|control_config|robot_sim_control/config/control.yaml|控制保护的 ROS 参数文件|
|world|空，按场景 YAML 生成|可传入现成的本地 SDF，使用该文件的世界名与几何|
|use_sim_time|true|仿真相关 ROS 节点使用 /clock|
|spawn_x、spawn_y、spawn_yaw|从场景 spawn 取得，出厂为 −3.4、0、0|逐项覆盖世界初始位置（m）和偏航（rad）|

## 场景修改

编辑场景 YAML 的 `floor` 和 `walls` 可以调整地面、外墙及默认隔墙尺寸。`partitions` 的端点决定房间与门洞，`objects` 决定每个桌、椅、柜、箱或瓶的位置。只放大一个纸箱时，在它的实例条目加 `scale: [1.4, 1.5, 1.4]`，对应碰撞体与箱上承托的物体会一起更新。修改后重新启动即可看到结果。原来的手写世界已迁入生成器，构建后可在 `simulation_ws/install/robot_gazebo/share/robot_gazebo/worlds/indoor_lab.sdf` 查看完整 SDF。[场景配置](simulation_ws/src/robot_gazebo/config/indoor_lab.yaml) · [字段、门洞和换色示例](docs/customization.md)

## 机器人修改

在机器人 YAML 中修改 `wheel_radius` 和 `wheel_separation`，即可同步更新轮子、关节位置、惯量与差速插件。相机分辨率使用 `camera_width`、`camera_height`，激光视场和束数使用 `laser_fov`、`laser_samples`，各传感器安装位置使用对应的 `_xyz` 和 `_rpy`。速度上限沿用控制 YAML 中的 `max_linear`、`max_angular`，由原有保护节点执行。[机器人配置](simulation_ws/src/robot_description/config/robot.yaml) · [运动保护配置](simulation_ws/src/robot_sim_control/config/control.yaml)

例如，从工程根目录启动一次不同相机分辨率的实验。外部机器人 YAML 中省略的键沿用工程默认值。

```bash
mkdir -p .work
printf 'camera_width: 320\ncamera_height: 240\n' > .work/camera-320.yaml
./scripts/start_simulation.sh robot_config:="$PWD/.work/camera-320.yaml"
```

三份配置的全部字段、单位、生成源文件职责、导出原生 SDF 的命令和验证步骤见[中文配置教程](docs/customization.md)。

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
|场景及本地模型|[实验室配置](simulation_ws/src/robot_gazebo/config/indoor_lab.yaml)、[SDF 生成器](simulation_ws/src/robot_gazebo/robot_gazebo/scene.py)|
|控制限幅、超时|[控制参数](simulation_ws/src/robot_sim_control/config/control.yaml)|
|主题方向、QoS、TF|[接口说明](docs/interfaces.md)|
|系统职责与 SLAM/Nav2/NPU/PID 接入|[架构](docs/architecture.md)|
|板端确认与 DDS 双向验证|[RK3576 联调](docs/rk3576_integration.md)|
|执行状态与复现|[验收报告](docs/test_report.md)、[排障](docs/troubleshooting.md)|
|所有源文件|[交付目录](docs/files.md)|

## 虚拟机器人仿真平台

本项目采用半实物仿真架构，将 RK3576 开发板端与
电脑端虚拟机器人仿真环境分离部署。

虚拟机器人仿真平台独立存放于另一个 GitHub 仓库，
基于 ROS 2 Humble、Gazebo Fortress 和 RViz2 实现，
用于机器人运动控制、传感器数据模拟及软硬件联合调试。

### 仿真项目地址

- [RK3576 虚拟机器人仿真项目](https://github.com/LQ719/robot_vision)

### 系统组成

- 电脑端：运行 Gazebo 虚拟机器人及仿真环境。
- 开发板端：运行 RK3576 机器人控制程序。
- 通信方式：通过 ROS 2 DDS 实现跨设备通信。
- 数据交互：运动控制指令、RGB 图像、激光雷达、IMU 和轮反馈数据。

具体的仿真环境搭建、启动流程、配置修改及联调方法，
请参考虚拟机器人仿真项目中的 README.md。
