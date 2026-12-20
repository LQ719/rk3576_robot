# 故障定位

## 环境和构建

用 scripts/check_environment.sh 核对 Jammy、WSL2、工具路径及 apt-cache。打开新的 VS Code WSL 终端后从 /opt/ros/humble/setup.bash 加载基础环境，再加载 simulation_ws/install/setup.bash。编译数据库在 simulation_ws/build/robot_sim_control/compile_commands.json，调试符号由 scripts/build.sh 的 RelWithDebInfo 提供。系统 ptrace 策略限制 GDB 附加时，使用独立启动的调试配置。在独立调试域中需要同域 /clock 前进才允许输出速度。

## 提示已有仿真实例

在工程根目录执行 `./scripts/start_simulation.sh --status`，检查由启动脚本或 VS Code 的 Start Simulation 任务启动的实例。脚本按实例令牌核对进程，能读取时会显示原终端、ROS 域和 RMW。查询只检查进程，传感器是否在更新还需查看对应话题。

如果 launch 仍在运行，查询返回 0。保留原终端，直接使用现有的 Gazebo 和 RViz2 窗口即可。重复启动返回 1，不会应用新参数。若需要重置场景，先停下探索或遥控，再从工程根目录执行以下命令。

```bash
./scripts/stop_simulation.sh && ./scripts/start_simulation.sh
```

如果查询返回 1 并提示仍有关联进程，也用上面的命令清理后重启。若提示没有脚本启动的实例，直接运行 `./scripts/start_simulation.sh` 即可。请勿手动删除 `.run/simulation.json`，停止脚本需要其中的令牌。直接用 `ros2 launch` 启动的仿真不在查询范围内，需在原终端按 Ctrl+C 退出后再切换到脚本。

## 窗口、渲染与传感器

检查 DISPLAY、WAYLAND_DISPLAY、/mnt/wslg、/dev/dxg、glxinfo -B 和 .run/logs 的 Ogre 报错。Ogre2 服务端与 RViz2 都需要可用 OpenGL。可临时用 `LIBGL_ALWAYS_SOFTWARE=1 ./scripts/start_simulation.sh` 对比驱动路径，重测实时因子与帧率。仅将环境变量用于当前命令。图像为空时先运行 `ign topic -i -t /camera/image_raw`，再看 `ros2 topic info -v /camera/image_raw` 和 RViz 的 Best Effort 配置。GPU 雷达同样依赖渲染。

## 世界和生成

启动入口自动设置资源路径。以下命令可单独验证世界并读取车体的物理位姿。

```bash
source /opt/ros/humble/setup.bash
source simulation_ws/install/setup.bash
lab_share="$(ros2 pkg prefix --share robot_gazebo)"
export IGN_GAZEBO_RESOURCE_PATH="$lab_share/models${IGN_GAZEBO_RESOURCE_PATH:+:$IGN_GAZEBO_RESOURCE_PATH}"
export SDF_PATH="$IGN_GAZEBO_RESOURCE_PATH${SDF_PATH:+:$SDF_PATH}"
ign sdf -k "$lab_share/worlds/indoor_lab.sdf"
ign service -l
ign model --list
ign model -m rk_rover -p
```

世界须包含 UserCommands、SceneBroadcaster，脚本通过两者确认生成。出现生成超时时优先检查实际世界名、同一 IGN_PARTITION 中的重复服务器和服务端日志。通过 ign service -l 可核实自定义世界的作用域。

## 运动、TF 和频率

检查 /cmd_vel → control_guard → /sim/cmd_vel_safe → /model/rk_rover/cmd_vel 四段。核对单一输入源、两端 QoS、/clock 是否前进。缺少轮 TF 时读取 /joint_states 的名字和位置。新接入的订阅者读取 /tf_static 时选择 Transient Local。比较图像与扫描时同时记录仿真秒和墙钟频率。频率变低时观察实时因子、单核占用及 WSL 可用内存。在关闭客户端的相同世界重测。验证碰撞应读 Gazebo 物理位置，在墙前车轮可能继续转动。

## 回拨与重新开始实验

Fortress 6.18 的物理、传感器系统会报告向后跳时。轮里程计能较早进入新时间线，相机、雷达、IMU 可能等到仿真时间追上原来的更新周期。在这个窗口内控制保护输出零速。检查 /clock 与三种传感器 header.stamp。恢复后重新发布控制。要立即恢复初始实验状态，可结束本次 Launch，再用 start_simulation.sh 启动。上游 TF 客户端需在新时间线清理旧缓存。实测 RViz2 会自动处理，Humble Python 客户端可显式清理 Buffer。

RSP 启动时 KDL 可能提示根连杆带有惯量。这里 Gazebo 使用 base_link 的实际惯量，RSP 负责关节位姿。两条轮 TF 和固定 TF 的完整性均由动态测试检查。

## 网络与退出

两端验证 talker/listener、组播和同域实际消息。图可见但图像丢帧时，检查有线接口、MTU、RTPS 分片、丢包和传感器 QoS。详见 [板端联调](rk3576_integration.md)。项目的停止脚本根据本次实例令牌检查进程并使用 pidfd 发信号，可重复调用。直接启动的 ros2 launch 由原终端 Ctrl+C 退出。
