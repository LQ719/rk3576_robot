# 工程开发约束

- 使用 WSL2 Linux 文件系统中的 Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress 6、C++17、Python 3.10。仅在 simulation_ws 编译电脑端。robot_ws 留给板端，独立构建。
- 先检查现有修改。系统软件源、sudo、Windows 防火墙和 WSL 全局配置均需用户提前授权。修改范围限定在工程。保留现有 Docker、系统版本和板端固件。
- 通过 ign gazebo、ign topic、ign service 和 Humble ros_gz 调用 Fortress。模型与世界使用本地资源，尺寸、惯量、传感器和 TF 共用车体描述。
- 控制入口固定为 /cmd_vel → control_guard → /sim/cmd_vel_safe → 单向桥 → DiffDrive。保持一个控制源，单调时钟超时。时钟回拨后，等待三类传感器进入新时间线及新的有效指令。轮级控制接入时移交执行器所有权。
- 只有 Gazebo 提供测量和时钟。TF 各边只有一个所有者，传感器 frame_id、QoS、时间戳与公开接口一致。板端扩展沿用 docs/interfaces.md。
- 中文文档与关键注释。记录真实执行结果、性能与已知限制，依赖缺失的项目标为未验证。维护离线和在线测试及其超时。仅跟踪源文件，保护已有用户修改。
