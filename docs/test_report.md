# 电脑端仿真验收报告

2026-11-27 在当前 WSL2 Jammy 实机完成。关闭客户端和同时打开 Gazebo GUI、RViz2 的两次验收均通过。两次都由 Gazebo 生成测量、由 ROS 2 输入驱动机器人。RK3576 实板尚未连接。[两轮原始测量与断言结果](evidence/acceptance.json)

## 构建与动态验收

|项目|执行结果与证据|
|---|---|
|环境|Windows 11、Ubuntu 22.04.5、Humble、Fortress 6.18、WSLg 和 OpenGL 经命令检查。系统包安装后 dpkg --audit 为空。[环境实测](environment.md)|
|世界与包|Fortress 自带 shapes.sdf 完成 40 步。check_urdf 成功解析车体，ign sdf -p 实际完成 URDF → SDF 转换。ign sdf -k 分别验证车体和室内世界。四个 ament_cmake 包全部 Colcon 编译成功。|
|静态和单元|6 项 Python 工程检查通过。C++17 单元测试覆盖启动零速、正负限幅、所有 Twist 分量的 NaN/Inf、500 ms 边界、时钟停滞与回拨后的新样本门控。Colcon 汇总 2 条通过、0 失败，分别是同一单元程序的 CTest 和 ament XML 记录。|
|启动和进程范围|默认 Launch 自动生成 rk_rover。另用世界名 alternate_lab，实测生成于 (−1.100, 0.250)，偏航 0.420 rad，对应世界 /clock 正常。重复启动被拦截，两次停止后同机另一个 ROS listener 仍存活。|
|落地与物理运动|静置 1 仿真秒的两次 ECM 位姿差小于 5 mm，地面高度小于 15 mm，俯仰、横滚均小于 0.04 rad。实际世界前进 0.117 m、后退 -0.119 m，左右转 0.604 / -0.608 rad。|
|碰撞|车体从 x=4.52 m 向东墙持续行驶。两次 Gazebo 世界位姿为 x=4.72500、4.72500 m，与东墙内表面 x=4.90 m 和半车长 0.175 m 一致。|
|传感器内容|接收到 640×480 RGB8，校验数据长度、像素差异以及转向前后画面变化。内参 fx=554.26、fy=554.26、cx=320、cy=240。360 束中 339 束为有效障碍回波。静止 IMU z 加速度 9.819 m/s²，旋转中陀螺仪符号正确。两轮实际位置、速度字段与运动方向均通过。|
|桥、时钟与 TF|以 ign topic -l/-i 实查 9 条 Transport 规则，ROS 端检查接口类型、QoS、测量时间戳和 frame_id。单一 /clock、Transient Local 的 /tf_static，以及从 odom 到全部 8 个子坐标系的路径均通过。额外运行 tf2_echo 和 view_frames。[实测 TF 图](evidence/tf.pdf)|
|控制与遥控|真实 teleop 节点在伪终端收到 i 和 k，观测到 0.120 m/s 及停车。超限输入经保护限制到 0.3 m/s、−1.0 rad/s，非法数值立即清空目标。零速、静默超时、重新发令、暂停期间持续发令、恢复后等待新指令均通过。|
|可视化与调试|WSLg 实际显示完整实验室。RViz2 全局状态 OK，模型、TF、扫描、前置画面、轮里程计同时显示。地图和路径默认关闭。WSL 的 GDB 通过项目调试包装脚本在 control_guard 的 main 断下。[Gazebo 窗口](evidence/gazebo.png) · [RViz2 窗口](evidence/rviz.png)|
|本机 DDS|Humble 官方 talker/listener 连续收到序号。WSL 上的 UDP multicast receive 收到 send 的 Hello World，使用 mirrored 网卡。这些数据来自同一台电脑。|

## 频率与性能

频率列顺序为墙钟 Hz / 仿真秒 Hz。mock 在传感器就绪后预热 1.5 仿真秒，再采集 5 墙钟秒。相机 Best Effort 接收帧率随订阅者负载变化。控制保护的接收频率单独采集 1.5 墙钟秒。

|话题|配置目标|关闭客户端|Gazebo GUI + RViz2|
|---|---:|---:|---:|
|/camera/image_raw|10|9.79 / 9.79|8.98 / 8.98|
|/camera/camera_info|10|10.00 / 10.00|10.00 / 10.00|
|/scan|10|9.99 / 10.00|10.01 / 10.00|
|/imu|50|49.99 / 49.99|49.99 / 49.99|
|/odom|30|29.99 / 29.99|29.99 / 29.99|
|/joint_states|随物理步|299.88 / 299.94|299.83 / 299.94|
|/sim/cmd_vel_safe|20 墙钟|19.29 墙钟|19.26 墙钟|

|指标|关闭客户端|Gazebo GUI + RViz2|
|---|---:|---:|
|Gazebo WorldStatistics 实时因子|0.9998|1.0000|
|/clock 增量 / 墙钟增量|0.9992|0.9991|
|图像有效载荷 MB/s|9.02|8.28|
|仿真进程合计 CPU，100% 为一个逻辑核|167.5%|599.9%|
|仿真进程 RSS 之和，MiB|604|1366|
|首次前进命令至里程计超过 0.04 m/s|39.5 ms|35.0 ms|
|最后一次命令至里程计停车阈值|590.4 ms|587.3 ms|

CPU 由 /proc 的用户态与内核态 tick 在另一个 3 s 窗口内求和，样本包括 Launch、Gazebo、桥和 ROS 节点，GUI 模式亦包括两个客户端。RSS 求和会重复计算共享页。图像带宽按接收帧数乘每帧 921600 B 计算。控制延迟是本机 ROS 往返观测，停车阈值为线速绝对值低于 0.018 m/s 且角速绝对值低于 0.06 rad/s。以上是两次短窗口测量，最佳值、最坏值和真实板端链路延迟仍待长期测量。

同一无客户端实例另用 Humble 的 `ros2 topic hz /scan --window 40 --wall-time` 和 `ros2 topic bw /camera/image_raw --window 40` 订阅 8 秒，最后窗口分别为 9.534 Hz 和 7.69 MB/s。以上 CLI 与 mock 的采样窗口和订阅开销不同。

## 回拨与进程故障

- 时钟回拨后保护节点立即发布零速。无客户端轮次，在新时钟 1.40 s 时，IMU 的最后时间戳仍为 59.88 s。此时发送新速度，实测保护输出持续为零。三类新的传感器样本到达后，静默期间仍停车，再发送新命令后观测到 0.090 m/s。Fortress 会等待回拨前的传感器更新周期。需要从初始位姿立即开始新实验时，可停止并重新启动实例。
- 在隔离实例运动中分别向 control_guard 和 parameter_bridge 注入 SIGSTOP。超过 500 ms 后的两次世界位姿采样间，车体分别又移动 0.167 m、0.159 m。恢复进程后，里程计回到停车阈值。SIGKILL 验证在再次运动时执行，Launch 结束整组仿真，检查该分区无残留进程。执行器内部独立超时仍是后续轮控实验的必要设计。
- 初次在 D3D12 GL 4.2 启动 Ogre2 时服务端和客户端均抛出纹理复制异常。两次交付验收均由默认 auto 模式选择 Gazebo 的 llvmpipe。初版 4 ms 步长下实测里程计约 27.78 Hz，改为 3.334 ms 后达到约 30 Hz。启动顺序改为暂停加载并生成模型，再启动物理时钟，消除了启动期间测量调度追赶的突发。

## 复现与边界

在工程根目录运行 `./scripts/run_tests.sh` 或 `./scripts/run_tests.sh --gui`。每组测试有超时，JSON、Transport 信息、仿真日志保存在 .run/results 的时间目录。两轮验收目录名分别为 `20261127-122201-721371` 和 `20261127-121923-578600`。原始数值保存在上方证据文件中。

真实 RK3576 的 BSP、ARM64 依赖、跨机发现、LAN 图像吞吐、NPU 推理、SLAM、Nav2 和轮级 PID 均待对应阶段验证。[板端操作](rk3576_integration.md) · [扩展接口与验收顺序](architecture.md)
