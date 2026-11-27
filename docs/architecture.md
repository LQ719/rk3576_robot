# 仿真架构

电脑运行物理、渲染、桥、TF 与控制保护。mock_rk3576 是普通 ROS 订阅者，仅由 /cmd_vel 改变仿真状态。验收另外读取 Gazebo ECM 中的车体位姿，可观察到轮滑与碰撞。

```text
Gazebo → RGB / 雷达 / IMU / 双轮测量 / 时钟 → 单向桥 → DDS → RK3576
Gazebo DiffDrive ← Transport Twist ← 桥 ← /sim/cmd_vel_safe ← control_guard ← /cmd_vel
joint_states + URDF → robot_state_publisher → 轮子 TF、固定 TF → RViz2 / RK3576
双轮积分 → odom 与 odom → base_link 的 TF → RViz2 / RK3576
```

## 车体和世界

robot_description/config/robot.yaml 集中设置几何、质量、摩擦和传感器。Gazebo 通过 ros_gz_sim create 接收 RSP 发布的同一份 URDF。SDFormat 合并固定结构，RViz 保留 URDF 连杆名称。ignition_frame_id 显式指定传感器帧。世界使用 SDF 1.8。生成器在启动时从 indoor_lab.yaml 展开建筑和家具，在构建时从同一来源导出原生世界和模型，通过 IGN_GAZEBO_RESOURCE_PATH 解析本地资源。[配置与生成路径](customization.md)

车体长 0.35 m、宽 0.28 m、高 0.12 m。驱动轮半径 0.05 m、宽 0.035 m、轮距 0.32 m。质心后移 32 mm，落在两轮和尾部支撑球的支撑三角形内。低摩擦球等效万向支撑。初始离地 3 mm，给接触求解器留出落地间隙。默认世界坐标 (−3.4, 0)，朝 +X。走廊北侧两个房间各有门，南侧是工作间。桌椅、柜体、纸箱和瓶子均有本地几何与碰撞模型。相机可见的几何目标能否由照片训练的模型识别，需要测试。

物理步长 3.334 ms（约 300 步/秒），使 10/30/50 Hz 各周期接近整数物理步数，目标实时因子 1。Ogre2 渲染相机与 GPU LiDAR，场景关闭阴影。gui:=false 关闭客户端，服务端需要可用的 Ogre2 上下文。

## 启动与控制

顶层 Launch 展开 Xacro，启动 RSP 和保护节点。子 Launch 启动 Fortress、桥接和生成脚本。脚本等待指定世界的 create 和 scene/info 两个服务，发送生成请求，再确认 Scene 确实包含 rk_rover，最后启动物理时钟，避免传感器追赶生成前的时间。自定义 SDF 的世界名由文件读取，须提供 Physics、UserCommands、SceneBroadcaster、Imu、Sensors 系统。

control_guard 逐项检查 Twist 的六个分量，异常值清空缓存。差速驱动使用 linear.x 和 angular.z，默认限幅 0.3 m/s 和 1 rad/s。20 Hz 墙钟回调在 500 ms 指令期限届满时输出零速。实际停车还受调度、桥和物理更新影响。/clock 停止前进超过 250 ms 或时间回拨时清空缓存。普通暂停恢复后需要新指令。时间回拨时立即发布零速并锁住输入，待 CameraInfo、LaserScan、Imu 都出现属于新时间线的样本再重新接收 Twist。reset_sensor_max_age_ms 默认 500 ms，同时限制样本距仿真时钟的偏差及接收墙钟年龄。回拨期间到达的速度不会缓存。短暂停顿中尚在有效期内的命令按其时效处理。Twist 缺少源时间戳，命令期限从本机接收开始。跨主机来源时效可由上游带戳仲裁器处理。

保护节点或桥退出会触发 Launch 关闭整个实例。进程挂起、调度停顿与进程退出的实际行为见 [测试报告](test_report.md)。DiffDrive 缓存最后速度，执行端丢失更新时可能持续运动。需要覆盖执行端故障时，在仿真执行器及未来真实驱动器分别实现本地命令租期。当前控制源须独占 /cmd_vel。DDS 话题名本身不提供访问控制。

## 分阶段扩展

|模块|接入点|首个验收|
|---|---|---|
|SLAM Toolbox|/scan、/clock 和 TF，发布 /map 及 map → odom|走过两个房间，重访并保存地图|
|Humble Nav2|地图、里程计、TF、/scan，发布 /plan，速度交给仲裁器|确保定位或 SLAM 独占 map → odom，验证路径与停车|
|OpenCV、YOLO、RKNN|使用 RGB8、内参和仿真时间戳，在板上预处理、推理并驱动状态机|核验 BSP、Runtime 和模型，测板端帧率、实际识别和延迟|
|速度仲裁|Nav2、键盘、视觉各用单独输入，仲裁节点独占 /cmd_vel|定义优先级、超时、停机权，测试切换|
|独立轮速及 PID|独立配置停用 DiffDrive 的双轮写入，选择已验证的 Fortress ign_ros2_control 或关节命令系统|目标分别为 (v−ωb/2)/r、(v+ωb/2)/r，单位 rad/s。按关节名称读取实际轮速，验证阶跃、饱和与失联停车|

轮级方案需定义双轮 velocity 或 effort 命令接口和 position/velocity 状态接口，移交里程计及其 TF 的唯一发布权。以 effort 模拟时需另建电机及减速器模型。当前 DiffDrive 是仿真速度执行器。
