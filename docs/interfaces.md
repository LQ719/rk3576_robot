# 电脑端与 RK3576 的接口

默认域为 20，默认 RMW 为 rmw_fastrtps_cpp。配置目标以仿真秒计。实测窗口、墙钟频率和故障行为见 [测试报告](test_report.md)。

|ROS 话题|ROS 消息|Gazebo Transport 话题 · ignition.msgs 类型|方向与职责|ROS QoS|
|---|---|---|---|---|
|/camera/image_raw|sensor_msgs/msg/Image|/camera/image_raw · Image|PC → 板，RGB8|Best Effort，深度 2|
|/camera/camera_info|sensor_msgs/msg/CameraInfo|/camera/camera_info · CameraInfo|PC → 板，内参|Best Effort，2|
|/scan|sensor_msgs/msg/LaserScan|/scan · LaserScan|PC → 板，平面扫描|Best Effort，5|
|/imu|sensor_msgs/msg/Imu|/imu · IMU|PC → 板，惯性测量|Best Effort，5|
|/odom|nav_msgs/msg/Odometry|/odom · Odometry|PC → 板，轮编码器积分|Reliable，5|
|/joint_states|sensor_msgs/msg/JointState|/joint_states · Model|PC → 板及 RSP，双轮位置与速度|Reliable，5|
|/clock|rosgraph_msgs/msg/Clock|/world/世界名/clock · Clock|PC → 所有仿真节点，唯一时钟|Best Effort，1|
|/tf|tf2_msgs/msg/TFMessage|/model/rk_rover/odom_tf · Pose_V|差速桥发布 odom → base_link，RSP 发布轮关节|Reliable，桥深度 30|
|/tf_static|tf2_msgs/msg/TFMessage|由 RSP 计算|RSP → 所有节点，固定安装位姿|Reliable、Transient Local|
|/cmd_vel|geometry_msgs/msg/Twist|ROS 控制入口|板、键盘或测试程序 → control_guard|Reliable，1，Volatile|
|/sim/cmd_vel_safe|geometry_msgs/msg/Twist|/model/rk_rover/cmd_vel · Twist|control_guard → 桥 → DiffDrive|Reliable，1，Volatile|

其余表项使用 Volatile。订阅 Best Effort 发布者时，接收方也选 Best Effort。JointState.name 标识左右关节，消费端用名称索引 position（rad）与 velocity（rad/s）。相机两条消息可按仿真时间戳配对。Humble 桥使用 gz_topic_name、gz_type_name、direction 及队列字段，QoS 策略通过单独的 ROS 参数 qos_overrides 设置。[Humble 桥实现](https://github.com/gazebosim/ros_gz/tree/humble/ros_gz_bridge)

## 坐标与时间

```text
odom                          双轮积分的局部参考系
└── base_link                 轮轴中点在地面的投影，x 前、y 左、z 上
    ├── left_wheel_link       动态关节
    ├── right_wheel_link      动态关节
    ├── caster_link           固定低摩擦支撑球
    ├── imu_link
    ├── laser_link
    └── camera_link           相机外壳
        └── camera_optical_frame   镜头光心，z 前、x 右、y 下
```

/odom.header.frame_id 为 odom，child_frame_id 为 base_link。摄像头两种消息使用 camera_optical_frame，LaserScan 使用 laser_link，Imu 使用 imu_link。JointState 依靠关节名称。Gazebo 世界位置是物理真值，odom 在机器人起点建立局部坐标，碰撞和打滑时两者可分离。未来 SLAM Toolbox 或定位节点独占 map → odom。[REP-103](https://www.ros.org/reps/rep-0103.html) · [REP-105](https://www.ros.org/reps/rep-0105.html)

/clock 取自所选世界。板上处理仿真数据的节点也设 use_sim_time=true。控制保护使用 steady_clock 定时。默认相机为 640×480、水平视场约 60°。默认雷达每圈 360 个独立角度，从 −180° 到 +179°，间隔 1°。IMU 三轴角速度和线加速度的模拟高斯噪声标准差分别为 0.002 rad/s 和 0.02 m/s²。保留桥接原始协方差，Imu 中全零矩阵按 ROS 约定表示未知。真实测量精度需要独立标定。修改测量参数后，板端可按 CameraInfo 和 LaserScan 的实际字段处理数据。[传感器参数](customization.md)

## 联调检查

```bash
source /opt/ros/humble/setup.bash
source simulation_ws/install/setup.bash
source scripts/dds_env.sh
ign topic -l
ign service -l
ign topic -i -t /model/rk_rover/cmd_vel
ros2 topic info -v /cmd_vel
ros2 topic info -v /scan
ros2 topic info -v /clock
ros2 topic info -v /tf_static
ros2 run tf2_ros tf2_echo odom camera_optical_frame
ros2 run tf2_tools view_frames --ros-args -p use_sim_time:=true
```

view_frames 在当前目录产生文件，可在 .run 下运行。键盘控制用 `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true -p speed:=0.15 -p turn:=0.6`。按键方向见终端，短按后超时保护会停车。
