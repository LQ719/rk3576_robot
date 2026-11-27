# RK3576 与 WSL2 联调

板卡系统、厂商 BSP、RKNN Runtime 与 ARM64 ROS 包的状态待现场确认。先在板上读取 `cat /etc/os-release`、`uname -a`、`uname -m`、`dpkg --print-architecture`（Debian 系）和厂商 NPU Runtime 版本。核对厂商 SDK 兼容矩阵后选择部署方式。

## 双向验证

1. Windows 运行 `wsl -l -v`，WSL 运行 `wslinfo --networking-mode`、`ip -br address`、`ip route`。在板上找出实际 LAN 地址。用 `ip route get 对端IP` 及双向 ping 检查路由。SSH 只验证相应 TCP 连接。
2. 两端进入已确认兼容的 ROS 环境，设置 ROS_DOMAIN_ID=20、RMW_IMPLEMENTATION=rmw_fastrtps_cpp，并 unset ROS_LOCALHOST_ONLY。若 ros2 daemon 使用旧环境，在对应环境中重启自己的 daemon。
3. WSL 运行 `ros2 multicast receive`，板上运行 `ros2 multicast send`。交换两端再做一次。
4. PC 运行 `ros2 run demo_nodes_cpp talker`，板运行 `ros2 run demo_nodes_cpp listener`，验证连续序号。停止两个进程，交换 talker/listener 再测一次。
5. PC 启动仿真，板端核对话题、Best Effort 数据、仿真时钟和 TF。控制发布者保持唯一，在开阔区域使用 mock 或低速遥控，观察移动与停止。

```bash
source /opt/ros/humble/setup.bash
source scripts/dds_env.sh
ros2 topic list -t
ros2 topic info -v /camera/image_raw
ros2 topic echo /scan --once --qos-reliability best_effort --field header
ros2 topic echo /imu --once --qos-reliability best_effort --field header
ros2 topic echo /clock --once --qos-reliability best_effort
ros2 run tf2_ros tf2_echo odom laser_link
python3 tools/mock_rk3576.py --json /tmp/rk3576-interface-test.json
```

mock 的 JSON 记录墙钟/仿真秒频率及发令端观测到的里程计响应时间。640×480×3×10 约为 9.216 MB/s，即 73.728 Mbit/s 图像载荷。以太网、RTPS 分片和重传影响实际吞吐。板端应重测丢帧与负载。单向延迟需同步两台主机的墙钟。

## 发现失败时

- 检查 mirrored 网络、网卡、Wi-Fi 客户端隔离和 VPN，核对 Windows、Hyper-V 和 Linux 防火墙。其他机器采用 NAT 时，可在用户授权后按微软文档配置 `[wsl2]` 下的 `networkingMode=mirrored`。重启 WSL 会影响同机其他发行版。按实际网卡、对端地址和域限定所需 UDP 流量。[WSL 网络](https://learn.microsoft.com/en-us/windows/wsl/networking)
- 配置 Fast DDS SIMPLE 的初始单播 Peer。两端各生成一份 XML，将 PEER_IP 设为对端实际可达的 IPv4。防火墙仍需允许发现和用户数据。域 20 默认 RTPS 基端口为 12400，具体单播端口随参与者 ID 增加。[Fast DDS Initial Peers](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/discovery/simple.html)
- 需要集中发现时，在可达主机用 `fastdds discovery --help` 检查 CLI 参数，再运行 `fastdds discovery -i 0 -l "$SERVER_IP" -p 11811`。两端启动 ROS 节点前设置 `export ROS_DISCOVERY_SERVER="$SERVER_IP:11811"`。CLI 图查询可按 Humble 文档配置 Super Client，用户数据仍需端点间可达。[Humble Discovery Server](https://docs.ros.org/en/humble/Tutorials/Advanced/Discovery-Server/Discovery-Server.html)
- 上述路径均经抓包确认不可用时，再评估独立 TCP 桥及其消息契约、重连、流控和执行端超时。

```bash
# 设置 PEER_IP 后，在工程根目录执行
mkdir -p .run
sed "s/@PEER_IPV4@/${PEER_IP:?请设置对端IPv4}/" config/fastdds-peers.xml.in > .run/fastdds-peers.xml
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/.run/fastdds-peers.xml"
```

每次只试一种发现方式。退出临时设置可执行 `unset FASTRTPS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER`，重新启动要测试的进程。
