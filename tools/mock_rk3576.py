#!/usr/bin/env python3
"""PC 或具备 Humble 的 ARM64 上的接口验收，仅发布 /cmd_vel。"""
import argparse
from collections import defaultdict, deque
import json
import math
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan

TYPES = {"/camera/image_raw": Image, "/camera/camera_info": CameraInfo, "/scan": LaserScan,
         "/imu": Imu, "/odom": Odometry, "/joint_states": JointState}


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def angle_delta(before, after):
    # 把跨越 ±π 的航向变化折回最短有符号转角，保留左右转的方向。
    return math.atan2(math.sin(after - before), math.cos(after - before))


class MockBoard(Node):
    def __init__(self):
        super().__init__("mock_rk3576", parameter_overrides=[Parameter("use_sim_time", value=True)])
        # 图像等大消息只留最新一帧，频率统计另存有界的时间戳序列。
        self.latest = {}
        self.samples = defaultdict(lambda: deque(maxlen=3000))
        self.clock = None
        self.clock_resets = 0
        self.last_send_wall = None
        # Best Effort 订阅可接收本工程的传感器数据，也可匹配可靠发布的轮反馈。
        for topic, cls in TYPES.items():
            self.create_subscription(cls, topic, lambda msg, t=topic: self.receive(t, msg),
                                     qos_profile_sensor_data)
        self.create_subscription(Clock, "/clock", self.receive_clock,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.cmd = self.create_publisher(Twist, "/cmd_vel", QoSProfile(depth=1))

    def receive(self, topic, msg):
        # 同时保存本机单调接收时刻和消息携带的仿真采样时刻，供两种频率统计使用。
        self.latest[topic] = msg
        self.samples[topic].append((time.monotonic(), seconds(msg.header.stamp)))

    def receive_clock(self, msg):
        new = seconds(msg.clock)
        if self.clock is not None and new < self.clock:
            self.clock_resets += 1
        self.clock = new

    def publish(self, linear=0., angular=0.):
        t = Twist()
        t.linear.x, t.angular.z = float(linear), float(angular)
        self.last_send_wall = time.monotonic()
        self.cmd.publish(t)

    def until(self, predicate, timeout=15, command=None):
        # 等待期间继续处理 ROS 回调。提供 command 时每 50 ms 尝试重发，默认静默。
        start = next_send = time.monotonic()
        while not predicate():
            now = time.monotonic()
            if now - start > timeout:
                raise TimeoutError(f"等待条件超时 ({timeout}s)，收到 {sorted(self.latest)}")
            if command is not None and now >= next_send:
                self.publish(*command)
                next_send = now + 0.05
            rclpy.spin_once(self, timeout_sec=0.015)

    def wait_wall(self, duration, cmd=None):
        end = time.monotonic() + duration
        self.until(lambda: time.monotonic() >= end, duration + 2, cmd)

    def drive(self, duration, cmd=None):
        # 先消费可能积压的最后一帧，再等时钟实际前进，避免把同步服务期间的时间计作运动。
        last = self.clock
        self.until(lambda: self.clock != last, 5, cmd)
        latest = self.clock
        self.until(lambda: self.clock > latest, 5, cmd)
        end = self.clock + duration
        self.until(lambda: self.clock >= end, max(12, duration * 8), cmd)

    def ready(self, timeout):
        # 既要收到各路测量与时钟，也要发现控制入口的订阅者，再开始闭环实验。
        self.until(lambda: len(self.latest) == len(TYPES) and self.clock is not None
                   and self.cmd.get_subscription_count() > 0, timeout)

    def pose(self):
        pose = self.latest["/odom"].pose.pose
        return pose.position.x, pose.position.y, yaw(pose.orientation)

    def stopped(self):
        # 通过里程计反馈判断停车，容差允许底盘静止时的微小残余速度。
        v = self.latest["/odom"].twist.twist
        return abs(v.linear.x) < 0.018 and abs(v.angular.z) < 0.06


def measure(node):
    # 同一段墙钟采样窗口内，用接收时刻算吞吐，用消息时标算每仿真秒采样数。
    start = time.monotonic()
    sim_start = node.clock
    node.wait_wall(5)
    rates = {}
    for topic in TYPES:
        sample = [(w, s) for w, s in node.samples[topic] if w >= start]
        require(len(sample) >= 3, f"{topic} 收到不足三个样本")
        walls, stamps = zip(*sample)
        require(stamps[-1] > stamps[0] and all(b >= a for a, b in zip(stamps, stamps[1:])),
                f"{topic} 时间戳异常")
        rates[topic] = {"n": len(sample), "wall_hz": (len(sample)-1)/(walls[-1]-walls[0]),
                        "sim_hz": (len(sample)-1)/(stamps[-1]-stamps[0])}
    # 图像带宽按实际收到的像素载荷计算，单位为十进制 MB/s。
    return {"rates": rates, "clock_rtf": (node.clock-sim_start)/(time.monotonic()-start),
            "image_payload_MB_s": rates["/camera/image_raw"]["wall_hz"] *
                                  len(node.latest["/camera/image_raw"].data) / 1e6}


def validate_sensors(node, result, p):
    # 针孔相机的水平视场和图宽决定像素焦距，用它独立核对 CameraInfo。
    width, height = p["camera_width"], p["camera_height"]
    focal = width/(2*math.tan(p["camera_hfov"]/2))
    image = node.latest["/camera/image_raw"]
    info = node.latest["/camera/camera_info"]
    require((image.width, image.height, image.encoding) == (width, height, "rgb8"), "RGB 格式或尺寸异常")
    require(image.step == width*3 and len(image.data) == image.step*height, "RGB 数据长度异常")
    require(len(set(image.data[::59])) > 8, "渲染图像纹理不足")
    require((info.width, info.height) == (width, height) and
            all(math.isclose(info.k[i], focal, rel_tol=0.03) for i in (0, 4)) and
            abs(info.k[2]-width/2) <= 1 and abs(info.k[5]-height/2) <= 1, f"内参异常 {info.k}")
    scan = node.latest["/scan"]
    hits = [r for r in scan.ranges if math.isfinite(r) and scan.range_min <= r <= scan.range_max]
    count, fov = p["laser_samples"], p["laser_fov"]
    # 整圆首尾是同一方向，N 束等分圆周。扇形扫描包含两端，只有 N−1 个间隔。
    step = fov/(count if math.isclose(fov, math.tau, rel_tol=1e-12) else count-1)
    require(len(scan.ranges) == count and abs(scan.angle_increment-step) < 1e-5
            and abs(scan.angle_min-p["laser_angle_min"]) < 1e-5
            and abs(scan.angle_max-(p["laser_angle_min"]+step*(count-1))) < 1e-5
            and abs(scan.range_min-p["laser_min"]) < 0.001 and abs(scan.range_max-p["laser_max"]) < 0.01
            and len(hits) > count/4 and max(hits)-min(hits) > 0.5, "雷达角度、量程或障碍物数据异常")
    imu = node.latest["/imu"]
    q = imu.orientation
    require(abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) < 0.03
            and 9.3 < imu.linear_acceleration.z < 10.3, "静止 IMU 姿态或重力响应异常")
    joints = node.latest["/joint_states"]
    require(set(joints.name) == {"left_wheel_joint", "right_wheel_joint"} and
            len(joints.position) == len(joints.velocity) == 2, "双轮状态不完整")
    frames = {"/camera/image_raw": "camera_optical_frame", "/camera/camera_info": "camera_optical_frame",
              "/scan": "laser_link", "/imu": "imu_link", "/odom": "odom"}
    # 核对测量所属坐标系及其与 /clock 的时间差，板端可据此在采样时刻查询 TF。
    for topic, frame in frames.items():
        msg = node.latest[topic]
        require(msg.header.frame_id == frame, f"{topic} frame_id={msg.header.frame_id}，预期 {frame}")
        require(abs(seconds(msg.header.stamp) - node.clock) < 0.65, f"{topic} 偏离 /clock")
    require(node.latest["/odom"].child_frame_id == "base_link", "odom child_frame_id 异常")
    for topic, target in {"/camera/image_raw": p["camera_fps"], "/camera/camera_info": p["camera_fps"],
                          "/scan": p["laser_hz"], "/imu": p["imu_hz"], "/odom": p["odom_hz"]}.items():
        hz = result["rates"][topic]["sim_hz"]
        require(target * 0.65 <= hz <= target * 1.18, f"{topic} 仿真秒频率 {hz:.2f}")
    result.update(camera_k=list(info.k), scan_hits=len(hits), scan_min_m=min(hits),
                  imu_accel_z=imu.linear_acceleration.z,
                  imu_gyro_covariance=list(imu.angular_velocity_covariance))


def exercise(node, result):
    require(node.stopped(), "启动时里程计报告运动")
    start = node.pose()
    before_image = bytes(node.latest["/camera/image_raw"].data[::113])
    start_wall = time.monotonic()
    node.until(lambda: node.latest["/odom"].twist.twist.linear.x > 0.04, 5, (0.12, 0.))
    result["command_to_odom_ms"] = (time.monotonic()-start_wall)*1000
    node.drive(1.0, (0.12, 0.))
    x, y, head = node.pose()
    # 把里程计位移投影到开始行驶时的车头方向，任意初始偏航下都可判断前进或倒退。
    result["forward_m"] = (x-start[0])*math.cos(start[2]) + (y-start[1])*math.sin(start[2])
    require(result["forward_m"] > 0.07 and min(node.latest["/joint_states"].velocity) > 1,
            "前进位移或轮速方向异常")
    node.drive(1.0, (-0.10, 0.))
    xr, yr, _ = node.pose()
    result["reverse_m"] = (xr-x)*math.cos(head) + (yr-y)*math.sin(head)
    require(result["reverse_m"] < -0.05, "后退位移异常")
    node.drive(0.4, (0., 0.))
    require(node.stopped(), "零指令后仍运动")
    for sign in (1, -1):
        heading = node.pose()[2]
        node.drive(1.0, (0., sign*0.55))
        delta = angle_delta(heading, node.pose()[2])
        gyro = node.latest["/imu"].angular_velocity.z
        result["left_rad" if sign == 1 else "right_rad"] = delta
        require(delta*sign > 0.3 and gyro*sign > 0.25, f"旋转方向或 IMU 反馈异常 {delta}, {gyro}")
        if sign == 1:
            require(before_image != bytes(node.latest["/camera/image_raw"].data[::113]),
                    "转向前后的图像完全相同")
    # 从最后一次发令起保持静默，以里程计进入停车阈值的时刻测量超时保护的端到端响应。
    node.drive(0.6, (0.12, 0.))
    silence = node.last_send_wall
    node.until(node.stopped, 2.5)
    result["silence_to_odom_stop_ms"] = (time.monotonic()-silence)*1000
    after = node.pose()
    node.drive(0.35)
    require(math.dist(node.pose()[:2], after[:2]) < 0.015, "超时后发生位移")
    node.drive(0.4, (0.1, 0.))
    require(node.latest["/odom"].twist.twist.linear.x > 0.06, "新指令未恢复控制")
    node.drive(0.4, (0., 0.))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=75)
    parser.add_argument("--json", type=Path)
    parser.add_argument("--robot-config", type=Path, help="机器人 YAML，可覆盖工程默认值")
    opts, ros_args = parser.parse_known_args()
    local = Path(__file__).resolve().parents[1] / "simulation_ws/src/robot_description/config/robot.yaml"
    if local.is_file() or opts.robot_config:
        import yaml  # 单文件板端默认验收仍只依赖 ROS 和 Python 标准库。
    if local.is_file():
        expected = yaml.safe_load(local.read_text())
    else:
        # 单文件复制到开发板时仍可独立验收出厂接口，无需安装电脑端描述包。
        expected = dict(camera_width=640, camera_height=480, camera_hfov=math.pi/3, camera_fps=10,
                        laser_samples=360, laser_fov=math.tau, laser_angle_min=-math.pi,
                        laser_min=0.12, laser_max=8., laser_hz=10, imu_hz=50, odom_hz=30)
    if opts.robot_config:
        expected.update(yaml.safe_load(opts.robot_config.read_text()))
    rclpy.init(args=ros_args)
    node = MockBoard()
    result = {}
    try:
        node.ready(opts.timeout)
        node.drive(1.5)  # 等待渲染管线和 DDS 接收队列稳定，再开始统计。
        result.update(measure(node))
        validate_sensors(node, result, expected)
        exercise(node, result)
        result["passed"] = True
    finally:
        # 中途断言失败也发出零速，并输出到失败点为止已经采集到的指标。
        node.publish()
        if opts.json:
            opts.json.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
