#!/usr/bin/env python3
"""独立测试实例内的物理、时钟和 TF 验收。读 Gazebo 世界位姿，检验轮滑/碰撞。"""
import argparse
import json
import math
import os
import pty
import signal
from pathlib import Path
import re
import subprocess
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from mock_rk3576 import MockBoard, angle_delta, require, seconds  # noqa: E402


def ign(*args):
    return subprocess.run(["ign", *args], text=True, stdout=subprocess.PIPE,
                          check=True, timeout=8).stdout


def pose():
    # Transport 的每次 CLI 调用都会重新发现服务。仅重试只读查询，保留失败记录。
    for attempt in range(2):
        try:
            raw = ign("model", "-m", "rk_rover", "-p")
            rows = re.findall(r"^\s*\[([-+\d.eE ]+)\]\s*$", raw, re.MULTILINE)
            if len(rows) == 2:
                # ign model 分两行给出世界位置 (x, y, z) 和姿态 (roll, pitch, yaw)。
                return [float(s) for row in rows for s in row.split()]
        except subprocess.SubprocessError as exc:
            raw = str(exc)
        print(f"第 {attempt+1} 次世界位姿查询失败 {raw}", file=sys.stderr, flush=True)
    raise RuntimeError("连续两次无法读取 Gazebo 物理位姿")


def service(world, name, reqtype, request):
    # Transport 调用成功后还要核对服务端的布尔应答，才将世界操作视为生效。
    result = ign("service", "-s", f"/world/{world}/"+name, "--reqtype", "ignition.msgs."+reqtype,
                 "--reptype", "ignition.msgs.Boolean", "--timeout", "2500", "--req", request)
    require("data: true" in result, f"{name} 请求失败 {result}")


def keyboard_check(node):
    # 使用真实终端行规程，直接验证 Humble teleop 的 i、k 按键与里程计反馈。
    master, slave = pty.openpty()
    with os.fdopen(slave, "r+b", buffering=0) as tty:
        proc = subprocess.Popen(
            ["ros2", "run", "teleop_twist_keyboard", "teleop_twist_keyboard", "--ros-args",
             "-p", "use_sim_time:=true", "-p", "speed:=0.12"],
            stdin=tty, stdout=tty, stderr=tty, start_new_session=True)
        try:
            node.until(lambda: any(p.node_name == "teleop_twist_keyboard"
                                   for p in node.get_publishers_info_by_topic("/cmd_vel")), 6)
            deadline = time.monotonic() + 4
            while node.latest["/odom"].twist.twist.linear.x < 0.07:
                require(proc.poll() is None and time.monotonic() < deadline, "键盘 i 未驱动机器人")
                os.write(master, b"i")
                node.wait_wall(0.08)
            moving = node.latest["/odom"].twist.twist.linear.x
            os.write(master, b"k")
            node.until(node.stopped, 0.45)
            return moving
        finally:
            os.close(master)
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=2)


def physics(node, result, expect_gui=False):
    packages = Path(__file__).resolve().parents[1] / "simulation_ws/src"
    scene = yaml.safe_load((packages / "robot_gazebo/config/indoor_lab.yaml").read_text())
    robot = yaml.safe_load((packages / "robot_description/config/robot.yaml").read_text())
    guard = yaml.safe_load((packages / "robot_sim_control/config/control.yaml").read_text())["control_guard"]["ros__parameters"]
    world = scene["name"]
    tf = Buffer(node=node)
    listener = TransformListener(tf, node)
    safe = []
    node.create_subscription(Twist, "/sim/cmd_vel_safe",
                             lambda m: safe.append((time.monotonic(), m.linear.x, m.angular.z)), 5)
    # 丢弃订阅刚建立时的样本，再按本机接收间隔验证保护节点的墙钟输出频率。
    node.wait_wall(1.0)
    safe.clear()
    node.wait_wall(max(1.5, 4/guard["output_hz"]))
    result["safe_output_wall_hz"] = (len(safe)-1)/(safe[-1][0]-safe[0][0]) if len(safe) > 1 else 0
    require(0.85*guard["output_hz"] < result["safe_output_wall_hz"] < 1.15*guard["output_hz"], f"保护输出频率异常 {result}")
    if expect_gui:
        def rviz_subscribed():
            return all(any(s.node_name == "rviz2" for s in node.get_subscriptions_info_by_topic(t))
                       for t in ("/camera/image_raw", "/scan", "/odom", "/robot_description"))
        node.until(rviz_subscribed, 8)
        result["rviz_subscriptions"] = True
    frames = ["base_link", "caster_link", "left_wheel_link", "right_wheel_link", "imu_link",
              "camera_link", "camera_optical_frame", "laser_link"]
    node.until(lambda: all(tf.can_transform("odom", f, Time()) for f in frames), 8)
    result["tf_frames"] = frames
    # TF 连通性之外，再核对静态变换的持久性、测量的唯一发布者和速度链两端的 QoS。
    static = node.get_publishers_info_by_topic("/tf_static")
    require(len(static) == 1 and static[0].qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL,
            "静态 TF 的所有者或持久性错误")
    for topic in ("/clock", "/camera/image_raw", "/camera/camera_info", "/scan", "/imu"):
        pubs = node.get_publishers_info_by_topic(topic)
        require(len(pubs) == 1 and pubs[0].qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT,
                f"{topic} 发布者数量或 QoS 错误")
    for topic, owner in (("/cmd_vel", "control_guard"), ("/sim/cmd_vel_safe", "sim_bridge")):
        subs = node.get_subscriptions_info_by_topic(topic)
        peers = [s for s in subs if s.node_name == owner]
        require(len(peers) == 1 and peers[0].qos_profile.reliability == ReliabilityPolicy.RELIABLE,
                f"{topic} 控制订阅端点异常")
    require(safe and safe[-1][1:] == (0.0, 0.0), "保护输出初值异常")
    a = pose()
    node.drive(1.0)
    b = pose()
    require(abs(b[2]) < 0.015 and max(abs(b[3]), abs(b[4])) < 0.04
            and math.dist(a[:3], b[:3]) < 0.005, f"地面稳定性异常 {a}, {b}")
    result["rest_world_pose"] = b
    def move_then_read(cmd):
        # ign model 是同步服务。先处理积压的 /clock，再计时；停车稳定后读取真值。
        node.wait_wall(0.2, (0., 0.))
        node.drive(1.0, cmd)
        node.drive(0.35, (0., 0.))
        return pose()

    forward = move_then_read((0.12, 0.))
    reverse = move_then_read((-0.12, 0.))
    turned = move_then_read((0., 0.55))
    right = move_then_read((0., -0.55))
    result["world_motion"] = {"forward_x": forward[0]-b[0], "reverse_x": reverse[0]-forward[0],
                              "left_yaw": angle_delta(reverse[5], turned[5]),
                              "right_yaw": angle_delta(turned[5], right[5])}
    m = result["world_motion"]
    def along_heading(start, end):
        # 按起始车头方向投影世界位移，初始偏航改变后仍能判断前进和后退。
        return (end[0]-start[0])*math.cos(start[5]) + (end[1]-start[1])*math.sin(start[5])
    require(along_heading(b, forward) > 0.055 and along_heading(forward, reverse) < -0.05 and
            m["left_yaw"] > 0.18 and m["right_yaw"] < -0.18, f"物理运动方向/幅度异常 {m}")
    node.wait_wall(0.2)
    result["keyboard_forward_mps"] = keyboard_check(node)
    limits = (guard["max_linear"], -guard["max_angular"])
    excess = (3*limits[0], 4*limits[1])
    # 等本轮超限输入首次出现在保护输出，再检查整个观测窗口中的速度。
    first = len(safe)
    node.until(lambda: len(safe) > first and safe[-1][1:] == limits, 3, excess)
    node.drive(0.3, excess)
    require(safe[-1][1:] == limits, f"限幅错误 {safe[-1]}")
    require(all(abs(v) <= limits[0] and abs(w) <= -limits[1] for _, v, w in safe[first:]),
            "限幅观测窗口出现越界输出")
    result["safe_limits"] = list(safe[-1][1:])
    # 检测未使用的 Twist 分量中的 NaN，也须立即停车。
    invalid = Twist()
    invalid.angular.x = math.nan
    node.cmd.publish(invalid)
    node.until(lambda: safe[-1][1:] == (0., 0.), 0.4)
    node.until(lambda: safe[-1][1] > 0.05, 2, (0.10, 0.))
    invalid.angular.x = math.inf
    node.cmd.publish(invalid)
    node.until(lambda: safe[-1][1:] == (0., 0.), 0.4)
    result["invalid_values_rejected"] = ["NaN", "Inf"]
    node.drive(0.5, (0.15, 0.))
    # 暂停时持续发令，单独触发时钟停滞条件。恢复后先静默，检查是否重放暂停中的指令。
    service(world, "control", "WorldControl", "pause: true")
    node.wait_wall(0.7, (0.15, 0.))
    paused = node.clock
    node.wait_wall(0.20, (0.15, 0.))
    require(node.clock == paused and safe[-1][1:] == (0., 0.), "暂停时仍允许速度")
    paused_pose = pose()
    service(world, "control", "WorldControl", "pause: false")
    node.drive(0.5)
    require(node.stopped() and math.dist(pose()[:2], paused_pose[:2]) < 0.015, "恢复时执行了旧指令")
    node.until(lambda: node.latest["/odom"].twist.twist.linear.x > 0.06, 3, (0.10, 0.))
    result["resumed_new_cmd_mps"] = node.latest["/odom"].twist.twist.linear.x
    node.drive(0.35, (0., 0.))
    # 将本测试实例移至东墙前，保持前进指令并从物理引擎读取真实位姿。
    contact_x = scene["floor"]["size"][0]/2 - scene["walls"]["thickness"] - robot["body_length"]/2
    service(world, "set_pose", "Pose", f'name: "rk_rover" position: {{x: {contact_x-0.205} y: 0 '
            f'z: {robot["spawn_clearance"]}}} orientation: {{w: 1}}')
    node.drive(2.0, (0.25, 0.))
    wall = pose()
    node.drive(0.8, (0.25, 0.))
    wall2 = pose()
    require(abs(wall[0]-contact_x) < 0.055 and abs(wall[0]-wall2[0]) < 0.035,
            f"未在东墙前保持接触 {wall} {wall2}")
    result["wall_contact_x"] = [wall[0], wall2[0]]
    # 退离墙壁，在运动中使仿真时钟回拨。观察新的输出和物理位置。
    # 真值查询是阻塞调用，需要确认保护节点已经执行本轮后退指令，再测回拨。
    reverse_start = time.monotonic()
    node.until(lambda: safe[-1][0] >= reverse_start and safe[-1][1] < -0.1,
               4, (-0.14, 0.))
    node.drive(0.6, (-0.14, 0.))
    old_clock = node.clock
    before = node.clock_resets
    require(safe[-1][1] < -0.1, "回拨前机器人须处于受控后退状态")
    # 异步请求重置，等待服务发现期间继续发送。可区分回拨停车与普通 500 ms 超时。
    with subprocess.Popen(
            ["ign", "service", "-s", f"/world/{world}/control", "--reqtype", "ignition.msgs.WorldControl",
             "--reptype", "ignition.msgs.Boolean", "--timeout", "2500", "--req",
             "reset: {time_only: true} pause: false"], stdout=subprocess.PIPE, text=True) as reset:
        node.until(lambda: node.clock_resets > before, 6, (-0.14, 0.))
        reset_seen = time.monotonic()
        # 回拨前在 DDS 中排队的动态 TF 也属于旧时刻。重新订阅易失话题并清空缓存。
        listener.unregister()
        tf.clear()
        listener = TransformListener(tf, node)
        node.until(lambda: safe[-1][1:] == (0., 0.), 0.35)
        result["rewind_to_safe_zero_ms"] = (time.monotonic()-reset_seen)*1000
        reply, _ = reset.communicate(timeout=4)
        require("data: true" in reply, "Fortress 未确认回拨")
    node.wait_wall(0.4)
    after = pose()
    node.drive(0.5)
    require(math.dist(after[:2], pose()[:2]) < 0.015, "时钟回拨后继续执行旧指令")
    def current_tf():
        if not tf.can_transform("odom", "base_link", Time()):
            return False
        stamp = seconds(tf.lookup_transform("odom", "base_link", Time()).header.stamp)
        result["rewind_tf_and_clock_s"] = [stamp, node.clock]
        return abs(stamp-node.clock) < 0.4
    node.until(current_tf, 3)
    result["sensor_stamps_after_rewind"] = {name: seconds(msg.header.stamp)
                                            for name, msg in node.latest.items()}
    result["clock_after_rewind"] = node.clock
    sensors = ("/camera/camera_info", "/scan", "/imu")
    def new_sensor_epoch():
        # 既核对样本是在回拨后收到的，也核对消息时标与当前 /clock 足够接近。
        return all(node.samples[n][-1][0] >= reset_seen and
                   -0.04 <= node.clock - seconds(node.latest[n].header.stamp) < 0.35 for n in sensors)

    if not new_sensor_epoch():
        # 此版本在时钟再次到达回拨前的传感器更新周期时才恢复输出。
        start = len(safe)
        node.drive(0.45, (0.12, 0.))
        require(len(safe) > start and all(v == w == 0. for _, v, w in safe[start:]),
                "传感器仍停留在旧时间线时放行了指令")
        result["held_for_stale_sensors"] = True
    node.until(new_sensor_epoch, min(150, old_clock + 35))
    result["fresh_sensors_at_sim_s"] = node.clock
    node.wait_wall(0.3)
    require(node.stopped() and safe[-1][1:] == (0., 0.), "传感器恢复时重放了缓存指令")
    node.until(lambda: node.latest["/odom"].twist.twist.linear.x > 0.06, 4, (0.10, 0.))
    result["post_rewind_new_cmd_mps"] = node.latest["/odom"].twist.twist.linear.x
    node.drive(0.35, (0., 0.))
    result["clock_resets_seen"] = node.clock_resets
    result["passed"] = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--json", required=True, type=Path)
    parser.add_argument("--expect-gui", action="store_true")
    opts = parser.parse_args()
    rclpy.init()
    node = MockBoard()
    result = {}
    try:
        node.ready(65)
        physics(node, result, opts.expect_gui)
    finally:
        node.publish()
        opts.json.write_text(json.dumps(result, indent=2) + "\n")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
