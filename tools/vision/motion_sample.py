#!/usr/bin/env python3
"""在正式世界的独立本地会话内，从三个合法出生点短程行驶并保存 ROS RGB 与里程计。"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

import cv2

from board_live import rgb_pixels, stamp

ROOT = Path(__file__).resolve().parents[2]


def drive(out, leg):
    import rclpy
    sys.path.insert(0, str(ROOT/"tools"))
    from mock_rk3576 import MockBoard
    rclpy.init()
    node = MockBoard()
    records = []
    try:
        node.ready(55)
        node.wait_wall(0.6)
        deadline = time.monotonic()+25
        while len(records) < 12:
            pubs = node.get_publishers_info_by_topic("/cmd_vel")
            if len(pubs) != 1 or pubs[0].node_name != node.get_name():
                raise RuntimeError("该隔离会话出现其他 /cmd_vel 源")
            node.wait_wall(0.10, (0.075, 0.035))
            msg, odom = node.latest["/camera/image_raw"], node.latest["/odom"]
            if time.monotonic() >= deadline:
                raise TimeoutError("未收到足够的运动 RGB 帧")
            if odom.twist.twist.linear.x < 0.035 or abs(stamp(odom)-stamp(msg)) > 0.25:
                continue
            if records and stamp(msg)-records[-1]["rgb_stamp"] < 0.18:
                continue
            name = f"{leg}_{len(records):02d}"
            img = cv2.cvtColor(rgb_pixels(msg), cv2.COLOR_RGB2BGR)
            if not cv2.imwrite(str(out/"images"/(name+".png")), img):
                raise IOError(name)
            records.append(dict(name=name, rgb_stamp=stamp(msg), frame_id=msg.header.frame_id, odom_stamp=stamp(odom),
                                odom_xy_yaw=node.pose(), velocity=odom.twist.twist.linear.x))
    finally:
        node.wait_wall(0.4, (0., 0.))
        node.destroy_node()
        rclpy.shutdown()
    (out/(leg+".json")).write_text(json.dumps(records, indent=2))


def sample(out):
    sys.path.insert(0, str(ROOT/"tests"))
    from runtime import simulation
    out.mkdir(parents=True)
    (out/"images").mkdir()
    for name, x, y, yaw in (("assembly", -4.05, 1.82, 0.72), ("storage", 1.2, 2.5, 0.10), ("hall", -0.2, 0.25, -0.28)):
        args = (f"spawn_x:={x}", f"spawn_y:={y}", f"spawn_yaw:={yaw}")
        with simulation(out, name, launch_args=args) as (_, env):
            subprocess.run([sys.executable, __file__, str(out), "--leg", name], env=env, check=True, timeout=90)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--leg", choices=["assembly", "storage", "hall"], help=argparse.SUPPRESS)
    args = p.parse_args()
    if args.leg:
        # 内部子进程只在 tests.runtime.simulation 创建的电脑本机分区内发令。
        import os
        if os.getenv("ROS_LOCALHOST_ONLY") != "1" or not os.getenv("IGN_PARTITION", "").startswith("rk3576_test_"):
            p.error("需要独立本机测试会话")
        drive(args.output.resolve(), args.leg)
    else:
        sample(args.output.resolve())
