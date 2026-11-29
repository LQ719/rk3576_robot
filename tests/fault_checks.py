#!/usr/bin/env python3
"""仅在验收程序私有 Transport 分区中测试进程挂起与退出。"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import time

import rclpy
from physics_checks import MockBoard, pose, require


def victim(name):
    # 只选当前用户、本轮分区中唯一的同名可执行文件，后续信号通过 pidfd 指向该进程。
    partition = os.environ["IGN_PARTITION"]
    require(partition.startswith("rk3576_test_") and os.environ.get("ROS_LOCALHOST_ONLY") == "1",
            "故障注入需要验收脚本的本机测试实例")
    marker = ("IGN_PARTITION="+partition).encode()
    matches = []
    for entry in Path("/proc").glob("[0-9]*"):
        try:
            if entry.stat().st_uid == os.getuid() and (entry / "exe").resolve(strict=True).name == name:
                if marker in (entry / "environ").read_bytes().split(b"\0"):
                    matches.append(int(entry.name))
        except (OSError, RuntimeError):
            continue
    require(len(matches) == 1, f"需要唯一的 {name}，找到 {matches}")
    return os.pidfd_open(matches[0])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("target", choices=["control_guard", "parameter_bridge"])
    parser.add_argument("--json", required=True, type=Path)
    opts = parser.parse_args()
    rclpy.init()
    node = MockBoard()
    fd = None
    result = {}
    try:
        node.ready(65)
        node.drive(0.7, (0.15, 0.))
        node.until(lambda: node.latest["/odom"].twist.twist.linear.x > 0.08, 3, (0.15, 0.))
        fd = victim(opts.target)
        signal.pidfd_send_signal(fd, signal.SIGSTOP)
        try:
            # 此段通过 Gazebo ECM 读位置，即使桥接挂起也有独立观测通道。
            time.sleep(0.65)
            a = pose()
            time.sleep(0.55)
            b = pose()
            # 此处记录挂起期间的残余行程。停车断言在 SIGCONT 恢复进程后执行。
            result["travel_after_timeout_m"] = math.dist(a[:2], b[:2])
        finally:
            signal.pidfd_send_signal(fd, signal.SIGCONT)
        node.wait_wall(1.0)
        require(node.stopped(), f"{opts.target} 恢复后仍在运动")
        node.drive(0.5, (0.12, 0.))
        node.until(lambda: node.latest["/odom"].twist.twist.linear.x > 0.07, 3, (0.12, 0.))
        result["odom_before_kill_mps"] = node.latest["/odom"].twist.twist.linear.x
        # 在里程计已确认运动时终止目标，由外层 runtime 验证 launch 退出和进程清理。
        signal.pidfd_send_signal(fd, signal.SIGKILL)
        result["killed_while_moving"] = True
    finally:
        if fd is not None:
            os.close(fd)
        opts.json.write_text(json.dumps(result, indent=2) + "\n")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
