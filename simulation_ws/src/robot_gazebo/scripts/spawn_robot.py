#!/usr/bin/env python3
"""等待指定 Fortress 世界，调用 Humble create，并由 Scene 服务确认模型存在。"""
import argparse
import re
import subprocess
import sys
import time


def ignition(*args, timeout=5):
    # 将 CLI 的超时或非零退出统一为空应答，调用点决定继续等待还是报错。
    try:
        result = subprocess.run(["ign", *args], capture_output=True, text=True, timeout=timeout)
        return result.stdout if result.returncode == 0 else ""
    except subprocess.TimeoutExpired:
        return ""


def model_present(world):
    # 针对本轮选定的世界查询 Scene，并按完整名称行匹配，避免同名前缀的其他实体。
    scene = ignition("service", "-s", f"/world/{world}/scene/info",
                     "--reqtype", "ignition.msgs.Empty", "--reptype", "ignition.msgs.Scene",
                     "--timeout", "2000", "--req", "")
    return bool(re.search(r'^\s*name: "rk_rover"$', scene, re.MULTILINE))


def main():
    parser = argparse.ArgumentParser()
    for arg in ("world", "x", "y", "yaw", "z", "sim-time"):
        parser.add_argument("--" + arg, required=True)
    opts = parser.parse_args()
    # create 和 scene/info 都可发现后，才能先查重、再生成，并通过 Scene 回读结果。
    deadline = time.monotonic() + 65
    while time.monotonic() < deadline:
        services = ignition("service", "-l").splitlines()
        if f"/world/{opts.world}/create" in services and f"/world/{opts.world}/scene/info" in services:
            break
        time.sleep(0.25)
    else:
        raise RuntimeError(f"等待世界 {opts.world} 的 create/scene 服务超时")
    if model_present(opts.world):
        raise RuntimeError("世界内已存在 rk_rover，请检查同一 IGN_PARTITION 的仿真实例")
    # 使用 RSP 的 transient_local 描述，Gazebo 和 RViz 来自同一份 Xacro。
    cmd = ["ros2", "run", "ros_gz_sim", "create", "-world", opts.world, "-name", "rk_rover",
           "-topic", "/robot_description", "-x", opts.x, "-y", opts.y, "-z", opts.z,
           "-Y", opts.yaw, "--ros-args", "-p", "use_sim_time:=" + opts.sim_time]
    subprocess.run(cmd, check=True, timeout=30)
    # 一些 Humble 版本的 create 在 Transport 返回失败时也以 0 退出。
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline:
        if model_present(opts.world):
            # 先生成再开始推进仿真，避免延迟生成的 Fortress 传感器追赶零时刻。
            reply = ignition("service", "-s", f"/world/{opts.world}/control",
                             "--reqtype", "ignition.msgs.WorldControl", "--reptype", "ignition.msgs.Boolean",
                             "--timeout", "3000", "--req", "pause: false")
            if "data: true" not in reply:
                raise RuntimeError("机器人已生成，但启动物理时钟失败")
            print(f"已在 {opts.world} 确认 rk_rover 并启动物理时钟", flush=True)
            return
        time.sleep(0.2)
    raise RuntimeError("生成请求已结束，但世界 Scene 未报告机器人")


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
        sys.exit(str(exc))
