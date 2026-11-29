#!/usr/bin/env python3
"""启动隔离的真实 Fortress，运行闭环与故障测试，保存各轮结果。"""
import argparse
from contextlib import contextmanager
from datetime import datetime
import json
import os
from pathlib import Path
import random
import signal
import subprocess
import sys
import time
import uuid

import yaml

ROOT = Path(__file__).resolve().parents[1]


@contextmanager
def simulation(out, label, gui=False, launch_args=()):
    # 每次启动都创建独立 Transport 分区，ROS 选用本机随机域，避开日常联调使用的默认域。
    env = dict(os.environ, IGN_PARTITION="rk3576_test_"+uuid.uuid4().hex,
               ROS_DOMAIN_ID=str(random.SystemRandom().randrange(31, 92)), ROS_LOCALHOST_ONLY="1")
    cmd = ["ros2", "launch", "robot_bringup", "simulation.launch.py",
           "gui:="+str(gui).lower(), "rviz:="+str(gui).lower(), *launch_args]
    with (out / (label+".log")).open("w") as log:
        proc = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield proc, env
        finally:
            # 优先让 launch 依次关闭节点，超时后再终止本次创建的进程组。
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=18)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait(timeout=5)


def run(args, env, log, timeout):
    # 每项检查保存完整输出，汇总中附上失败日志末尾以便定位断言。
    with log.open("w") as stream:
        result = subprocess.run(args, env=env, stdout=stream, stderr=subprocess.STDOUT, timeout=timeout)
    if result.returncode:
        raise RuntimeError(f"{log.name}: {log.read_text()[-2300:]}")


def proc_stats(partition):
    # 所有继承本轮 Transport 分区的仿真进程，测试节点单独启动后才进入下个快照。
    ticks = rss = 0
    pids = []
    marker = ("IGN_PARTITION="+partition).encode()
    for p in Path("/proc").glob("[0-9]*"):
        try:
            if p.stat().st_uid != os.getuid() or marker not in (p / "environ").read_bytes().split(b"\0"):
                continue
            fields = (p / "stat").read_text().rsplit(")", 1)[1].split()
            # 去掉含括号的进程名后取 utime、stime 和 rss，常驻内存页数折算为字节。
            ticks += int(fields[11]) + int(fields[12])
            rss += int(fields[21]) * os.sysconf("SC_PAGE_SIZE")
            pids.append(p.name)
        except (OSError, IndexError):
            continue
    return ticks, rss, pids


def diagnostics(out, env):
    def get(args, timeout=12):
        res = subprocess.run(args, env=env, capture_output=True, text=True, timeout=timeout)
        if res.returncode:
            raise RuntimeError(f"{args}: {res.stderr}")
        return res.stdout
    world = yaml.safe_load((ROOT / "simulation_ws/src/robot_gazebo/config/indoor_lab.yaml").read_text())["name"]
    types = {"/model/rk_rover/cmd_vel": "Twist", "/camera/image_raw": "Image",
             "/camera/camera_info": "CameraInfo", "/scan": "LaserScan", "/imu": "IMU",
             "/odom": "Odometry", "/joint_states": "Model", f"/world/{world}/clock": "Clock",
             "/model/rk_rover/odom_tf": "Pose_V"}
    topics = get(["ign", "topic", "-l"])
    outputs = [topics]
    # 直接向 Transport 查询类型，以核对仿真实例实际提供了桥配置期望的端点。
    for topic, kind in types.items():
        info = get(["ign", "topic", "-i", "-t", topic])
        if topic not in topics.splitlines() or "ignition.msgs."+kind not in info:
            raise RuntimeError(f"{topic}: {info}")
        outputs.append(topic+"\n"+info)
    (out / "transport.txt").write_text("\n".join(outputs))
    stats = get(["ign", "topic", "-e", "-n", "1", "-t", f"/world/{world}/stats"])
    (out / "world-stats.txt").write_text(stats)
    import re
    match = re.search(r"real_time_factor:\s*([0-9.eE+-]+)", stats)
    if not match:
        raise RuntimeError("WorldStatistics 缺少实时因子")
    ticks, _, _ = proc_stats(env["IGN_PARTITION"])
    # 相隔三秒的 CPU tick 差值换算为单核百分比，多进程并行时总值可超过 100%。
    start = time.monotonic()
    time.sleep(3)
    after, rss, pids = proc_stats(env["IGN_PARTITION"])
    metrics = {"gazebo_stats_rtf": float(match[1]), "process_count": len(pids),
               "process_cpu_pct_one_core": (after-ticks)/os.sysconf("SC_CLK_TCK")/(time.monotonic()-start)*100,
               "process_rss_sum_MiB": rss/(1024*1024)}
    (out / "system.json").write_text(json.dumps(metrics, indent=2)+"\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--gui", action="store_true", help="第一轮同时打开 Gazebo GUI 和 RViz2")
    opts = parser.parse_args()
    out = ROOT / ".run/results" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    out.mkdir(parents=True)
    print("验收记录", out, flush=True)
    results = {}
    def record(label, action):
        # 单项失败也记录原因并继续独立检查，最后由 summary 和退出码给出整轮结果。
        try:
            action()
            results[label] = "PASS"
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            results[label] = str(exc)
        print(label, results[label], flush=True)

    with simulation(out, "simulation", opts.gui) as (proc, env):
        for label, script in (("mock", ROOT / "tools/mock_rk3576.py"), ("physics", ROOT / "tests/physics_checks.py")):
            args = [sys.executable, str(script), "--json", str(out/(label+".json"))]
            if opts.gui and label == "physics":
                args.append("--expect-gui")
            record(label, lambda: run(args, env, out/(label+".log"), 230 if label == "physics" else 120))
            if proc.poll() is not None:
                break
            if label == "mock":
                record("transport_performance", lambda: diagnostics(out, env))
    for target in ("control_guard", "parameter_bridge"):
        def fault():
            # 每个故障目标单独启动实例，以便检验关键进程退出后的整组清理。
            with simulation(out, "fault-"+target) as (proc, env):
                run([sys.executable, str(ROOT / "tests/fault_checks.py"), target,
                     "--json", str(out/(target+".json"))], env, out/(target+".log"), 100)
                # Launch 监控到保护节点或桥退出后，必须终止该轮 Gazebo。
                proc.wait(timeout=18)
                time.sleep(0.3)
                if proc_stats(env["IGN_PARTITION"])[2]:
                    raise RuntimeError("关键进程退出后仍有本轮进程存活")
        record("fault_"+target, fault)
    def customized():
        from customization_checks import write_profiles
        with simulation(out, "customized-simulation", launch_args=write_profiles(out)) as (_, env):
            run([sys.executable, str(ROOT / "tests/customization_checks.py"), "--json",
                 str(out/"customization.json")], env, out/"customization.log", 110)
    record("customization", customized)
    (out / "summary.json").write_text(json.dumps(results, ensure_ascii=False, indent=2)+"\n")
    return 0 if len(results) == 6 and all(v == "PASS" for v in results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
