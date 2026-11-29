#!/usr/bin/env python3
"""用工程实例令牌和 pidfd 管理启动树。锁覆盖状态切换，支持重复停止。"""
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

RUN = Path(__file__).resolve().parents[1] / ".run"
STATE = RUN / "simulation.json"
TAG = "RK3576_SIM_SESSION"


def members(token):
    # 子进程会继承实例令牌。按当前用户和完整环境项匹配，可找到已脱离父进程的成员。
    marker = f"{TAG}={token}".encode()
    for p in Path("/proc").glob("[0-9]*"):
        try:
            if p.stat().st_uid == os.getuid() and marker in (p / "environ").read_bytes().split(b"\0"):
                yield int(p.name)
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue


def notify(pid, token, sig):
    try:
        # 固定进程身份后再核对令牌，避免 PID 复用造成误杀。
        fd = os.pidfd_open(pid)
        try:
            marker = f"{TAG}={token}".encode()
            if marker in Path(f"/proc/{pid}/environ").read_bytes().split(b"\0"):
                signal.pidfd_send_signal(fd, sig)
        finally:
            os.close(fd)
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        pass


def stop(state):
    token = state["token"]
    # 先让 launch 按序关闭节点。宽限期结束后，只向仍带本轮令牌的进程发送下一阶段的信号。
    notify(state["pid"], token, signal.SIGINT)
    for sig, grace in ((signal.SIGTERM, 10), (signal.SIGKILL, 3)):
        deadline = time.monotonic() + grace
        while list(members(token)) and time.monotonic() < deadline:
            time.sleep(0.15)
        for pid in members(token):
            notify(pid, token, sig)
    deadline = time.monotonic() + 3
    while list(members(token)) and time.monotonic() < deadline:
        time.sleep(0.1)
    if list(members(token)):
        raise RuntimeError("本项目仍有进程存活，已保留状态记录")


def main():
    RUN.mkdir(exist_ok=True)
    with (RUN / "session.lock").open("a") as lock:
        # 在同一把文件锁下查重、启动和写状态，使两个同时到达的 start 不会各启动一份。
        fcntl.flock(lock, fcntl.LOCK_EX)
        state = json.loads(STATE.read_text()) if STATE.exists() else None
        if sys.argv[1] == "stop":
            if state:
                stop(state)
                STATE.unlink()
            print("本工程脚本启动的仿真实例已停止。")
            return 0
        if state and list(members(state["token"])):
            sys.exit("本工程已有脚本启动的仿真实例。")
        token = uuid.uuid4().hex
        proc = subprocess.Popen(["ros2", "launch", "robot_bringup", "simulation.launch.py", *sys.argv[2:]],
                                env=dict(os.environ, **{TAG: token}), start_new_session=True)
        state = {"pid": proc.pid, "token": token}
        STATE.write_text(json.dumps(state))
    # 前台 Ctrl+C 或任务终止时，请求 launch 有序关闭所有节点。
    def interrupt(_signum, _frame):
        notify(proc.pid, token, signal.SIGINT)
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGINT, interrupt)
    try:
        return proc.wait()
    finally:
        with (RUN / "session.lock").open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            # 等待旧 launch 退出期间，另一个终端可能已启动新实例。只清理自己写入的状态。
            if STATE.exists() and json.loads(STATE.read_text()) == state:
                stop(state)
                STATE.unlink()


if __name__ == "__main__":
    sys.exit(main())
