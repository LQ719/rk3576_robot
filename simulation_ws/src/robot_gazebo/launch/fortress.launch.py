import os
import platform
import subprocess
from pathlib import Path
import re
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def software_rendering(mode):
    if mode not in ("auto", "native", "software"):
        raise ValueError("render_mode 须为 auto、native 或 software")
    if mode != "auto":
        return mode == "software"
    if "LIBGL_ALWAYS_SOFTWARE" in os.environ or "microsoft" not in platform.release().lower():
        return False
    try:
        info = subprocess.run(["glxinfo", "-B"], capture_output=True, text=True, timeout=4)
    except (OSError, subprocess.TimeoutExpired):
        return False
    # 本机 Mesa D3D12 4.2 缺少 Ogre2 纹理拷贝能力；保留其他 OpenGL 驱动的原生路径。
    core = re.search(r"Max core profile version:\s*(\d+)\.(\d+)", info.stdout)
    return "D3D12" in info.stdout and core is not None and tuple(map(int, core.groups())) < (4, 3)


def setup(context):
    share = Path(get_package_share_directory("robot_gazebo"))
    arg = lambda key: LaunchConfiguration(key).perform(context)
    world_file = Path(arg("world")).expanduser().resolve(strict=True)
    worlds = ET.parse(world_file).getroot().findall("world")
    if len(worlds) != 1 or not worlds[0].get("name", "").strip():
        raise ValueError("world 文件须含一个有名称的 world 元素")
    world = worlds[0].attrib["name"]
    sim_time = IfCondition(LaunchConfiguration("use_sim_time")).evaluate(context)
    temp = TemporaryDirectory(prefix="rk3576-bridge-")
    bridge_file = Path(temp.name) / "bridge.yaml"
    rules = yaml.safe_load((share / "config/bridge.yaml").read_text())
    for rule in rules:
        rule["gz_topic_name"] = rule["gz_topic_name"].replace("{world}", world)
    bridge_file.write_text(yaml.safe_dump(rules, sort_keys=False))
    resources = os.pathsep.join(filter(None, [str(share / "models"), str(world_file.parent),
                                               os.getenv("IGN_GAZEBO_RESOURCE_PATH")]))
    software = software_rendering(arg("render_mode"))
    render_env = {"LIBGL_ALWAYS_SOFTWARE": "1"} if software else {}
    if arg("render_mode") == "native":
        render_env["LIBGL_ALWAYS_SOFTWARE"] = "0"
    server = ExecuteProcess(cmd=["ign", "gazebo", "-s", "-v", "3", str(world_file)],
                            name="fortress_server", additional_env=render_env, output="screen")
    gui = ExecuteProcess(cmd=["ign", "gazebo", "-g", "-v", "2", "--gui-config",
                              str(share / "config/lab_gui.config")], name="fortress_gui", additional_env=render_env,
                         condition=IfCondition(LaunchConfiguration("gui")), output="screen")
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", name="sim_bridge",
                  parameters=[str(share / "config/bridge_qos.yaml"),
                              {"config_file": str(bridge_file), "use_sim_time": sim_time}],
                  output="screen")
    spawn = ExecuteProcess(
        cmd=[str(share.parents[1] /
                 "lib/robot_gazebo/spawn_robot.py"),
             "--world", world, "--x", arg("spawn_x"), "--y", arg("spawn_y"),
             "--yaw", arg("spawn_yaw"), "--z", arg("spawn_z"),
             "--sim-time", str(sim_time).lower()], output="screen", name="spawn_robot")

    def stop(reason):
        def exited(event, ctx):
            if not ctx.is_shutdown:
                if event.returncode:
                    raise RuntimeError(f"{reason} (exit {event.returncode})")
                return [EmitEvent(event=Shutdown(reason=reason))]
        return exited

    def spawned(event, ctx):
        if event.returncode and not ctx.is_shutdown:
            raise RuntimeError("机器人生成失败，请检查 spawn_robot 输出")

    return [LogInfo(msg="Fortress 渲染配置: " + ("llvmpipe" if software else "使用当前 OpenGL 环境")),
            SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", resources),
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: temp.cleanup())])),
            RegisterEventHandler(OnProcessExit(target_action=server, on_exit=stop("Gazebo 服务端退出"))),
            RegisterEventHandler(OnProcessExit(target_action=bridge, on_exit=stop("桥接退出，结束本次仿真"))),
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawned)),
            server, gui, bridge, spawn]


def generate_launch_description():
    defaults = {"render_mode": "auto", "gui": "true", "use_sim_time": "true", "spawn_x": "-3.4",
                "spawn_y": "0", "spawn_yaw": "0", "spawn_z": "0.003",
                "world": str(Path(get_package_share_directory("robot_gazebo")) / "worlds/indoor_lab.sdf")}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=setup)])
