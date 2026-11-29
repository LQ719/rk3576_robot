# 启动每轮独立的世界、Transport 桥和生成进程，可按需打开 Gazebo 图形客户端。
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
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_gazebo.scene import generate, vector


def software_rendering(mode):
    if mode not in ("auto", "native", "software"):
        raise ValueError("render_mode 须为 auto、native 或 software")
    if mode != "auto":
        return mode == "software"
    # 自动模式只在 WSL 且用户未设置 LIBGL_ALWAYS_SOFTWARE 时选择渲染方式。
    if "LIBGL_ALWAYS_SOFTWARE" in os.environ or "microsoft" not in platform.release().lower():
        return False
    try:
        info = subprocess.run(["glxinfo", "-B"], capture_output=True, text=True, timeout=8)
    except (OSError, subprocess.TimeoutExpired):
        return True
    # 探测失败或缺少版本时回退到软件渲染。D3D12 的核心版本低于 4.3 时也回退，以规避纹理拷贝错误。
    core = re.search(r"Max core profile version:\s*(\d+)\.(\d+)", info.stdout)
    return (info.returncode != 0 or core is None or
            ("D3D12" in info.stdout and tuple(map(int, core.groups())) < (4, 3)))


def setup(context):
    share = Path(get_package_share_directory("robot_gazebo"))
    arg = lambda key: LaunchConfiguration(key).perform(context)
    temp = TemporaryDirectory(prefix="rk3576-fortress-")
    runtime = Path(temp.name)
    config = Path(arg("scene_config")).expanduser().resolve(strict=True)
    scene = yaml.safe_load(config.read_text())
    spawn_pose = vector(scene["spawn"], 3)
    # 场景 YAML 提供默认生成位姿。传入 world 时直接读取该 SDF 的几何和世界名。
    if arg("world"):
        world_file = Path(arg("world")).expanduser().resolve(strict=True)
        # 自定义世界可自带同名家具。优先使用与该 SDF 一同导出的模型库。
        resource_dirs = [world_file.parent, world_file.parent / "models", world_file.parent.parent / "models"]
    else:
        world_file = generate(scene, share / "worlds/indoor_lab.sdf.in", runtime)
        resource_dirs = [runtime / "models", world_file.parent]
    worlds = ET.parse(world_file).getroot().findall("world")
    if len(worlds) != 1 or not worlds[0].get("name", "").strip():
        raise ValueError("world 文件须含一个有名称的 world 元素")
    world = worlds[0].attrib["name"]
    sim_time = IfCondition(LaunchConfiguration("use_sim_time")).evaluate(context)
    bridge_file = runtime / "bridge.yaml"
    # Fortress 的时钟话题带实际世界名，每轮生成对应的桥配置，统一发布到 ROS 的 /clock。
    rules = yaml.safe_load((share / "config/bridge.yaml").read_text())
    for rule in rules:
        rule["gz_topic_name"] = rule["gz_topic_name"].replace("{world}", world)
    bridge_file.write_text(yaml.safe_dump(rules, sort_keys=False))
    def resource_path(variable):
        # model:// 先查本轮世界的目录，再查继承的路径，最后补上安装包的模型目录。
        paths = [str(path) for path in resource_dirs if path.is_dir()]
        paths.extend(filter(None, os.environ.get(variable, "").split(os.pathsep)))
        paths.append(str(share / "models"))
        return os.pathsep.join(dict.fromkeys(paths))
    software = software_rendering(arg("render_mode"))
    render_env = {"LIBGL_ALWAYS_SOFTWARE": "1"} if software else {}
    if arg("render_mode") == "native":
        render_env["LIBGL_ALWAYS_SOFTWARE"] = "0"
    # 服务端先暂停加载。spawn_robot 确认实体存在后再开始物理步进，关闭 GUI 也能采集测量。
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
             "--world", world, "--x", arg("spawn_x") or str(spawn_pose[0]),
             "--y", arg("spawn_y") or str(spawn_pose[1]),
             "--yaw", arg("spawn_yaw") or str(spawn_pose[2]), "--z", arg("spawn_z"),
             "--sim-time", str(sim_time).lower()], output="screen", name="spawn_robot")

    def stop(reason):
        # 服务端和桥是常驻进程，任一提前退出都要结束本轮 launch。
        def exited(event, ctx):
            if not ctx.is_shutdown:
                if event.returncode:
                    raise RuntimeError(f"{reason} (exit {event.returncode})")
                return [EmitEvent(event=Shutdown(reason=reason))]
        return exited

    def spawned(event, ctx):
        # 生成程序是一次性进程，成功退出后仿真应继续运行。
        if event.returncode and not ctx.is_shutdown:
            raise RuntimeError("机器人生成失败，请检查 spawn_robot 输出")

    # 关闭期间 Gazebo 客户端和服务端仍可能访问模型文件。
    users = {server, bridge, spawn}
    if gui.condition.evaluate(context):
        users.add(gui)

    def release_assets(event, ctx):
        if event.action in users:
            users.remove(event.action)
            if not users:
                temp.cleanup()

    return [LogInfo(msg="Fortress 渲染配置: " + ("llvmpipe" if software else "使用当前 OpenGL 环境")),
            SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", resource_path("IGN_GAZEBO_RESOURCE_PATH")),
            SetEnvironmentVariable("SDF_PATH", resource_path("SDF_PATH")),
            RegisterEventHandler(OnProcessExit(on_exit=release_assets)),
            RegisterEventHandler(OnProcessExit(target_action=server, on_exit=stop("Gazebo 服务端退出"))),
            RegisterEventHandler(OnProcessExit(target_action=bridge, on_exit=stop("桥接退出，结束本次仿真"))),
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawned)),
            server, gui, bridge, spawn]


def generate_launch_description():
    # 单独启动本文件时，从已安装的车体配置取得初始离地间隙。
    share = Path(get_package_share_directory("robot_gazebo"))
    description = Path(get_package_share_directory("robot_description"))
    clearance = yaml.safe_load((description / "config/robot.yaml").read_text())["spawn_clearance"]
    defaults = {"render_mode": "auto", "gui": "true", "use_sim_time": "true", "spawn_x": "",
                "spawn_y": "", "spawn_yaw": "", "spawn_z": str(clearance), "world": "",
                "scene_config": str(share / "config/indoor_lab.yaml")}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=setup)])
