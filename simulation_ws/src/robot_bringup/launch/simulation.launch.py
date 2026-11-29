# 桌面仿真总入口。这里展开车体、启动 ROS 节点，再把世界和生成位姿交给 Fortress。
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml


def package(name):
    return Path(get_package_share_directory(name))


def setup(context):
    description = package("robot_description")
    override = LaunchConfiguration("robot_config").perform(context)
    robot_file = str(Path(override).expanduser().resolve(strict=True)) if override else ""
    # robot_state_publisher 发布展开后的 /robot_description，Gazebo 和 RViz 从该话题取得同一车体。
    model = xacro.process_file(str(description / "urdf/robot.urdf.xacro"),
                               mappings={"robot_config": robot_file}).toxml()
    # 用与 Xacro 相同的覆盖顺序取得 spawn_clearance，作为生成时 base_link 的世界高度。
    mechanical = yaml.safe_load((description / "config/robot.yaml").read_text())
    if robot_file:
        mechanical.update(yaml.safe_load(Path(robot_file).read_text()))
    control = Path(LaunchConfiguration("control_config").perform(context)).expanduser().resolve(strict=True)
    sim = IfCondition(LaunchConfiguration("use_sim_time")).evaluate(context)
    params = {"use_sim_time": sim}
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[dict(params, robot_description=model, publish_frequency=30.0)],
               output="screen")
    guard = Node(package="robot_sim_control", executable="control_guard", name="control_guard",
                 parameters=[str(control), params],
                 output="screen")
    rviz = Node(package="rviz2", executable="rviz2", name="rviz2",
                arguments=["-d", str(package("robot_bringup") / "rviz/lab.rviz")],
                parameters=[params], condition=IfCondition(LaunchConfiguration("rviz")), output="screen")
    launch_args = {k: LaunchConfiguration(k) for k in ("world", "scene_config", "gui", "render_mode", "use_sim_time",
                                                        "spawn_x", "spawn_y", "spawn_yaw")}
    launch_args["spawn_z"] = str(mechanical["spawn_clearance"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(package("robot_gazebo") / "launch/fortress.launch.py")),
        launch_arguments=launch_args.items())

    def guard_exit(event, ctx):
        # 速度保护退出时结束整个启动组，异常退出还要让调用方得到失败原因。
        if not ctx.is_shutdown:
            if event.returncode:
                raise RuntimeError(f"控制保护节点异常退出 ({event.returncode})，结束本次仿真")
            return [EmitEvent(event=Shutdown(reason="控制保护节点退出"))]

    return [RegisterEventHandler(OnProcessExit(target_action=guard, on_exit=guard_exit)),
            rsp, guard, gazebo, rviz]


def generate_launch_description():
    # 空的平面位姿参数由场景 YAML 逐项补齐，OpaqueFunction 在参数解析后执行 setup。
    defaults = {"render_mode": "auto", "gui": "true", "rviz": "true", "use_sim_time": "true",
                "spawn_x": "", "spawn_y": "", "spawn_yaw": "", "world": "", "robot_config": "",
                "scene_config": str(package("robot_gazebo") / "config/indoor_lab.yaml"),
                "control_config": str(package("robot_sim_control") / "config/control.yaml")}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
                             + [OpaqueFunction(function=setup)])
