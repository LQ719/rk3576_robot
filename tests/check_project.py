#!/usr/bin/env python3
"""仅需 Jammy Python + PyYAML 的工程契约检查，ROS 构建后另做实际解析。"""
import ast
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
import uuid
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "simulation_ws/src"
GAZEBO = SRC / "robot_gazebo"
DESC = SRC / "robot_description"
# 离线验收直接导入源码生成器，可在安装工作区之前运行。
sys.path.insert(0, str(GAZEBO))
from robot_gazebo.scene import generate  # noqa: E402


class Project(unittest.TestCase):
    def test_packages(self):
        packages = set()
        for manifest in SRC.glob("*/package.xml"):
            root = ET.parse(manifest).getroot()
            name = root.findtext("name")
            self.assertEqual(name, manifest.parent.name)
            self.assertIn(f"project({name})", manifest.with_name("CMakeLists.txt").read_text())
            self.assertEqual(root.findtext("export/build_type"), "ament_cmake")
            packages.add(name)
        self.assertEqual(packages, {"robot_bringup", "robot_description", "robot_sim_control", "robot_gazebo", "robot_dataset"})

    def test_xml_resources(self):
        for ext in ("*.xml", "*.xacro", "*.sdf", "model.config"):
            for path in SRC.rglob(ext):
                ET.parse(path)
        config = yaml.safe_load((GAZEBO / "config/indoor_lab.yaml").read_text())
        with TemporaryDirectory() as directory:
            assets = Path(directory)
            sdf = generate(config, GAZEBO / "worlds/indoor_lab.sdf.in", assets)
            self.check_assets(config, assets, sdf)

    def check_assets(self, config, assets, sdf):
        world = ET.parse(sdf).getroot().find("world")
        self.assertEqual(world.get("name"), config["name"])
        # 默认实例使用 include，带覆盖的实例会内联成 model。两类合起来应与场景清单一致。
        instances = {e.findtext("name") for e in world.findall("include")}
        instances.update(e.get("name") for e in world.findall("model") if e.get("name") != "architecture")
        self.assertEqual(instances, set(config["objects"]))
        for include in world.findall("include"):
            # 沿 model:// → model.config → model.sdf 逐层解析，验证离线资源可用。
            uri = include.findtext("uri")
            self.assertTrue(uri.startswith("model://"))
            folder = assets / "models" / uri.removeprefix("model://")
            resource = ET.parse(folder / "model.config").findtext("sdf")
            model = ET.parse(folder / resource)
            self.assertEqual(model.findtext("model/static"), "true")
            self.assertIsNotNone(model.find(".//collision"))
        self.assertTrue(0.001 <= float(world.findtext("physics/max_step_size")) <= 0.005)

    def test_bridge(self):
        # 唯一发往 Gazebo 的话题是保护后的速度，其目标必须和 DiffDrive 的输入吻合。
        bridges = yaml.safe_load((GAZEBO / "config/bridge.yaml").read_text())
        topics = {rule["ros_topic_name"]: rule for rule in bridges}
        self.assertEqual(len(topics), len(bridges))
        self.assertEqual(set(topics), {"/camera/image_raw", "/camera/camera_info", "/scan", "/imu", "/odom",
                                       "/joint_states", "/tf", "/clock", "/sim/cmd_vel_safe"})
        for name, rule in topics.items():
            self.assertTrue(rule["gz_type_name"].startswith("ignition.msgs."))
            self.assertEqual(rule["direction"], "ROS_TO_GZ" if name == "/sim/cmd_vel_safe" else "GZ_TO_ROS")
        systems = ET.parse(DESC / "urdf/gazebo.xacro")
        drive = systems.find(".//plugin[@name='ignition::gazebo::systems::DiffDrive']")
        self.assertEqual(drive.findtext("topic"), topics["/sim/cmd_vel_safe"]["gz_topic_name"])
        self.assertEqual(topics["/clock"]["gz_topic_name"], "/world/{world}/clock")

    def test_scene_dimensions_and_support(self):
        scene = yaml.safe_load((GAZEBO / "config/indoor_lab.yaml").read_text())
        scene["materials"].update(blue_wall=[0.1, 0.3, 0.6, 1], wood=[0.6, 0.4, 0.2, 1], blue=[0, 0, 1, 1])
        scene["floor"]["size"] = [12, 8]
        scene["walls"].update(thickness=0.2, outer_height=2.0)
        scene["partitions"] = {"diagonal": dict(start=[0, 0], end=["max", 2], height=0.9,
                                                 thickness=0.15, material="blue_wall")}
        scene["models"] = {"block": {"scale": [1, 1, 2], "parts": [
            {"box": [1, 0.5, 0.4], "material": "wood", "centers": {"body": [0, 0, 0.2]}}]}}
        # 把承托物排在被支撑物后面，并给它缩放和偏航，以检验依赖排序与坐标变换。
        scene["objects"] = {
            "marker": dict(model="block", support="bench", pose=[0.4, 0, 0.02, 0]),
            "bench": dict(model="block", pose=[1, -2, 0, math.pi/2], scale=[2, 1, 1.5],
                          recolor={"wood": "blue"})}
        def values(node, path):
            return list(map(float, node.findtext(path).split()))
        with TemporaryDirectory() as directory:
            path = generate(scene, GAZEBO / "worlds/indoor_lab.sdf.in", Path(directory))
            world = ET.parse(path).find("world")
            structure = world.find("model[@name='architecture']")
            east = structure.find("link[@name='east']")
            self.assertEqual(values(east, "pose")[:3], [5.9, 0, 1])
            self.assertEqual(values(east, "collision/geometry/box/size"), [0.2, 7.6, 2])
            diagonal = structure.find("link[@name='diagonal']")
            expected = [math.hypot(5.8, 2), 0.15, 0.9]
            for kind in ("visual", "collision"):
                self.assertLess(math.dist(values(diagonal, kind+"/geometry/box/size"), expected), 1e-9)
            self.assertAlmostEqual(values(diagonal, "pose")[-1], math.atan2(2, 5.8))
            bench = world.find("model[@name='bench']/link")
            self.assertEqual(values(bench, "visual/material/diffuse"), scene["materials"]["blue"])
            self.assertEqual(values(bench, "collision/geometry/box/size"), [2, 0.5, 1.2])
            marker = next(el for el in world.findall("include") if el.findtext("name") == "marker")
            self.assertEqual(values(marker, "pose")[:3], [1, -1.6, 1.22])

    def test_footprint(self):
        # 默认车体质心沿 x 应位于后支撑球与驱动轴之间，车体底面和轮侧均有间隙。
        p = yaml.safe_load((DESC / "config/robot.yaml").read_text())
        self.assertTrue(p["caster_x"] < p["body_com_x"] < 0)
        self.assertGreater(p["wheel_separation"]-p["wheel_width"], p["body_width"])
        self.assertGreater(p["body_z"]-p["body_height"]/2, 0.0)
        for key in ("camera_width", "camera_height", "laser_samples"):
            self.assertIs(type(p[key]), int)
            self.assertGreater(p[key], 0)
        self.assertGreaterEqual(p["laser_samples"], 2)

    def test_script_syntax(self):
        # 只做语法解析，避免在离线阶段导入依赖 ROS 的测试和启动文件。
        for path in [*SRC.rglob("*.py"), *(ROOT / "scripts").glob("*.py"),
                     *(ROOT / "tests").glob("*.py"), *(ROOT / "tools").glob("*.py")]:
            ast.parse(path.read_text(), filename=str(path))
        for path in (ROOT / "scripts").glob("*.sh"):
            subprocess.run(["bash", "-n", path], check=True)
        for path in (ROOT / ".vscode").glob("*.json"):
            json.loads(path.read_text())

    def test_simulation_session(self):
        # 在独立目录用带令牌的轻量进程模拟 launch，不接触正在联调的 .run。
        with TemporaryDirectory(dir=ROOT) as tmp:
            scripts = Path(tmp) / "scripts"
            scripts.mkdir()
            for name in ("session.py", "start_simulation.sh", "common.sh", "dds_env.sh"):
                shutil.copy(ROOT / "scripts" / name, scripts)
            state = Path(tmp) / ".run/simulation.json"

            def run(*args):
                return subprocess.run(args, cwd=tmp, env=dict(PATH=os.defpath, ROS_DOMAIN_ID="58"),
                                      text=True, capture_output=True, timeout=5)

            status = (scripts / "start_simulation.sh", "--status")
            self.assertEqual(run(*status).returncode, 1)
            self.assertEqual(run(*status, "gui:=false").returncode, 2)
            self.assertFalse(state.exists())
            token = uuid.uuid4().hex
            env = dict(RK3576_SIM_SESSION=token, ROS_DOMAIN_ID="20", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
            with subprocess.Popen(["sleep", "20"], env=env) as launch:
                try:
                    original = json.dumps({"pid": launch.pid, "token": token})
                    state.write_text(original)
                    result = run(*status)
                    self.assertEqual(result.returncode, 0, result.stderr)
                    self.assertIn(str(launch.pid), result.stdout)
                    self.assertIn("ROS_DOMAIN_ID=20", result.stdout)
                    self.assertIn("RMW_IMPLEMENTATION=rmw_fastrtps_cpp", result.stdout)
                    self.assertNotIn(token, result.stdout)
                    duplicate = run(sys.executable, scripts / "session.py", "start")
                    self.assertEqual(duplicate.returncode, 1)
                    self.assertIn("./scripts/stop_simulation.sh", duplicate.stderr)
                    self.assertEqual(state.read_text(), original)
                    self.assertIsNone(launch.poll())
                    # 只有子进程带令牌时，不能把已退出或被复用的 PID 报成运行中的 launch。
                    state.write_text(json.dumps({"pid": os.getpid(), "token": token}))
                    orphan = run(*status)
                    self.assertEqual(orphan.returncode, 1)
                    self.assertIn("关联进程", orphan.stdout)
                finally:
                    launch.terminate()
            stale = run(*status)
            self.assertEqual(stale.returncode, 1)
            self.assertIn("没有通过脚本启动", stale.stdout)

    def test_rviz(self):
        manager = yaml.safe_load((SRC / "robot_bringup/rviz/lab.rviz").read_text())["Visualization Manager"]
        self.assertEqual(manager["Global Options"]["Fixed Frame"], "odom")
        active = {d["Class"].split("/")[-1] for d in manager["Displays"] if d["Enabled"]}
        self.assertTrue({"RobotModel", "TF", "Image", "LaserScan", "Odometry"} <= active)


if __name__ == "__main__":
    unittest.main(verbosity=2)
