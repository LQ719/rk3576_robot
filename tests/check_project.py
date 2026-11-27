#!/usr/bin/env python3
"""仅需 Jammy Python + PyYAML 的工程契约检查，ROS 构建后另做实际解析。"""
import ast
import json
from pathlib import Path
import subprocess
import unittest
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "simulation_ws/src"
GAZEBO = SRC / "robot_gazebo"
DESC = SRC / "robot_description"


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
        self.assertEqual(packages, {"robot_bringup", "robot_description", "robot_sim_control", "robot_gazebo"})

    def test_xml_resources(self):
        for ext in ("*.xml", "*.xacro", "*.sdf", "model.config"):
            for path in SRC.rglob(ext):
                ET.parse(path)
        world = ET.parse(GAZEBO / "worlds/indoor_lab.sdf").getroot().find("world")
        for include in world.findall("include"):
            uri = include.findtext("uri")
            self.assertTrue(uri.startswith("model://"))
            folder = GAZEBO / "models" / uri.removeprefix("model://")
            resource = ET.parse(folder / "model.config").findtext("sdf")
            model = ET.parse(folder / resource)
            self.assertEqual(model.findtext("model/static"), "true")
            self.assertIsNotNone(model.find(".//collision"))
        self.assertTrue(0.001 <= float(world.findtext("physics/max_step_size")) <= 0.005)

    def test_bridge(self):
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

    def test_footprint(self):
        p = yaml.safe_load((DESC / "config/robot.yaml").read_text())
        self.assertTrue(p["caster_x"] < p["body_com_x"] < 0)
        self.assertGreater(p["wheel_separation"]-p["wheel_width"], p["body_width"])
        self.assertGreater(p["body_z"]-p["body_height"]/2, 0.0)
        self.assertEqual((p["camera_width"], p["camera_height"], p["laser_samples"]), (640, 480, 360))

    def test_script_syntax(self):
        for path in [*SRC.rglob("*.py"), *(ROOT / "scripts").glob("*.py"),
                     *(ROOT / "tests").glob("*.py"), *(ROOT / "tools").glob("*.py")]:
            ast.parse(path.read_text(), filename=str(path))
        for path in (ROOT / "scripts").glob("*.sh"):
            subprocess.run(["bash", "-n", path], check=True)
        for path in (ROOT / ".vscode").glob("*.json"):
            json.loads(path.read_text())

    def test_rviz(self):
        manager = yaml.safe_load((SRC / "robot_bringup/rviz/lab.rviz").read_text())["Visualization Manager"]
        self.assertEqual(manager["Global Options"]["Fixed Frame"], "odom")
        active = {d["Class"].split("/")[-1] for d in manager["Displays"] if d["Enabled"]}
        self.assertTrue({"RobotModel", "TF", "Image", "LaserScan", "Odometry"} <= active)


if __name__ == "__main__":
    unittest.main(verbosity=2)
