#!/usr/bin/env python3
"""用第二套配置启动真实 Fortress，交叉核对 ROS 测量、TF、轮速与现场障碍物。"""
import argparse
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import yaml

from physics_checks import MockBoard, ign, require
from mock_rk3576 import measure

SRC = Path(__file__).resolve().parents[1] / "simulation_ws/src"


def write_profiles(out):
    # 独立几何标尺。用户移动家具或修改默认箱体尺寸后，测距和轮速仍有已知真值。
    # 刻意与已安装模型同名，检查 model:// 优先选中本轮的原型。
    scene = {
        "name": "custom_lab", "spawn": [-1.4, 0, 0],
        "materials": {"neutral": [0.5, 0.5, 0.5, 1], "red_target": [0.86, 0.12, 0.05, 1]},
        "floor": {"size": [12, 9], "thickness": 0.1, "material": "neutral"},
        "walls": {"thickness": 0.16, "outer_height": 1.7, "inner_height": 1.2,
                  "boundary": dict.fromkeys(("north", "south", "west", "east"), "neutral")},
        "partitions": {},
        "models": {
            "lab_table": {"scale": [1.1, 1, 1.2], "parts": [
                {"box": [1.4, 0.85, 0.07], "material": "neutral", "centers": {"top": [0, 0, 0.74]}}]},
            "supply_crate": {"parts": [
                {"box": [0.5, 0.4, 0.45], "material": "neutral", "centers": {"box": [0, 0, 0.225]}}]}},
        "objects": {
            "assembly_table": {"model": "lab_table", "pose": [0, 3, 0, 0]},
            "calibration_target": {"model": "supply_crate", "pose": [0, 0, 0, 0],
                                   "scale": [1.4, 1.5, 1.4], "recolor": {"neutral": "red_target"}}}}
    robot = dict(body_length=0.39, body_mass=3.4, wheel_radius=0.06, wheel_separation=0.36,
                 body_rgba="0.2 0.4 0.65 1", camera_width=320, camera_height=240, camera_fps=6,
                 camera_xyz="0.16 0.015 0.21", camera_rpy="0 0 0.08", laser_xyz="0.035 0 0.25",
                 laser_samples=181, laser_angle_min=-math.pi/2, laser_fov=math.pi,
                 laser_min=0.08, laser_max=6.0, laser_hz=12, imu_hz=25)
    control = yaml.safe_load((SRC / "robot_sim_control/config/control.yaml").read_text())
    control["control_guard"]["ros__parameters"].update(max_linear=0.16, max_angular=0.55)
    # 把这一轮使用的三份输入留在结果目录，按正常的 launch 参数传入仿真。
    args = []
    for arg, profile in (("scene_config", scene), ("robot_config", robot), ("control_config", control)):
        path = out / (arg + ".yaml")
        path.write_text(yaml.safe_dump(profile, sort_keys=False))
        args.append(f"{arg}:={path}")
    return args


def verify(node, result):
    description = []
    safe = []
    # 验收节点晚于 RSP 启动，需要 transient_local 才能读到已发布的车体描述。
    node.create_subscription(String, "/robot_description", lambda m: description.append(m.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Twist, "/sim/cmd_vel_safe", lambda m: safe.append((m.linear.x, m.angular.z)), 5)
    tf = Buffer(node=node)
    listener = TransformListener(tf, node)
    node.ready(70)
    node.until(lambda: description and tf.can_transform("base_link", "left_wheel_link", Time()), 8)
    model = ET.fromstring(description[-1])
    base = model.find("link[@name='base_link']")
    require(base.findtext("inertial/mass") is not None, "底盘缺少质量")
    require(float(base.find("inertial/mass").get("value")) == 3.4, "质量未随机器人配置更新")
    require(base.find("visual/geometry/box").attrib == base.find("collision/geometry/box").attrib and
            float(base.find("collision/geometry/box").get("size").split()[0]) == 0.39, "底盘外形和碰撞不符")
    require(base.find("visual/material/color").get("rgba") == "0.2 0.4 0.65 1", "底盘颜色未更新")
    wheel = model.find("link[@name='left_wheel_link']")
    wheel_r = float(wheel.find("collision/geometry/cylinder").get("radius"))
    wheel_m = float(wheel.find("inertial/mass").get("value"))
    # 车轮绕 Y 轴旋转，实心圆柱的轴向惯量应随新半径更新为 m·r²/2。
    require(wheel_r == 0.06 and math.isclose(float(wheel.find("inertial/inertia").get("iyy")),
                                            wheel_m*wheel_r**2/2), "驱动轮碰撞半径或轴向惯量错误")
    for child, expected in (("left_wheel_link", [0, 0.18, 0.06]), ("camera_link", [0.16, 0.015, 0.21]),
                            ("laser_link", [0.035, 0, 0.25])):
        t = tf.lookup_transform("base_link", child, Time()).transform
        require(math.dist([t.translation.x, t.translation.y, t.translation.z], expected) < 1e-6, f"{child} TF 错误")
        if child == "camera_link":
            require(abs(t.rotation.z - math.sin(0.04)) < 1e-6, "相机固定 TF 偏航错误")

    result.update(measure(node))
    img, info, scan = (node.latest[t] for t in ("/camera/image_raw", "/camera/camera_info", "/scan"))
    require((img.width, img.height, img.encoding, len(img.data)) == (320, 240, "rgb8", 320*240*3)
            and (info.width, info.height) == (320, 240), "相机输出尺寸错误")
    result["image_size"] = [img.width, img.height]
    result["scan"] = [len(scan.ranges), scan.angle_min, scan.angle_max, scan.range_min, scan.range_max]
    require(len(scan.ranges) == 181 and abs(scan.angle_min+math.pi/2) < 1e-5
            and abs(scan.angle_max-math.pi/2) < 1e-5 and abs(scan.angle_increment-math.pi/180) < 1e-6
            and abs(scan.range_min-0.08) < 1e-5 and scan.range_max == 6.0, "扇扫束数、视场或量程错误")
    for topic, target in (("/camera/image_raw", 6), ("/scan", 12), ("/imu", 25)):
        require(target*0.65 <= result["rates"][topic]["sim_hz"] <= target*1.18, f"{topic} 采样频率错误")
    # 壁面真值由箱子朝车一侧 x=-0.35 与激光原点 x=-1.365 的差给出。
    result["target_range_m"] = scan.ranges[90]
    require(abs(scan.ranges[90]-1.015) < 0.025, f"正前方实际激光回波异常 {scan.ranges[90]}")

    # SceneBroadcaster 从运行中的实体给出视觉几何。实际射线测距已独立验证墙面位置。
    raw = ign("service", "-s", "/world/custom_lab/scene/info", "--reqtype", "ignition.msgs.Empty",
              "--reptype", "ignition.msgs.Scene", "--timeout", "4000", "--req", "")
    def scene_link(model_name, link_name):
        for block in raw.split("\nmodel {"):
            if f'\n  name: "{model_name}"\n' in block:
                for link in block.split("\n  link {")[1:]:
                    if f'\n    name: "{link_name}"\n' in link:
                        return link
        raise RuntimeError(f"Gazebo Scene 缺少 {model_name}/{link_name}")

    def fields(link, key, axes):
        # Protobuf 文本可能省略值为零的分量，按所请求的轴顺序还原数值。
        field = re.search(r"\b"+key+r" \{([^{}]*)\}", link)
        require(field, f"Scene 缺少 {key}")
        values = dict(re.findall(r"(\w+): ([-+.0-9eE]+)", field[1]))
        return [float(values.get(axis, 0)) for axis in axes]

    floor = fields(scene_link("architecture", "floor"), "size", "xyz")
    require(floor[:2] == [12, 9], f"运行中的地面尺寸错误 {floor}")
    result["table_top_m"] = fields(scene_link("assembly_table", "top"), "size", "xyz")
    require(math.dist(result["table_top_m"], [1.54, 0.85, 0.084]) < 1e-5, "model:// 使用了旧的桌子原型")
    box = scene_link("calibration_target", "box")
    result["target_box_m"] = fields(box, "size", "xyz")
    result["target_rgba"] = fields(box, "diffuse", "rgba")
    require(math.dist(result["target_box_m"], [0.7, 0.6, 0.63]) < 1e-5 and
            math.dist(result["target_rgba"], [0.86, 0.12, 0.05, 1]) < 1e-5, "运行中的箱体尺寸或颜色错误")

    node.drive(1.0, (1.0, 2.0))
    require(safe[-1] == (0.16, 0.55), f"实际限幅错误 {safe[-1]}")
    result["safe_twist"] = list(safe[-1])
    joints = node.latest["/joint_states"]
    result["wheel_rad_s"] = dict(zip(joints.name, joints.velocity))
    # 用限幅后的车速、定制轮距和轮径算左右轮角速度，按关节名与测量值逐轮比对。
    for side, sign in (("left", -1), ("right", 1)):
        require(abs(result["wheel_rad_s"][side+"_wheel_joint"]-(0.16+sign*0.55*0.36/2)/0.06) < 0.22,
                f"{side} 实测轮速与差速公式不符")
    node.until(node.stopped, 2.5)
    result["passed"] = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--json", required=True, type=Path)
    opts = parser.parse_args()
    rclpy.init()
    node = MockBoard()
    result = {}
    try:
        verify(node, result)
    finally:
        node.publish()
        opts.json.write_text(json.dumps(result, indent=2)+"\n")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
