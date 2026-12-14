"""从正式场景和车体派生单独的采集世界。所有长度均为米，姿态使用弧度。"""
from copy import deepcopy
from pathlib import Path
import hashlib
import json
import math
import random
import subprocess
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
GZ = ROOT / "simulation_ws/src/robot_gazebo"
DESC = ROOT / "simulation_ws/src/robot_description"
sys.path.insert(0, str(GZ))
from robot_gazebo import scene as lab

CLASSES = yaml.safe_load(Path(__file__).with_name("classes.yaml").read_text())
NAMES = [item["name"] for item in CLASSES]
WORK = ROOT / ".work/vision"


def json_file(path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + "\n")


def fingerprint(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True).encode()).hexdigest()


def camera_rig(folder):
    urdf = folder / "robot.urdf"
    with urdf.open("w") as stream:
        subprocess.run(["xacro", str(DESC / "urdf/robot.urdf.xacro")], stdout=stream, check=True, timeout=15)
    sdf = subprocess.check_output(["ign", "sdf", "-p", str(urdf)], timeout=20)
    model = ET.fromstring(sdf).find("model")
    model.set("name", "dataset_rig")
    # 复制实体的全部可视几何，减少额外传感器开销，静态支架没有执行器。
    for node in model.findall("plugin"):
        model.remove(node)
    static = model.find("static")
    if static is None:
        static = ET.SubElement(model, "static")
    static.text = "true"
    for link in model.findall("link"):
        for sensor in link.findall("sensor"):
            if sensor.get("name") != "front_rgb":
                link.remove(sensor)
    base = model.find("link[@name='base_link']")
    rgb = base.find("sensor[@name='front_rgb']")
    mask = deepcopy(rgb)
    mask.attrib.update(name="training_instances", type="segmentation")
    mask.find("topic").text = "/dataset/instances"
    lab.tag(mask.find("camera"), "segmentation_type", "instance")
    base.append(mask)
    lab.tag(model, "pose", "0 0 0 0 0 0")
    return model


def array(node, key):
    return np.fromstring(node.findtext(key), sep=" ")


def bounds(model):
    lo, hi = [], []
    for link in model.findall("link"):
        xyz = array(link, "pose")[:3]
        geometry = link.find("visual/geometry")
        if geometry.find("box") is not None:
            size = array(geometry, "box/size")
        else:
            d = 2*float(geometry.findtext("cylinder/radius"))
            size = np.array([d, d, float(geometry.findtext("cylinder/length"))])
        lo.append(xyz-size/2)
        hi.append(xyz+size/2)
    return np.min(lo, axis=0), np.max(hi, axis=0)


def rectangle(pose, lower, upper, margin=0):
    x, y, _, yaw = pose
    cx, cy = (lower[:2]+upper[:2])/2
    c, s = math.cos(yaw), math.sin(yaw)
    return ((x+c*cx-s*cy, y+s*cx+c*cy), tuple(upper[:2]-lower[:2]+2*margin), math.degrees(yaw))


def wall_rectangles(architecture):
    out = []
    for link in architecture.findall("link"):
        if link.get("name") == "floor":
            continue
        x, y, _, _, _, yaw = array(link, "pose")
        size = array(link, "visual/geometry/box/size")
        out.append(((x, y), tuple(size[:2]), math.degrees(yaw)))
    return out


def intersects(a, b):
    return cv2.rotatedRectangleIntersection(a, b)[0] != cv2.INTERSECT_NONE


def vary_layout(scene, rng):
    palette = {k: lab.numbers(v) for k, v in scene["materials"].items()}
    walls = wall_rectangles(lab.architecture(scene, palette))
    fixed = {}
    extents = {}
    for name, obj in scene["objects"].items():
        if "support" in obj:
            continue
        m, _ = lab.furniture(name, scene["models"][obj["model"]], palette, obj)
        extents[name] = bounds(m)
        fixed[name] = rectangle(obj["pose"], *extents[name], margin=0.05)
    for name in fixed:
        item = scene["objects"][name]
        x, y, z, yaw = item["pose"]
        for _ in range(100):
            candidate = [x+rng.uniform(-0.65, 0.65), y+rng.uniform(-0.52, 0.52), z, yaw+rng.uniform(-0.85, 0.85)]
            rect = rectangle(candidate, *extents[name], margin=0.05)
            corners = cv2.boxPoints(rect)
            if (np.abs(corners) >= np.array(scene["floor"]["size"])/2).any():
                continue
            if any(intersects(rect, r) for r in walls + [r for n, r in fixed.items() if n != name]):
                continue
            item["pose"], fixed[name] = candidate, rect
            break


def prepare(folder, seed, index, rig):
    folder.mkdir(parents=True)
    rng = random.Random(seed)
    scene = yaml.safe_load((GZ / "config/indoor_lab.yaml").read_text())
    if index:
        vary_layout(scene, rng)
    original_appearance = index % 3 == 0
    if not original_appearance:
        for key, color in scene["materials"].items():
            shift = rng.uniform(0.68, 1.15)
            color[:3] = [min(1, max(0.025, v*shift + rng.uniform(-0.09, 0.09))) for v in color[:3]]
    path = lab.generate(scene, GZ / "worlds/indoor_lab.sdf.in", folder)
    root = ET.parse(path).getroot()
    world = root.find("world")
    world.set("name", "dataset_lab")
    # 全场静止，只加快采集世界的步进。传感器帧率和原相机完全相同。
    fps = float(rig.findtext(".//sensor[@name='front_rgb']/update_rate"))
    world.find("physics/max_step_size").text = str(0.5/fps)
    world.find("physics/real_time_factor").text = "3"
    lighting, surfaces = {}, {}
    if not original_appearance:
        for key in ("scene/ambient", "light/diffuse", "light/direction"):
            node = world.find(key)
            vals = array(world, key)
            if key.endswith("direction"):
                vals[:2] = [rng.uniform(-0.8, 0.8), rng.uniform(-0.7, 0.7)]
            else:
                vals[:3] = np.clip(vals[:3]*rng.uniform(0.62, 1.14), 0, 1)
            node.text = lighting[key] = lab.numbers(vals)
    objects = {}
    walls = wall_rectangles(world.find("model[@name='architecture']"))
    obstacles = list(walls)
    by_model = {item["model"]: i for i, item in enumerate(CLASSES)}
    counts = [0]*len(CLASSES)
    for name, obj in sorted(scene["objects"].items()):
        kind = obj["model"]
        cls = by_model[kind]
        counts[cls] += 1
        if counts[cls] >= 16 or cls >= 14:
            raise ValueError("实例调色板容量不足")
        label = (cls+1)*16 + counts[cls]
        model = world.find(f"model[@name='{name}']")
        if model is None:
            inc = next(n for n in world.findall("include") if n.findtext("name") == name)
            model = ET.parse(folder / "models" / kind / "model.sdf").getroot().find("model")
            model.set("name", name)
            model.append(deepcopy(inc.find("pose")))
            world.remove(inc)
            world.append(model)
        pose = array(model, "pose")[[0, 1, 2, 5]].tolist()
        low, high = bounds(model)
        if "support" not in obj:
            obstacles.append(rectangle(pose, low, high))
        plugin = ET.SubElement(model, "plugin", filename="ignition-gazebo-label-system",
                               name="ignition::gazebo::systems::Label")
        lab.tag(plugin, "label", str(label))
        if not original_appearance:
            rough, metal = rng.uniform(0.35, 0.95), rng.uniform(0.0, 0.30)
            surfaces[name] = [rough, metal]
            for mat in model.findall("link/visual/material"):
                workflow = ET.SubElement(ET.SubElement(mat, "pbr"), "metal")
                lab.tag(workflow, "roughness", str(rough))
                lab.tag(workflow, "metalness", str(metal))
        objects[label] = dict(name=name, model=kind, yolo=cls, semantic_id=cls+1, instance_id=label,
                              pose=pose, size=(high-low).tolist(), links=len(model.findall("link")))
    world.append(deepcopy(rig))
    lab.save(root, path)
    config = dict(scene=scene, lighting=lighting, surfaces=surfaces)
    record = dict(seed=seed, original_appearance=original_appearance, config_hash=fingerprint(config),
                  objects=objects, **config)
    json_file(folder / "scene.json", record)
    return path, record, obstacles


def viewpoint(rng, target, record, obstacles, mechanical):
    floor = record["scene"]["floor"]["size"]
    radius = 0.5*math.hypot(mechanical["body_length"], mechanical["wheel_separation"]+mechanical["wheel_width"])
    for _ in range(800):
        if target is None:
            x, y = [rng.uniform(-span/2, span/2) for span in floor]
            yaw = rng.uniform(-math.pi, math.pi)
        else:
            tx, ty, z, _ = target["pose"]
            angle = rng.uniform(-math.pi, math.pi)
            if NAMES[target["yolo"]] == "bottle":
                # 平视相机要在足够距离才能看到桌上瓶盖，也兼顾走廊低位的瓶子。
                near = max(0.75, (z + target["size"][2] - mechanical["camera_xyz_z"]) * 2.45 + 0.20)
                distance = rng.uniform(near, max(3.1, near+1.1))
            else:
                distance = rng.uniform(1.0, 4.6)
            x, y = tx+distance*math.cos(angle), ty+distance*math.sin(angle)
            yaw = math.atan2(ty-y, tx-x) + rng.uniform(-0.45, 0.45)
        if abs(x)+radius >= floor[0]/2 or abs(y)+radius >= floor[1]/2:
            continue
        rect = ((x, y), (2*radius, 2*radius), 0.0)
        if any(intersects(rect, wall) for wall in obstacles):
            continue
        return [x, y, mechanical["spawn_clearance"], yaw]
    raise RuntimeError("未找到无碰撞的底盘位姿")
