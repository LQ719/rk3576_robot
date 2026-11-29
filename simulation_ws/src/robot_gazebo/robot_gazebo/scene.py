"""把实验室 YAML 展开成 Fortress 可直接读取的本地 SDF 世界和模型库。"""
import argparse
from copy import deepcopy
from graphlib import TopologicalSorter
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import yaml


def number(value):
    # Python 的 bool 继承自 int。这里按具体类型检查，避免把 YAML 的 true/false 当作数值。
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"需要有限数值，实际为 {value!r}")
    return value


def positive(value):
    if number(value) <= 0:
        raise ValueError(f"尺寸和缩放必须大于零，实际为 {value}")
    return value


def vector(values, length, check=number):
    # 坐标只要求有限，尺寸和缩放由调用方传入 positive 逐分量检查。
    if not isinstance(values, list) or len(values) != length:
        raise ValueError(f"需要 {length} 个分量，实际为 {values!r}")
    return tuple(check(v) for v in values)


def identifier(name):
    # 名称会用于 SDF 元素、model:// 引用及模型子目录，三处采用同一字符范围。
    if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_-]*", name):
        raise ValueError(f"无效的模型、零件或世界名称 {name!r}")
    return name


def numbers(values):
    return " ".join(format(v, ".12g") for v in values)


def tag(parent, key, value):
    ET.SubElement(parent, key).text = value


def save(root, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(root, space="  ")
    path.write_bytes(ET.tostring(root, encoding="utf-8", xml_declaration=True) + b"\n")


def static_model(name):
    model = ET.Element("model", name=identifier(name))
    tag(model, "static", "true")
    return model


def add_link(model, name, pose, size, rgba, solid=True):
    # 三个尺寸分量表示长方体，两个表示圆柱的半径和高度。pose 描述零件中心。
    link = ET.SubElement(model, "link", name=identifier(name))
    tag(link, "pose", numbers(pose))
    geometry = ET.Element("geometry")
    if len(size) == 3:
        tag(ET.SubElement(geometry, "box"), "size", numbers(size))
    else:
        cyl = ET.SubElement(geometry, "cylinder")
        tag(cyl, "radius", numbers(size[:1]))
        tag(cyl, "length", numbers(size[1:]))
    # 可碰撞零件的碰撞与可视几何取自同一形状，装饰件只生成 visual。
    if solid:
        ET.SubElement(link, "collision", name="solid").append(deepcopy(geometry))
    visual = ET.SubElement(link, "visual", name="surface")
    visual.append(geometry)
    material = ET.SubElement(visual, "material")
    for key in ("ambient", "diffuse"):
        tag(material, key, rgba)


def architecture(scene, palette):
    floor, walls = scene["floor"], scene["walls"]
    length, width = vector(floor["size"], 2, positive)
    depth = positive(floor["thickness"])
    thick = positive(walls["thickness"])
    outer, inner = positive(walls["outer_height"]), positive(walls["inner_height"])
    if 2 * thick >= min(length, width):
        raise ValueError("两面外墙的厚度之和必须小于地面长和宽")
    model = static_model("architecture")
    # 地面顶面取 z=0。南北墙通长，东西墙扣除两端墙厚，让四角恰好相接。
    add_link(model, "floor", (0, 0, -depth/2, 0, 0, 0), (length, width, depth), palette[floor["material"]])
    for side, sign in (("north", 1), ("south", -1), ("west", -1), ("east", 1)):
        if side in ("north", "south"):
            xy, size = (0, sign*(width-thick)/2), (length, thick, outer)
        else:
            xy, size = (sign*(length-thick)/2, 0), (thick, width-2*thick, outer)
        add_link(model, side, (*xy, outer/2, 0, 0, 0), size, palette[walls["boundary"][side]])

    def endpoint(values):
        # min/max 指向相应外墙的内表面，室内隔墙可随地面长宽自动延伸。
        x, y = vector(values, 2, lambda v: v)
        def coord(v, span):
            limit = span/2 - thick
            if v == "min":
                return -limit
            if v == "max":
                return limit
            return number(v)
        return coord(x, length), coord(y, width)

    for name, wall in scene["partitions"].items():
        if name in ("floor", "north", "south", "west", "east"):
            raise ValueError(f"隔墙与建筑构件重名 {name}")
        x1, y1 = endpoint(wall["start"])
        x2, y2 = endpoint(wall["end"])
        dx, dy = x2-x1, y2-y1
        span = math.hypot(dx, dy)
        if span == 0:
            raise ValueError(f"隔墙 {name} 的端点重合")
        h = positive(wall.get("height", inner))
        t = positive(wall.get("thickness", thick))
        # SDF 盒体按中心和偏航定位，因此用端点中点、连线方向和实际长度表示斜墙。
        pose = ((x1+x2)/2, (y1+y2)/2, h/2, 0, 0, math.atan2(dy, dx))
        add_link(model, name, pose, (span, t, h), palette[wall["material"]])
    return model


def furniture(name, spec, palette, instance):
    # 原型和实例的逐轴缩放相乘，同时作用于零件尺寸和中心位置。
    model = static_model(name)
    base = vector(spec.get("scale", [1, 1, 1]), 3, positive)
    factor = vector(instance.get("scale", [1, 1, 1]), 3, positive)
    sx, sy, sz = (a*b for a, b in zip(base, factor))
    recolor = instance.get("recolor", {})
    used = set()
    top = None
    for part in spec["parts"]:
        if ("box" in part) == ("cylinder" in part):
            raise ValueError(f"{name} 的每组零件须指定一种形状")
        if "box" in part:
            x, y, z = vector(part["box"], 3, positive)
            size = (x*sx, y*sy, z*sz)
        else:
            # SDF 圆柱只有一个半径，水平两轴必须等比缩放。
            if not math.isclose(sx, sy):
                raise ValueError(f"圆柱模型 {name} 的 X 和 Y 缩放必须相等")
            r, h = vector(part["cylinder"], 2, positive)
            size = (r*sx, h*sz)
        material = part["material"]
        used.add(material)
        rgba = palette[recolor.get(material, material)]
        solid = part.get("solid", True)
        if type(solid) is not bool:
            raise ValueError(f"{name} 的 solid 需要 YAML 布尔值")
        for link, center in part["centers"].items():
            if model.find(f"link[@name='{identifier(link)}']") is not None:
                raise ValueError(f"{name} 内零件重名 {link}")
            x, y, z = vector(center, 3)
            add_link(model, link, (x*sx, y*sy, z*sz, 0, 0, 0), size, rgba, solid)
            if solid:
                # 承托高度取最高碰撞体的顶面，胶带等纯外观零件不会垫高上面的物体。
                edge = z*sz + size[-1]/2
                top = edge if top is None else max(top, edge)
    if top is None or recolor.keys() - used:
        raise ValueError(f"{name} 需要碰撞体，recolor 的键须为该模型使用的材质")
    return model, top


def generate(scene, template, output):
    """每次启动使用独立输出目录。构建时用同一函数导出默认 SDF 和 model:// 目录。"""
    tree = ET.parse(template)
    world = tree.getroot().find("world")
    world.set("name", identifier(scene["name"]))
    vector(scene["spawn"], 3)
    palette = {}
    for key, color in scene["materials"].items():
        channels = vector(color, 4)
        if min(channels) < 0 or max(channels) > 1:
            raise ValueError(f"材质 {key} 的 RGBA 须在 [0,1] 内")
        palette[key] = numbers(channels)
    world.append(architecture(scene, palette))
    heights = {}
    files = {}
    # 每个原型导出到独立 model:// 目录，同时保留其顶面高度供布局使用。
    for name, spec in scene["models"].items():
        model, heights[name] = furniture(name, spec, palette, {})
        root = ET.Element("sdf", version="1.8")
        root.append(model)
        folder = output / "models" / name
        files[folder / "model.sdf"] = root
        meta = ET.Element("model")
        tag(meta, "name", name)
        tag(meta, "version", "1.0")
        ET.SubElement(meta, "sdf", version="1.8").text = "model.sdf"
        files[folder / "model.config"] = meta

    objects = scene["objects"]
    # 先放置承托物，再定位其上的实例。YAML 中物体的顺序不限，循环承托关系会在排序时失败。
    dependencies = TopologicalSorter()
    for name, item in objects.items():
        identifier(name)
        if name in ("architecture", "rk_rover"):
            raise ValueError(f"场景实例名称已被占用 {name}")
        parent = item.get("support")
        if parent is not None and parent not in objects:
            raise ValueError(f"{name} 的承托物不存在 {parent}")
        dependencies.add(name, *([parent] if parent is not None else []))
    placed = {}
    for name in dependencies.static_order():
        item = objects[name]
        kind = item["model"]
        h = heights[kind]
        # 实例覆盖几何或颜色时内联完整模型，其余实例共用本地原型。
        if "scale" in item or "recolor" in item:
            node, h = furniture(name, scene["models"][kind], palette, item)
            world.append(node)
        else:
            node = ET.SubElement(world, "include")
            tag(node, "uri", "model://" + kind)
            tag(node, "name", name)
        x, y, z, yaw = vector(item["pose"], 4)
        if "support" in item:
            # 平面偏移随承托物偏航旋转，竖向偏移从承托物的世界顶面高度起算。
            px, py, top, angle = placed[item["support"]]
            c, s = math.cos(angle), math.sin(angle)
            x, y = px+c*x-s*y, py+s*x+c*y
            z, yaw = top+z, angle+yaw
        tag(node, "pose", numbers((x, y, z, 0, 0, yaw)))
        placed[name] = (x, y, z+h, yaw)
    path = output / "worlds/indoor_lab.sdf"
    files[path] = tree.getroot()
    # 先完成整个布局的解析和校验，避免错误的承托关系覆盖上一次导出的模型。
    (output / "models").mkdir(parents=True, exist_ok=True)
    for destination, root in files.items():
        save(root, destination)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--template", type=Path)
    args = parser.parse_args()
    # 默认先在源码目录查找模板。独立安装的模块可通过 ament 索引定位共享目录里的模板。
    template = args.template or Path(__file__).resolve().parents[1] / "worlds/indoor_lab.sdf.in"
    if not template.exists() and args.template is None:
        from ament_index_python.packages import get_package_share_directory
        template = Path(get_package_share_directory("robot_gazebo")) / "worlds/indoor_lab.sdf.in"
    print(generate(yaml.safe_load(args.config.read_text()), template, args.output))


if __name__ == "__main__":
    main()
