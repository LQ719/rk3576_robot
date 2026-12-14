"""独立质量检查：对稀疏像素发射视线，与 SDF 的盒体和圆柱求交；仅用于审核。"""
import xml.etree.ElementTree as ET

import numpy as np


def rotation(roll, pitch, yaw):
    a, b, c = np.cos([roll, pitch, yaw])
    x, y, z = np.sin([roll, pitch, yaw])
    return np.array([[c*b, c*y*x-z*a, c*y*a+z*x], [z*b, z*y*x+c*a, z*y*a-c*x], [-y, b*x, b*a]])


def transform(node):
    p = list(map(float, node.findtext("pose", "0 0 0 0 0 0").split()))
    return np.array(p[:3]), rotation(*p[3:])


def primitives(path):
    items = []
    for model in ET.parse(path).findall("world/model"):
        if model.get("name") == "dataset_rig":
            continue  # 车体可见性由原生深度缓冲处理，独立几何审核范围为室内建筑和家具。
        label = int(model.findtext("plugin/label", "0"))
        p, R = transform(model)
        for link in model.findall("link"):
            q, Q = transform(link)
            for vis in link.findall("visual"):
                v, V = transform(vis)
                mesh = vis.find("geometry")
                if mesh.find("box") is not None:
                    size = np.fromstring(mesh.findtext("box/size"), sep=" ")/2
                else:
                    size = [float(mesh.findtext("cylinder/radius")), float(mesh.findtext("cylinder/length"))/2]
                items.append((label, p+R@(q+Q@v), R@Q@V, size))
    return items


def intersect(origin, d, size, near, far):
    with np.errstate(divide="ignore", invalid="ignore"):
        # 在零方向分量上加入极小正数，使平行于盒面且在盒外的射线正确落空。
        direction = np.where(np.abs(d) > 1e-12, d, 1e-12)
        if len(size) == 3:
            t1, t2 = (-size-origin)/direction, (size-origin)/direction
            lo, hi = np.minimum(t1, t2).max(axis=1), np.maximum(t1, t2).min(axis=1)
        else:
            radius, half = size
            a = (direction[:, :2]**2).sum(axis=1)
            b = direction[:, :2] @ origin[:2]
            disc = b*b-a*(origin[:2]@origin[:2]-radius**2)
            root = np.sqrt(np.maximum(0, disc))
            z1, z2 = (-half-origin[2])/direction[:, 2], (half-origin[2])/direction[:, 2]
            lo = np.maximum((-b-root)/a, np.minimum(z1, z2))
            hi = np.minimum((-b+root)/a, np.maximum(z1, z2))
            hi[disc < 0] = -np.inf
    t = np.where(lo >= near, lo, hi)
    return np.where((hi >= lo) & (t >= near) & (t <= far), t, np.inf)


def check(frame, mask, shapes, near, far):
    h, w = mask.shape
    v, u = np.mgrid[6:h:13, 7:w:13].reshape(2, -1)
    k = frame["K"]
    cam = frame["camera_pose"]
    dirs = np.stack([np.ones_like(u), (k[2]-u-0.5)/k[0], (k[5]-v-0.5)/k[4]], axis=1) @ rotation(*cam[3:]).T
    origin = np.array(cam[:3])
    best = np.full(u.size, np.inf)
    front_target = best.copy()
    label = np.zeros(u.size, np.uint8)
    for value, center, rot, size in shapes:
        t = intersect((origin-center)@rot, dirs@rot, size, near, far)
        if value:
            np.minimum(front_target, t, out=front_target)
        closer = t < best
        label[closer] = value
        best[closer] = t[closer]
    actual = mask[v, u]
    fg = (label != 0) | (actual != 0)
    hidden = (front_target < np.inf) & (label == 0)
    wrong = label != actual
    edge = np.zeros(np.count_nonzero(wrong), bool)
    if edge.size:
        # 邻域内能找到射线预期标签的误差单独计数，便于定位像素边缘与较大区域的偏差。
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                edge |= mask[np.clip(v[wrong]+dy, 0, h-1), np.clip(u[wrong]+dx, 0, w-1)] == label[wrong]
    return dict(rays=int(u.size), disagree=int(wrong.sum()), within_one_pixel=int(edge.sum()), foreground=int(fg.sum()),
                hidden_by_architecture=int(hidden.sum()), wrong_hidden=int(np.count_nonzero(actual[hidden])))
