#!/usr/bin/env python3
"""导出与现有 Rockchip Model Zoo 相同的三尺度九输出 ONNX，并从训练批次选取校准图。"""
import argparse
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
import random
from types import MethodType

import cv2

from detector import CUSTOM_PAD, MIN_BOX_SIDE, letterbox, validate_shapes
from world import NAMES, WORK, json_file


def branch_forward(head, features):
    outputs = []
    for i, feature in enumerate(features):
        distance = head.cv2[i](feature)
        scores = head.cv3[i](feature).sigmoid()
        outputs.extend([distance, scores, scores.sum(dim=1, keepdim=True).clamp(0, 1)])
    return tuple(outputs)


def export(weights, out):
    import onnx
    import torch
    from ultralytics import YOLO
    torch.set_num_threads(3)
    network = YOLO(weights).model.cpu().float().fuse(verbose=False).eval()
    if list(network.names.values()) != NAMES:
        raise ValueError(f"权重类别错误 {network.names}")
    head = network.model[-1]
    if head.reg_max != 16 or head.stride.tolist() != [8, 16, 32] or head.end2end:
        raise ValueError("模型不是支持的 YOLOv8 检测头")
    # 只替换内存中导出副本的 forward，保留经训练的回归卷积和分类卷积。
    head.forward = MethodType(branch_forward, head)
    labels = [f"{kind}_s{s}" for s in (8, 16, 32) for kind in ("dfl", "scores", "sum")]
    path = out/"best.onnx"
    with torch.inference_mode():
        torch.onnx.export(network, torch.zeros(1, 3, 640, 640), str(path), opset_version=12,
                          input_names=["images"], output_names=labels, do_constant_folding=True)
    graph = onnx.load(path)
    onnx.checker.check_model(graph)
    shapes = [[d.dim_value for d in output.type.tensor_type.shape.dim] for output in graph.graph.output]
    validate_shapes(shapes, len(NAMES))
    return dict(names=labels, shapes=shapes)


def calibrate(data, out, count):
    groups = defaultdict(list)
    frames = [json.loads(line) for line in (data/"frames.jsonl").read_text().splitlines()]
    for f in frames:
        if f["split"] == "train":
            groups[f["batch"], f["focus"]].append(f)
    if sum(map(len, groups.values())) < count:
        raise ValueError("训练集校准图不足")
    rng = random.Random(3576)
    for items in groups.values():
        rng.shuffle(items)
    keys = list(groups)
    rng.shuffle(keys)
    selected = []
    while len(selected) < count:
        for key in keys:
            if groups[key]:
                selected.append(groups[key].pop())
            if len(selected) == count:
                break
    folder = out/"calibration"
    folder.mkdir()
    paths, sources = [], []
    for f in selected:
        path = data/"images/train"/(f["name"]+".png")
        bgr = cv2.imread(str(path))
        if hashlib.sha256(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)).hexdigest() != f["sha256"]:
            raise ValueError(f"训练 RGB 摘要不匹配 {path}")
        # PNG 文件经 OpenCV BGR 编码，校准器读入 RGB，边框填充与板上推理完全相同。
        padded, _ = letterbox(bgr)
        dest = folder/path.name
        if not cv2.imwrite(str(dest), padded):
            raise IOError(dest)
        paths.append(str(dest.resolve()))
        sources.append(dict(image="images/train/"+path.name, batch=f["batch"], stamp_ns=f["stamp_ns"], sha256=f["sha256"]))
    (out/"calibration.txt").write_text("\n".join(paths)+"\n")
    json_file(out/"calibration.json", sources)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("weights", type=Path)
    p.add_argument("dataset", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--count", type=int, default=128)
    a = p.parse_args()
    os.environ.setdefault("YOLO_CONFIG_DIR", str(WORK/"ultra"))
    os.environ.setdefault("MPLCONFIGDIR", str(WORK/"cache/mpl"))
    os.environ.setdefault("XDG_CACHE_HOME", str(WORK/"cache"))
    Path(os.environ["YOLO_CONFIG_DIR"]).mkdir(parents=True, exist_ok=True)
    out = a.output.resolve()
    out.mkdir(parents=True)
    (out/"classes.txt").write_text("\n".join(NAMES)+"\n")
    contract = export(a.weights.resolve(strict=True), out)
    calibrate(a.dataset.resolve(), out, a.count)
    json_file(out/"model.json", dict(classes=NAMES, nc=len(NAMES), target="rk3576", input="RGB uint8 NHWC",
                                   size=640, pad=CUSTOM_PAD, min_side=MIN_BOX_SIDE, conf=0.25, nms_iou=0.45, outputs=contract,
                                   pt_sha256=hashlib.sha256(a.weights.read_bytes()).hexdigest(),
                                   onnx_sha256=hashlib.sha256((out/"best.onnx").read_bytes()).hexdigest()))
