#!/usr/bin/env python3
"""在相同像素与阈值下比较 PT、ONNX、INT8，按有真值的类别统计检测指标。"""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import yaml
from detector import iou, letterbox


def load(path):
    return json.loads(path.read_text())


def rows(values):
    return np.array(values, dtype=float).reshape(-1, 6)


def class_metrics(frames, truth, class_id, gt_id):
    predictions = sorted([(box[4], name, box) for name, data in frames.items()
                          for box in data["detections"] if int(box[5]) == class_id], key=lambda v: -v[0])
    gt = {name: np.array([b["xyxy"] for b in boxes if b["yolo"] == gt_id]).reshape(-1, 4) for name, boxes in truth.items()}
    count = sum(map(len, gt.values()))
    aps, p25, r25 = [], 0., 0.
    for threshold in np.linspace(0.5, 0.95, 10):
        used = {name: np.zeros(len(boxes), bool) for name, boxes in gt.items()}
        tp, fp = [], []
        for score, name, box in predictions:
            overlaps = iou(np.array(box), gt[name])
            overlaps[used[name]] = -1
            match = len(overlaps) and overlaps.max() >= threshold
            if match:
                used[name][overlaps.argmax()] = True
            tp.append(int(bool(match)))
            fp.append(1-int(bool(match)))
        positives = np.cumsum(tp)
        precision = positives/np.maximum(1, positives+np.cumsum(fp))
        recall = positives/max(1, count)
        if threshold == 0.5:
            at = sum(p[0] >= 0.25 for p in predictions)
            if at:
                p25, r25 = float(precision[at-1]), float(recall[at-1])
        aps.append(float(np.mean([precision[recall >= r].max(initial=0.) for r in np.linspace(0, 1, 101)])))
    return dict(gt=count, detections=len(predictions), precision25=p25, recall25=r25,
                AP50=aps[0] if count else None, AP50_95=float(np.mean(aps)) if count else None)


def agreement(reference, other, conf):
    matched, delta, a_total, b_total = [], [], 0, 0
    for name in reference:
        a = rows(reference[name]["detections"])
        b = rows(other[name]["detections"])
        a, b = a[a[:, 4] >= conf], b[b[:, 4] >= conf]
        a_total += len(a)
        b_total += len(b)
        taken = np.zeros(len(b), bool)
        for box in a:
            overlaps = iou(box, b)
            overlaps[taken | (box[5] != b[:, 5])] = 0
            if len(b) and overlaps.max() >= 0.5:
                ix = overlaps.argmax()
                taken[ix] = True
                matched.append(float(overlaps[ix]))
                delta.append(abs(float(box[4]-b[ix, 4])))
    return dict(reference=a_total, other=b_total, matches=len(matched), mean_iou=np.mean(matched) if matched else None,
                mean_abs_score_diff=np.mean(delta) if delta else None)


def compare(dataset, split, files):
    names = yaml.safe_load((dataset/"data.yaml").read_text())["names"]
    truth = {f["name"]:f["boxes"] for f in map(json.loads, (dataset/"frames.jsonl").read_text().splitlines()) if f["split"] == split}
    reports = [load(f) for f in files]
    base = reports[0]
    if not truth or base["conf"] > 0.25:
        raise ValueError("需要有标注清单的非空划分，预测保留分数下限应不高于 0.25")
    # 原 COCO 量化参数只能在电脑重建。自定义模型可以直接核对待部署的二进制。
    if base["nc"] != 80:
        compiled = {r["compiled_rknn_sha256"] for r in reports if "compiled_rknn_sha256" in r}
        if len(compiled) > 1:
            raise ValueError("后端所用的自定义 RKNN 文件摘要不一致")
    for name in truth:
        rgb = cv2.cvtColor(cv2.imread(str(dataset/"images"/split/(name+".png"))), cv2.COLOR_BGR2RGB)
        square, _ = letterbox(rgb, base["pad"])
        if name not in base["frames"] or hashlib.sha256(square).hexdigest() != base["frames"][name]["input_sha256"]:
            raise ValueError(f"{name} 预测的输入与带标注的原图不匹配")
    summary = dict(split=split, images=len(truth), floor=base["conf"], nms_iou=base["iou"], pad=base["pad"], min_side=base.get("min_side", 0),
                   per_backend={}, versus_first={})
    for report in reports:
        if (any(report[k] != base[k] for k in ("nc", "conf", "pad", "iou")) or report["frames"].keys() != truth.keys()
                or report.get("min_side", 0) != base.get("min_side", 0)):
            raise ValueError("采样、类别数或阈值不一致")
        if any(row["input_sha256"] != base["frames"][n]["input_sha256"] for n, row in report["frames"].items()):
            raise ValueError("后端收到的 RGB 像素不一致")
        mapping = {"table":60, "chair":56, "bottle":39} if report["nc"] == 80 else {n:i for i,n in enumerate(names)}
        key = report["backend"]
        if key in summary["per_backend"]:
            raise ValueError("后端重复")
        stats = {n:class_metrics(report["frames"], truth, mapping[n], i) if n in mapping else None for i,n in enumerate(names)}
        valid = [s for s in stats.values() if s and s["gt"]]
        summary["per_backend"][key] = dict(classes=stats, mAP50=np.mean([s["AP50"] for s in valid]),
                                           mAP50_95=np.mean([s["AP50_95"] for s in valid]),
                                           model_sha256=report["model_sha256"])
        if "compiled_rknn_sha256" in report:
            summary["per_backend"][key]["compiled_rknn_sha256"] = report["compiled_rknn_sha256"]
        if report is not base:
            summary["versus_first"][key] = {str(t):agreement(base["frames"], report["frames"], t) for t in (base["conf"], 0.25)}
    return summary


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("dataset", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("predictions", nargs="+", type=Path)
    p.add_argument("--split", choices=["train", "val", "test"], default="test")
    args = p.parse_args()
    result = compare(args.dataset, args.split, args.predictions)
    args.output.write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False)+"\n")
    print(args.output)
