#!/usr/bin/env python3
"""在电脑独立环境中微调 YOLOv8n，按最终验证集选择 best，再对独立 test 做一次评估。"""
import argparse
import json
import os
from pathlib import Path

from world import WORK, NAMES, json_file


def metrics(result):
    box = result.box
    classes = {}
    for row, cls in enumerate(box.ap_class_index):
        p, r, ap50, ap = box.class_result(row)
        classes[NAMES[int(cls)]] = dict(precision=float(p), recall=float(r), mAP50=float(ap50), mAP50_95=float(ap))
    if set(classes) != set(NAMES):
        raise ValueError("评估集没有覆盖五类")
    return dict(mAP50=float(box.map50), mAP50_95=float(box.map), classes=classes)


def run(args):
    os.environ.setdefault("YOLO_CONFIG_DIR", str(WORK/"ultra"))
    os.environ.setdefault("MPLCONFIGDIR", str(WORK/"cache/mpl"))
    os.environ.setdefault("XDG_CACHE_HOME", str(WORK/"cache"))
    os.environ.setdefault("TORCH_HOME", str(WORK/"cache/torch"))
    Path(os.environ["YOLO_CONFIG_DIR"]).mkdir(parents=True, exist_ok=True)
    import torch
    from ultralytics import YOLO
    from audit import digest
    data = args.dataset.resolve()
    audit = json.loads((data/"audit.json").read_text())
    if not all(audit["splits"].get(split) for split in ("train", "val", "test")):
        raise ValueError("训练需要含独立 train、val 和 test 的数据集")
    if not audit["passed"] or audit["digest"] != digest(data):
        raise ValueError("请先对训练数据执行 audit.py，确认数据未变动")
    out, weights = args.output.resolve(), args.weights.resolve(strict=True)
    out.mkdir(parents=True, exist_ok=args.resume)
    os.chdir(out)
    model = YOLO(out/"fit/weights/last.pt" if args.resume else weights)
    gpu = torch.cuda.is_available()
    device = 0 if gpu else "cpu"
    if gpu:
        free, total = torch.cuda.mem_get_info()
        batch = 16 if free >= 5.5*2**30 else 8 if free >= 3.5*2**30 else 4
        print(torch.cuda.get_device_name(0), f"空闲 {free/2**30:.2f} GiB；总量 {total/2**30:.2f} GiB", flush=True)
    else:
        batch = 4
    model.train(data=str(data/"data.yaml"), project=str(out), name="fit", exist_ok=True, epochs=args.epochs,
                patience=30, imgsz=640, batch=args.batch or batch, device=device, workers=args.workers, plots=True,
                seed=3576, cache=False, resume=args.resume)
    best = YOLO(out/"fit/weights/best.pt")
    if list(best.names.values()) != NAMES:
        raise ValueError("权重内嵌类别与数据集不一致")
    results = {}
    for split in ("val", "test"):
        result = best.val(data=str(data/"data.yaml"), split=split, device=device, imgsz=640, workers=args.workers,
                          batch=args.batch or batch, project=str(out), name=split, exist_ok=True, plots=True)
        results[split] = metrics(result)
    json_file(out/"metrics.json", results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--weights", type=Path, default=WORK/"assets/yolov8n.pt")
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--batch", type=int)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--resume", action="store_true")
    run(parser.parse_args())
