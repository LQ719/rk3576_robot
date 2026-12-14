#!/usr/bin/env python3
"""逐张检查数据和稀疏射线遮挡，输出 RGB、带框图、实例轮廓和可翻页的联系表。"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from PIL import Image, ImageDraw
import yaml

from collect import UniqueImages, informative, visible_boxes, yolo_rows
from geometry_check import check, primitives
from world import CLASSES, NAMES, fingerprint, json_file

COLORS = [(255, 193, 50), (60, 185, 255), (248, 91, 80), (188, 116, 255), (27, 231, 129)]


def read(path):
    return json.loads(path.read_text())


def require(predicate, message):
    if not predicate:
        raise ValueError(message)


def overlay(rgb, mask, boxes):
    out = rgb.copy()
    for b in boxes:
        color = COLORS[b["yolo"]]
        contours, _ = cv2.findContours((mask == b["instance_id"]).astype(np.uint8), cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(out, contours, -1, color, 1)
        x, y, r, d = b["xyxy"]
        cv2.rectangle(out, (x, y), (r-1, d-1), color, 2)
        caption = f'{NAMES[b["yolo"]]} #{b["instance_id"]}'
        text_y = min(max(16, y+15), out.shape[0]-3)
        width = cv2.getTextSize(caption, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)[0][0]
        text_x = max(0, min(x, out.shape[1]-width-4))
        cv2.rectangle(out, (text_x, text_y-14), (text_x+width+4, text_y+3), (20, 20, 20), -1)
        cv2.putText(out, caption, (text_x+2, text_y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
    return Image.fromarray(out)


def digest(dataset):
    result = hashlib.sha256()
    for group in ("images/*/*.png", "labels/*/*.txt", "masks/*/*.png", "scenes/*/scene.json",
                  "scenes/*/worlds/*.sdf", "frames.jsonl", "collection.json", "data.yaml"):
        for path in sorted(dataset.glob(group)):
            result.update(str(path.relative_to(dataset)).encode())
            result.update(path.read_bytes())
    return result.hexdigest()


def check_inventory(record, path):
    expected = record["scene"]["objects"]
    by_model = {entry["model"]: i for i, entry in enumerate(CLASSES)}
    labels = {m.get("name"): int(m.findtext("plugin/label")) for m in ET.parse(path).findall("world/model")
              if m.find("plugin/label") is not None}
    require(set(labels) == set(expected) and len(set(labels.values())) == len(labels), "模型标签重复或缺失")
    require({int(key) for key in record["objects"]} == set(labels.values()), "SDF 和实例清单不一致")
    for name, obj in expected.items():
        value = labels[name]
        item = record["objects"][str(value)]
        cls = by_model[obj["model"]]
        require(item["name"] == name and item["model"] == obj["model"] and item["instance_id"] == value
                and item["yolo"] == cls and item["semantic_id"] == cls+1 and value//16 == cls+1,
                f"{name} 的实例或语义映射错误")


def verified_review(dataset):
    dataset = dataset.resolve()
    report = read(dataset/"audit.json")
    review = read(dataset/"review.json")
    require(report["passed"] and report["images"] >= 90 and review["digest"] == report["digest"] == digest(dataset)
            and bool(review["note"].strip()), "试验集未通过复核或复核后内容已变动")


def audit(dataset, sample=None):
    dataset = dataset.resolve()
    frames = [json.loads(row) for row in (dataset/"frames.jsonl").read_text().splitlines()]
    cfg = read(dataset/"collection.json")
    names = set((f["split"], f["name"]) for f in frames)
    require(len(names) == len(frames) == cfg["count"], "帧清单有重复或缺失")
    spec = yaml.safe_load((dataset/"data.yaml").read_text())
    require(spec["names"] == NAMES and all(spec[s] == "images/"+s for s in ("train", "val", "test")), "类别或划分路径错误")
    for group, ext in (("images", ".png"), ("labels", ".txt"), ("masks", ".png")):
        actual = {(p.parent.name, p.stem) for p in (dataset/group).glob("*/*") if p.is_file() and p.suffix == ext}
        require(actual == names, f"{group} 与采集清单不一一对应")
    unique = UniqueImages()
    configs, batches, scenes, shapes, last = {}, {}, {}, {}, {}
    counts, splits, backgrounds, small, tiny, geom, dups = [Counter() for _ in range(7)]
    per_split, sizes = defaultdict(Counter), defaultdict(list)
    worst = 0
    low_contrast = []
    mismatches = []
    pages = dataset/"previews"
    pages.mkdir(exist_ok=True)
    # 试验集全部生成缩略图，全量数据按帧清单等间距抽样。
    preview_indices = set(np.linspace(0, len(frames)-1, min(100, len(frames)), dtype=int))
    tiles = []
    for i, f in enumerate(frames):
        batch, split, name = f["batch"], f["split"], f["name"]
        folder = dataset/"scenes"/batch
        if batch not in scenes:
            rec = read(folder/"scene.json")
            require(rec["config_hash"] == fingerprint({k: rec[k] for k in ("scene", "lighting", "surfaces")}), "场景摘要错误")
            check_inventory(rec, folder/"worlds/indoor_lab.sdf")
            scenes[batch] = rec
            shapes[batch] = primitives(folder/"worlds/indoor_lab.sdf")
        rec = scenes[batch]
        require(f["config_hash"] == rec["config_hash"] and f["seed"] == rec["seed"], name+" 场景溯源错误")
        require(configs.setdefault(f["config_hash"], split) == split and batches.setdefault(batch, split) == split,
                name+" 场景或批次跨集合")
        require(f["stamp_ns"] >= f["pose_stamp_ns"]+round(2e9/cfg["fps"]) and f["stamp_ns"] > last.get(batch, -1),
                name+" 时间回读错误")
        last[batch] = f["stamp_ns"]
        rgb = np.asarray(Image.open(dataset/"images"/split/(name+".png")).convert("RGB"))
        mask = np.asarray(Image.open(dataset/"masks"/split/(name+".png")))
        require(mask.shape == (f["height"], f["width"]) == rgb.shape[:2], name+" 尺寸错误")
        if not informative(rgb):
            low_contrast.append(name)
        signature = unique.fingerprint(rgb)
        require(signature[0] == f["sha256"], name+" RGB 摘要不一致")
        duplicate = unique.duplicate(signature)
        if duplicate:
            dups[duplicate] += 1
        unique.add(signature)
        objects = {int(k): v for k, v in rec["objects"].items()}
        boxes, ignored = visible_boxes(mask, objects)
        require(boxes == f["boxes"] and ignored == f["ignored_tiny"], name+" 实例与掩膜不匹配")
        expected = "".join(yolo_rows(boxes, f["width"], f["height"]))
        require(expected == (dataset/"labels"/split/(name+".txt")).read_text(), name+" YOLO 类别、边界或数量错误")
        require(len({b["instance_id"] for b in boxes}) == len(boxes), name+" 物体被重复标记")
        splits[split] += 1
        backgrounds[split] += int(not boxes)
        for b in ignored:
            tiny[NAMES[b["yolo"]]] += 1
        for b in boxes:
            cls = NAMES[b["yolo"]]
            x, y, r, d = b["xyxy"]
            require(0 <= x < r <= f["width"] and 0 <= y < d <= f["height"], name+" 框越界")
            counts[cls] += 1
            per_split[split][cls] += 1
            small[cls] += int((r-x)*(d-y) < 32**2)
            sizes[cls].append([r-x, d-y, b["pixels"]])
        rays = check(f, mask, shapes[batch], cfg["near"], cfg["far"])
        geom.update(rays)
        if rays["disagree"]:
            mismatches.append((rays["disagree"], name))
        worst = max(worst, rays["disagree"]/rays["rays"])
        if i in preview_indices or name == sample:
            image = overlay(rgb, mask, boxes)
            if name == sample:
                panel = Image.new("RGB", (2*image.width, image.height))
                panel.paste(Image.fromarray(rgb))
                panel.paste(image, (image.width, 0))
                panel.save(pages/(name+".jpg"), quality=94)
            if i in preview_indices:
                tile = Image.new("RGB", (320, 258))
                tile.paste(image.resize((320, 240), Image.Resampling.BILINEAR if hasattr(Image, "Resampling") else Image.BILINEAR))
                ImageDraw.Draw(tile).text((4, 241), f"{split}  {name}", fill="white")
                tiles.append(tile)
    for start in range(0, len(tiles), 12):
        sheet = Image.new("RGB", (4*320, 3*258))
        for i, tile in enumerate(tiles[start:start+12]):
            sheet.paste(tile, (i%4*320, i//4*258))
        sheet.save(pages/f"page-{start//12+1:02d}.jpg", quality=91)
    agreement = 1-geom["disagree"]/geom["rays"]
    fg_agreement = 1-geom["disagree"]/max(1, geom["foreground"])
    minimum = 300 if len(frames) >= 1800 else 1
    expected_splits = ("test",) if cfg.get("holdout_reference") else ("train", "val", "test")
    passed = (set(splits) == set(expected_splits) and not dups and not low_contrast and all(counts[n] >= minimum for n in NAMES) and
              all(all(per_split[s][n] > 0 for n in NAMES) for s in expected_splits) and
              agreement > 0.99 and fg_agreement > 0.975 and worst < 0.035 and geom["hidden_by_architecture"] > 0)
    report = dict(passed=bool(passed), images=len(frames), splits=splits, classes=counts, per_split=per_split,
                  backgrounds=backgrounds, small_bbox_under_32sq=small, ignored_tiny=tiny, duplicates=dups, low_contrast=low_contrast,
                  duplicate_rate=sum(dups.values())/len(frames), batches=len(batches), configs=len(configs),
                  original_appearance=sum(1 for f in frames if scenes[f["batch"]]["original_appearance"]),
                  size_p50_xy_pixels={n:np.median(v, axis=0).tolist() for n,v in sizes.items()},
                  geometry=dict(**geom, agreement=agreement, foreground_agreement=fg_agreement, worst_error=worst,
                                frames_with_disagreements=sorted(mismatches, reverse=True)[:20]),
                  digest=digest(dataset))
    json_file(dataset/"audit.json", report)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--image", help="额外导出该帧全分辨率原图与带框图")
    parser.add_argument("--review-note", help="看过预览后记录复核结论，与本次数据摘要绑定")
    args = parser.parse_args()
    result = audit(args.dataset, args.image)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    if not result["passed"]:
        raise SystemExit(1)
    if args.review_note:
        json_file(args.dataset/"review.json", dict(digest=result["digest"], note=args.review_note))
