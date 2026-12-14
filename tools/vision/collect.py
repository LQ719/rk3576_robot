#!/usr/bin/env python3
"""独立 Fortress 采集。数据在同一文件系统的临时目录完整生成后一次发布。"""
import argparse
from collections import Counter
from contextlib import contextmanager
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import random
import select
import signal
import subprocess
import tempfile
import time
import uuid

import cv2
import numpy as np
from PIL import Image
import yaml

from detector import MIN_BOX_SIDE
from world import DESC, NAMES, ROOT, WORK, array, camera_rig, json_file, prepare, viewpoint


def visible_boxes(mask, objects):
    """只合并同一物体的可见像素，坐标右、下边界开区间。细小碎片也留在原始掩膜中。"""
    boxes, tiny = [], []
    for label in np.unique(mask):
        if not label:
            continue
        obj = objects[int(label)]
        x, y, w, h = cv2.boundingRect((mask == label).astype(np.uint8))
        pixels = int(np.count_nonzero(mask[y:y+h, x:x+w] == label))
        box = dict(instance_id=int(label), yolo=obj["yolo"], xyxy=[x, y, x+w, y+h], pixels=pixels)
        (tiny if min(w, h) < MIN_BOX_SIDE or pixels < 12 else boxes).append(box)
    return boxes, tiny


def informative(rgb):
    # 对缩小后的亮度图做检查，排除贴近单色墙体或渲染失败的画面。
    grey = cv2.cvtColor(cv2.resize(rgb, (80, 60), interpolation=cv2.INTER_AREA), cv2.COLOR_RGB2GRAY)
    return int(grey.max()) - int(grey.min()) >= 12 and grey.std() >= 2.0


def yolo_rows(boxes, width, height):
    for box in boxes:
        x, y, r, b = box["xyxy"]
        yield f"{box['yolo']} {(x+r)/(2*width):.8f} {(y+b)/(2*height):.8f} {(r-x)/width:.8f} {(b-y)/height:.8f}\n"


class UniqueImages:
    """先筛低频外观，再比较缩略图的平均像素差，覆盖不同批次的近重复。"""
    def __init__(self):
        self.hashes, self.features = set(), []

    def fingerprint(self, rgb):
        sha = hashlib.sha256(rgb).hexdigest()
        small = cv2.resize(rgb, (20, 15), interpolation=cv2.INTER_AREA).astype(np.int16)
        # 色彩均值的差是整幅缩略图平均绝对差的下界。
        return sha, small.mean(axis=(0, 1)), small

    def duplicate(self, feature):
        sha, mean, small = feature
        if sha in self.hashes:
            return "exact"
        for m, s in self.features:
            if np.abs(m-mean).mean() <= 2.5 and np.abs(s-small).mean() <= 2.5:
                return "near"
        return None

    def add(self, feature):
        sha, mean, small = feature
        self.hashes.add(sha)
        self.features.append((mean, small))


def stop_process(proc):
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            proc.wait(timeout=3)
            return
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=3)


@contextmanager
def renderer(folder, path, fps):
    helper = ROOT / "simulation_ws/install/robot_dataset/lib/robot_dataset/capture_pair"
    if not helper.is_file():
        raise RuntimeError("请运行 scripts/build.sh --packages-select robot_dataset")
    env = dict(os.environ, IGN_PARTITION="dataset-"+uuid.uuid4().hex, IGN_IP="127.0.0.1",
               XDG_CACHE_HOME=str(WORK/"cache"), IGN_LOG_PATH=str(folder))
    if "microsoft" in platform.release().lower():
        env.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
        env.setdefault("LP_NUM_THREADS", "5")
    with (folder/"render.log").open("w") as log:
        server = subprocess.Popen(["ign", "gazebo", "-s", "-r", "-v", "2", str(path)],
                                  start_new_session=True, env=env, stdout=log, stderr=log)
        try:
            helper_proc = subprocess.Popen([str(helper), "dataset_lab", str(folder), str(fps)],
                                          start_new_session=True, env=env, stdin=subprocess.PIPE,
                                          stdout=subprocess.PIPE, stderr=log, text=True, bufsize=1)
            try:
                yield helper_proc
            finally:
                helper_proc.stdin.close()
                stop_process(helper_proc)
        finally:
            stop_process(server)


def capture(proc, folder, pose):
    proc.stdin.write(" ".join(map(str, pose))+"\n")
    proc.stdin.flush()
    if not select.select([proc.stdout], [], [], 35)[0]:
        raise TimeoutError(f"采集超时，见 {folder}/render.log")
    fields = proc.stdout.readline().split()
    if len(fields) != 25:
        raise RuntimeError(f"采集器异常 {fields}，见 {folder}/render.log")
    stamp, applied, width, height = map(int, fields[:4])
    rgb, raw = [np.fromfile(folder/name, np.uint8).reshape(height, width, 3) for name in ("rgb.bin", "mask.bin")]
    return rgb, raw[:, :, 2].copy(), dict(stamp_ns=stamp, pose_stamp_ns=applied, width=width, height=height,
                                          K=list(map(float, fields[4:13])), P=list(map(float, fields[13:])))


def split_for(index):
    return {3: "val", 8: "val", 6: "test"}.get(index % 10, "train")


def run(args):
    out = args.output.resolve()
    if out.exists():
        raise FileExistsError(f"目标已存在 {out}")
    if args.count < 10 or args.batch_size < 5 or math.ceil(args.count/args.batch_size) < 7:
        raise ValueError("至少七个独立批次，每批至少五张，确保覆盖 train/val/test")
    if args.count > 120:
        if args.pilot is None:
            raise ValueError("先采集并审查试验集，再用 --pilot 指向通过审查的目录")
        from audit import verified_review
        verified_review(args.pilot)
    out.parent.mkdir(parents=True, exist_ok=True)
    stage = Path(tempfile.mkdtemp(prefix=out.name+".partial-", dir=out.parent))
    print(f"本轮临时目录 {stage}", flush=True)
    for split in ("train", "val", "test"):
        for group in ("images", "labels", "masks"):
            (stage/group/split).mkdir(parents=True)
    (stage/"scenes").mkdir()
    rig = camera_rig(stage)
    camera = rig.find(".//sensor[@name='front_rgb']")
    local_pose = array(camera, "pose")
    fps = float(camera.findtext("update_rate"))
    mechanical = yaml.safe_load((DESC/"config/robot.yaml").read_text())
    mechanical["camera_xyz_z"] = local_pose[2]
    unique = UniqueImages()
    reference_configs = set()
    reference_digest = None
    if args.holdout:
        # 新增盲测须排除已有配置和 RGB 近重复，所有新帧只进入 test。
        reference = args.holdout.resolve()
        reference_audit = json.loads((reference/"audit.json").read_text())
        if not reference_audit["passed"]:
            raise ValueError("参考数据集需要通过审核")
        from audit import digest
        reference_digest = digest(reference)
        if reference_digest != reference_audit["digest"]:
            raise ValueError("参考数据与通过审核的版本不一致")
        for line in (reference/"frames.jsonl").read_text().splitlines():
            sample = json.loads(line)
            reference_configs.add(sample["config_hash"])
            path = reference/"images"/sample["split"]/(sample["name"]+".png")
            with Image.open(path) as im:
                unique.add(unique.fingerprint(np.asarray(im.convert("RGB"))))
    started = time.monotonic()
    with (stage/"frames.jsonl").open("w") as ledger:
        for index, first in enumerate(range(0, args.count, args.batch_size)):
            batch = f"b{index:03d}"
            split = "test" if args.holdout else split_for(index)
            seed = args.seed + 104729*index
            folder = stage/"scenes"/batch
            path, record, obstacles = prepare(folder, seed, index+int(bool(args.holdout)), rig)
            if record["config_hash"] in reference_configs:
                raise ValueError("盲测场景与参考数据配置重复")
            target_count = min(args.batch_size, args.count-first)
            rng = random.Random(seed+17)
            objects = record["objects"]
            # 平衡采集焦点，含少量真正没有目标的负样本。其余可见实例一并标注。
            negative = max(1, round(target_count*0.06))
            focuses = [i % len(NAMES) for i in range(target_count-negative)] + [None]*negative
            rng.shuffle(focuses)
            drops = Counter()
            with renderer(folder, path, fps) as client:
                for j, cls in enumerate(focuses):
                    for _ in range(240):
                        target = None if cls is None else rng.choice([v for v in objects.values() if v["yolo"] == cls])
                        pose = viewpoint(rng, target, record, obstacles, mechanical)
                        rgb, mask, frame = capture(client, folder, pose)
                        if not informative(rgb):
                            drops["low_contrast"] += 1
                            continue
                        boxes, tiny = visible_boxes(mask, objects)
                        if target and not any(b["instance_id"] == target["instance_id"] and b["pixels"] >= 60 for b in boxes):
                            drops["occluded_focus"] += 1
                            continue
                        if target is None and (boxes or tiny):
                            drops["not_background"] += 1
                            continue
                        feature = unique.fingerprint(rgb)
                        duplicate = unique.duplicate(feature)
                        if duplicate:
                            drops[duplicate] += 1
                            continue
                        unique.add(feature)
                        break
                    else:
                        raise RuntimeError(f"{batch} 采集焦点 {cls} 重试耗尽")
                    name = f"{batch}_{j:04d}"
                    Image.fromarray(rgb).save(stage/"images"/split/(name+".png"), compress_level=2)
                    Image.fromarray(mask).save(stage/"masks"/split/(name+".png"), compress_level=2)
                    (stage/"labels"/split/(name+".txt")).write_text("".join(yolo_rows(boxes, frame["width"], frame["height"])))
                    x, y, z, yaw = pose
                    cx, cy, cz, cr, cp, ca = local_pose
                    camera_world = [x+math.cos(yaw)*cx-math.sin(yaw)*cy, y+math.sin(yaw)*cx+math.cos(yaw)*cy,
                                    z+cz, cr, cp, yaw+ca]
                    frame.update(name=name, split=split, batch=batch, config_hash=record["config_hash"], seed=seed,
                                 base_pose=pose, camera_pose=camera_world, focus=cls, sha256=feature[0], boxes=boxes,
                                 ignored_tiny=tiny)
                    ledger.write(json.dumps(frame, separators=(",", ":"))+"\n")
                ledger.flush()
            for name in ("rgb.bin", "mask.bin"):
                (folder/name).unlink()
            print(f"{batch} {split} {first+target_count}/{args.count} 舍弃 {dict(drops)}", flush=True)
            json_file(folder/"rejections.json", drops)
    (stage/"data.yaml").write_text(yaml.safe_dump(dict(path=str(out), train="images/train", val="images/val",
                                                       test="images/test", names=NAMES), sort_keys=False))
    json_file(stage/"collection.json", dict(count=args.count, batch_size=args.batch_size, seed=args.seed,
                                            holdout_reference=reference_digest, elapsed_s=time.monotonic()-started, camera_pose_base=local_pose.tolist(),
                                            fps=fps, hfov=float(camera.findtext("camera/horizontal_fov")),
                                            near=float(camera.findtext("camera/clip/near")),
                                            far=float(camera.findtext("camera/clip/far"))))
    stage.rename(out)
    print(out)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--count", type=int, default=100)
    p.add_argument("--batch-size", type=int, default=10)
    p.add_argument("--seed", type=int, default=3576)
    p.add_argument("--pilot", type=Path)
    p.add_argument("--holdout", type=Path, help="对照已审核的数据集，使用全新场景和图像采集独立盲测集")
    run(p.parse_args())
