#!/usr/bin/env python3
"""训练工具专项回归。在线项启动临时 Fortress 检查同一家具在墙两侧的可见性。"""
import argparse
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"tools/vision"))
from board_live import rgb_pixels
from collect import UniqueImages, capture, informative, renderer, visible_boxes, yolo_rows
from compare import class_metrics
from detector import decode_heads, letterbox, postprocess, validate_shapes
from world import WORK, camera_rig, prepare


class Vision(unittest.TestCase):
    def test_visible_instances(self):
        mask = np.zeros((40, 80), np.uint8)
        mask[:4, :24] = mask[20:24, :4] = 17
        mask[10:20, 30:40] = 18
        mask[30, 40] = 82
        boxes, tiny = visible_boxes(mask, {17:{"yolo":0}, 18:{"yolo":0}, 82:{"yolo":4}})
        self.assertEqual([b["xyxy"] for b in boxes], [[0, 0, 24, 24], [30, 10, 40, 20]])
        self.assertEqual([b["instance_id"] for b in tiny], [82])
        self.assertEqual(len(list(yolo_rows(boxes, 80, 40))), 2)

    def test_decoder_and_nms(self):
        image = np.zeros((480, 640, 3), np.uint8)
        square, geo = letterbox(image, 114)
        self.assertEqual(geo, (1., 1., 0, 80, 640, 480))
        self.assertEqual(square[0, 0].tolist(), [114]*3)
        shapes = [(1, c, g, g) for g in (80, 40, 20) for c in (64, 5, 1)]
        with self.assertRaises(ValueError):
            validate_shapes(shapes, 80)
        with self.assertRaisesRegex(ValueError, "反量化"):
            decode_heads([np.zeros(s, np.int8) for s in shapes], 5, 0.25)
        outputs = [np.zeros(s, np.float32) for s in shapes]
        for side in range(4):
            outputs[0][0, side*16+2, 20, 40] = 40
        outputs[1][0, 4, 20, 40] = 0.97
        found = decode_heads(outputs, 5, 0.25)
        second = found.copy()
        second[:, 5] = 3
        rows = postprocess(np.vstack((found, found, second)), geo)
        self.assertEqual(len(rows), 2)
        self.assertEqual(set(rows[:, 5]), {3, 4})
        np.testing.assert_allclose(rows[0, :4], [308, 68, 340, 100])
        # 黑边诊断中出现过仅伸入原图一像素的伪柜体。正常截断的可见物体仍要保留。
        border = np.array([[0, 1, 500, 81, .95, 3], [100, 75, 160, 110, .9, 1]])
        self.assertEqual(len(postprocess(border, geo, min_side=0)), 2)
        clipped = postprocess(border, geo, min_side=3)
        np.testing.assert_allclose(clipped[:, :4], [[100, 0, 160, 30]])

    def test_evaluation_matching(self):
        truth = {"one": [{"yolo": 0, "xyxy": [0, 0, 16, 16]}]}
        preds = {"one": {"detections": [[0, 0, 16, 16, 0.95, 0], [0, 0, 16, 16, 0.9, 0]]}}
        metric = class_metrics(preds, truth, 0, 0)
        self.assertEqual((metric["precision25"], metric["recall25"]), (0.5, 1.0))
        self.assertEqual((metric["AP50"], metric["AP50_95"]), (1., 1.))
        self.assertIsNone(class_metrics(preds, truth, 1, 1)["AP50"])

    def test_padded_rgb(self):
        from types import SimpleNamespace
        msg = SimpleNamespace(encoding="rgb8", width=2, height=2, step=8, data=bytes(range(16)))
        self.assertEqual(rgb_pixels(msg)[1, 0].tolist(), [8, 9, 10])
        msg.encoding = "bgr8"
        with self.assertRaises(ValueError):
            rgb_pixels(msg)

    def test_duplicates(self):
        hist = UniqueImages()
        im = np.full((40, 80, 3), 12, np.uint8)
        self.assertFalse(informative(im))
        f = hist.fingerprint(im)
        hist.add(f)
        self.assertEqual(hist.duplicate(f), "exact")
        self.assertEqual(hist.duplicate(hist.fingerprint(im+1)), "near")
        self.assertIsNone(hist.duplicate(hist.fingerprint(im+8)))


def online():
    WORK.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=WORK) as folder:
        parent = Path(folder)
        rig = camera_rig(parent)
        batch = parent/"scene"
        world, record, _ = prepare(batch, 3576, 0, rig)
        fps = float(rig.findtext(".//sensor[@name='front_rgb']/update_rate"))
        with renderer(batch, world, fps) as client:
            _, open_mask, a = capture(client, batch, [-3.7, 1.8, 0.003, 0.8])
            _, hidden_mask, b = capture(client, batch, [-2.0, 0.25, 0.003, 1.69])
        labels = {v["name"]: k for k, v in record["objects"].items()}
        ids = {labels[k] for k in ("assembly_table", "assembly_chair", "table_bottle")}
        if not ids.issubset(np.unique(open_mask)) or ids.intersection(np.unique(hidden_mask)) or b["stamp_ns"] <= a["stamp_ns"]:
            raise AssertionError("真实墙体遮挡或双相机同步回归")
        print("已验证前视可见桌、椅、瓶；移动到中间隔墙背面后三个实例均不可见。")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--online", action="store_true")
    args = p.parse_args()
    if args.online:
        online()
    else:
        unittest.main(argv=[sys.argv[0]])
