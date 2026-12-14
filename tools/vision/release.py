#!/usr/bin/env python3
"""生成可独立部署的只读模型发布目录，与既有服务并存，SHA256SUMS 可在板上复核。"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import tempfile


def make_release(model_dir, parent):
    path = model_dir/"best.rknn"
    contract = json.loads((model_dir/"model.json").read_text())
    model_hash = hashlib.sha256(path.read_bytes()).hexdigest()
    contract["rknn_sha256"] = model_hash
    parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=parent) as directory:
        stage = Path(directory)/"release"
        stage.mkdir()
        for f in ("board_live.py", "detector.py", "predict.py"):
            shutil.copyfile(Path(__file__).with_name(f), stage/f)
        shutil.copyfile(path, stage/path.name)
        (stage/"model.json").write_text(json.dumps(contract, indent=2)+"\n")
        (stage/"classes.txt").write_text("\n".join(contract["classes"])+"\n")
        contents = "".join(f"{hashlib.sha256(f.read_bytes()).hexdigest()}  {f.name}\n" for f in sorted(stage.iterdir()))
        (stage/"SHA256SUMS").write_text(contents)
        out = parent/("gazebo-yolov8n-"+hashlib.sha256(contents.encode()).hexdigest()[:16])
        if out.exists():
            if any((out/f.name).read_bytes() != f.read_bytes() for f in stage.iterdir()):
                raise ValueError("已存在的同名发布目录内容冲突")
        else:
            stage.rename(out)
    return out


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("model_dir", type=Path)
    p.add_argument("parent", type=Path)
    args = p.parse_args()
    print(make_release(args.model_dir, args.parent))
