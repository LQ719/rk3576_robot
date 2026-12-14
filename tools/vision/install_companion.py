"""从 SSH 标准输入运行。按 RKNN 摘要找到板端目录，核对全套文件后仅补齐缺项。"""
import argparse
import base64
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile


ROOT = Path("/home/cat/robot_vision")
MODEL = "best.rknn"
RELEASE = {"model.json", "classes.txt", "detector.py", "board_live.py", "predict.py"}
EXTRA = {"SHA256SUMS", "data.yaml", "RK3576_MODEL.md"}
SUMS = "COMPANION.sha256"
TEMP_PREFIX = ".rknn-companion-"


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for piece in iter(lambda: stream.read(1024*1024), b""):
            digest.update(piece)
    return digest.hexdigest()


def matches(path, expected):
    return not path.is_symlink() and path.is_file() and sha(path) == expected


def model_dir(root, expected, selected=None):
    if selected is None:
        candidates = sorted(root.rglob(MODEL))
    else:
        parent = Path(selected).resolve(strict=True)
        if not parent.is_relative_to(root):
            raise ValueError(f"目录必须位于 {root}")
        candidates = [parent/MODEL]
    found = [p.parent for p in candidates if matches(p, expected) and p.parent.resolve().is_relative_to(root)]
    if len(found) == 1:
        return found[0]
    # 上一条上传命令用 mktemp 在工程根目录创建了此格式的独立目录。
    uploaded = [p for p in found if p.parent == root and re.fullmatch(r"gazebo-yolov8n-int8-[a-zA-Z0-9]{8}", p.name)]
    if len(uploaded) == 1:
        return uploaded[0]
    if not found:
        raise ValueError(f"{root} 内没有 SHA256 为 {expected} 的 {MODEL}")
    raise ValueError("多处模型摘要相同，请用 -ModelDir 指定其中一处\n" + "\n".join(map(str, found)))


def prepare(root, expected, contents_hash, selected=None):
    for value in (expected, contents_hash):
        if not re.fullmatch(r"[0-9a-f]{64}", value):
            raise ValueError("SHA256 格式错误")
    target = model_dir(root, expected, selected)
    stage = Path(tempfile.mkdtemp(prefix=TEMP_PREFIX, dir=root))
    try:
        state = dict(target=str(target), model=expected, contents=contents_hash)
        (stage/"target.json").write_text(json.dumps(state))
    except BaseException:
        shutil.rmtree(stage)
        raise
    return stage


def checksums(path, names):
    entries = {}
    for line in path.read_text().splitlines():
        value, sep, name = line.partition("  ")
        if not sep or name in entries or not re.fullmatch(r"[0-9a-f]{64}", value):
            raise ValueError(f"清单格式错误 {path.name}")
        entries[name] = value
    if entries.keys() != names:
        raise ValueError(f"清单文件列表不完整 {path.name}")
    return entries


def require_match(path, expected):
    if not matches(path, expected):
        raise ValueError(f"文件内容冲突或文件类型错误，已保留 {path}")


def install(root, stage):
    state = json.loads((stage/"target.json").read_text())
    target = model_dir(root, state["model"], state["target"])
    require_match(stage/SUMS, state["contents"])
    files = checksums(stage/SUMS, RELEASE | EXTRA)
    for name, value in files.items():
        require_match(stage/name, value)
    original = checksums(stage/"SHA256SUMS", RELEASE | {MODEL})
    config = json.loads((stage/"model.json").read_text())
    if (original[MODEL] != state["model"] or config["rknn_sha256"] != state["model"]
            or any(original[k] != files[k] for k in RELEASE)):
        raise ValueError("原始发布清单、配置与已上传的 RKNN 不匹配")
    files[SUMS] = state["contents"]
    # 锁定目录本身。并发补传在此串行，既有文件只读。
    fd = os.open(target, os.O_DIRECTORY | os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        missing = []
        for name, value in files.items():
            path = target/name
            if os.path.lexists(path):
                require_match(path, value)
            else:
                missing.append(name)
        if not missing:
            require_match(target/MODEL, state["model"])
            return target, 0, len(files)
        # 同一文件系统内的硬链接在目标出现时会失败，避免并发覆盖和半写文件。
        with tempfile.TemporaryDirectory(prefix=".rknn-install-", dir=target) as tmp:
            tmp = Path(tmp)
            created = []
            try:
                for name in missing:
                    shutil.copyfile(stage/name, tmp/name)
                    try:
                        os.link(tmp/name, target/name)
                        created.append(name)
                    except FileExistsError:
                        require_match(target/name, files[name])
                for name, value in {MODEL: state["model"], **files}.items():
                    require_match(target/name, value)
            except BaseException:
                for name in created:
                    path = target/name
                    if os.path.lexists(path) and os.path.samestat(path.lstat(), (tmp/name).stat()):
                        path.unlink()
                raise
        return target, len(created), len(files)-len(created)
    finally:
        os.close(fd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    phases = parser.add_subparsers(dest="phase", required=True)
    locate = phases.add_parser("prepare")
    locate.add_argument("model_sha")
    locate.add_argument("contents_sha")
    locate.add_argument("--model-dir64")
    for phase in ("install", "cleanup"):
        phases.add_parser(phase).add_argument("stage", type=Path)
    args = parser.parse_args()
    root = ROOT.resolve(strict=True)
    if args.phase == "prepare":
        selected = base64.b64decode(args.model_dir64, validate=True).decode() if args.model_dir64 else None
        stage = prepare(root, args.model_sha, args.contents_sha, selected)
        print(ROOT/stage.name)
        return
    stage = root/args.stage.name
    if (args.stage.parent not in (ROOT, root) or stage.is_symlink() or not stage.name.startswith(TEMP_PREFIX)
            or not (stage/"target.json").is_file()):
        raise ValueError("临时目录无效")
    try:
        if args.phase == "install":
            target, added, kept = install(root, stage)
            print(json.dumps(dict(status="verified", model=str(target/MODEL), rknn_sha256=sha(target/MODEL),
                                  added=added, reused=kept), ensure_ascii=True))
    finally:
        shutil.rmtree(stage)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(1)
