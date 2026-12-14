#!/usr/bin/env bash
# 使用 Linux SSH 传送、校验和原子安装发布包。现有模型、启动单元和配置保留供回退。
set -euo pipefail
host=${1:?需要已配置的板卡 SSH 目标}
release=$(realpath "${2:?需要 release.py 输出的目录}")
name=$(basename "$release")
[[ $name =~ ^gazebo-yolov8n-[0-9a-f]{16}$ ]] || { echo '发布目录名称无效' >&2; exit 2; }
(cd "$release" && sha256sum -c SHA256SUMS)
# ssh.exe 对由管道传入的二进制流行为取决于宿主终端；脚本两端均使用 tar。
ssh_bin=${VISION_SSH:-ssh}
remote='set -eu
base=/home/cat/robot_vision/releases
mkdir -p "$base"
stage=$(mktemp -d "$base/.incoming.XXXXXXXX")
trap '\''rm -rf -- "$stage"'\'' EXIT
tar -xf - -C "$stage"
cd "$stage"
sha256sum -c SHA256SUMS
manifest_sha=$(sha256sum SHA256SUMS | cut -d" " -f1)
release_id=$(echo "$manifest_sha" | cut -c1-16)
dest="$base/gazebo-yolov8n-$release_id"
if ! test -d "$dest"; then
  # 相同版本并发发布时，另一进程可能已经原子安装到这个目录。
  mv -T "$stage" "$dest" || test -d "$dest"
fi
test "$(sha256sum "$dest/SHA256SUMS" | cut -d" " -f1)" = "$manifest_sha"
(cd "$dest" && sha256sum -c SHA256SUMS)
echo "$dest"'
tar -C "$release" -cf - SHA256SUMS best.rknn model.json classes.txt detector.py predict.py board_live.py |
  "$ssh_bin" -o ConnectTimeout=8 "$host" "$remote"
