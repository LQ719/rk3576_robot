#!/usr/bin/env bash
# 所有新增依赖都安装在工程内。Fortress 与 Humble 复用电脑端现有安装。
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
if [[ ${1:-} == capture-deps ]]; then
  # 复用已配置的 Jammy 软件源。只有在管理员显式调用且确实缺包时才安装。
  packages=(build-essential pkg-config libignition-transport11-dev libignition-msgs8-dev
            libignition-gazebo6-plugins libignition-sensors6-segmentation-camera
            python3-numpy python3-opencv python3-pil python3-yaml python3-venv)
  missing=()
  for pkg in "${packages[@]}"; do
    if [[ $(dpkg-query -W -f='${db:Status-Status}' "$pkg" 2>/dev/null || true) != installed ]]; then
      missing+=("$pkg")
    fi
  done
  if (( ${#missing[@]} == 0 )); then echo '采集系统依赖已经齐备'; exit 0; fi
  if (( EUID != 0 )); then echo "缺少 ${missing[*]}，请在获得系统安装授权后以管理员身份运行本入口" >&2; exit 1; fi
  # 空发行环境先由工程原有安装流程提供 Humble/Fortress。保留已安装的软件版本。
  plan=$(apt-get -s --no-upgrade --no-install-recommends install "${missing[@]}")
  if grep -Eq '^Inst [^ ]+ \[' <<< "$plan"; then echo '依赖解析需要升级现有包，保留当前安装' >&2; exit 1; fi
  exec apt-get --no-upgrade --no-install-recommends install "${missing[@]}"
fi
work="$root/.work/vision"
export TMPDIR="$work/tmp" PIP_CACHE_DIR="$work/cache/pip" XDG_CACHE_HOME="$work/cache"
export PIP_DISABLE_PIP_VERSION_CHECK=1
mkdir -p "$TMPDIR" "$work/assets" "$PIP_CACHE_DIR" "$work/ultra"
case "${1:-check}" in
  check)
    ign gazebo --versions
    pkg-config --modversion ignition-transport11 ignition-msgs8
    /usr/bin/python3 -c 'import cv2, numpy, yaml; from PIL import Image; print("采集依赖可用")'
    if command -v nvidia-smi >/dev/null; then nvidia-smi --query-gpu=name,memory.total,compute_cap --format=csv; fi
    ;;
  train)
    python3 -m venv "$work/train-env"
    py="$work/train-env/bin/python"
    if command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null; then
      index=https://download.pytorch.org/whl/cu128
    else
      index=https://download.pytorch.org/whl/cpu
    fi
    "$py" -m pip install 'torch==2.7.1' 'torchvision==0.22.1' --index-url "$index"
    "$py" -m pip install 'ultralytics==8.3.230' 'numpy<2' 'onnx==1.16.1' 'onnxruntime==1.23.2' 'opencv-python==4.11.0.86'
    if [[ ! -s "$work/assets/yolov8n.pt" ]]; then
      curl -fL --retry 3 https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n.pt -o "$work/assets/yolov8n.pt.part"
      mv "$work/assets/yolov8n.pt.part" "$work/assets/yolov8n.pt"
    fi
    (cd "$work/assets" && echo 'f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36  yolov8n.pt' | sha256sum -c -)
    "$py" -c 'import torch; print(torch.__version__, torch.version.cuda); print((torch.ones(1,device="cuda")+1).item() if torch.cuda.is_available() else "CPU")'
    ;;
  *) echo "用法: $0 {check|capture-deps|train}" >&2; exit 2;;
esac
