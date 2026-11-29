#!/usr/bin/env bash
set -eo pipefail
root_dir="$(cd -- "$(dirname "$0")/.." && pwd)"
source /etc/os-release
[[ "$ID" == ubuntu && "$VERSION_ID" == 22.04 ]] || { echo "仅支持 Ubuntu 22.04"; exit 1; }
# 清单的每一行都是完整包名，检查和安装共用同一组参数。
mapfile -t packages < "$root_dir/config/apt-packages.txt"
if [[ "${1:-}" == --configure-source ]]; then
  # 配置源是单独的操作，先查已安装的源包和已有源条目，避免重复登记。
  if dpkg-query -W -f='${Status}' ros2-apt-source 2>/dev/null | grep -q 'install ok installed'; then
    echo "已配置 ros2-apt-source"
    exit 0
  fi
  if grep -hsE '(packages\.ros\.org/ros2|repo\.ros2\.org|/ros2/ubuntu)' /etc/apt/sources.list /etc/apt/sources.list.d/* | grep -q .; then
    echo "已有 ROS 软件源，请先核对 apt-cache policy，避免重复配置。"
    exit 1
  fi
  mkdir -p "$root_dir/.work"
  # 从发布页重定向取得版本号，再下载对应的 Jammy 源包并核对包名。
  version="$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest)"
  version="${version##*/}"
  file="$root_dir/.work/ros2-apt-source-jammy.deb"
  curl -fL "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$version/ros2-apt-source_${version}.jammy_all.deb" -o "$file"
  [[ "$(dpkg-deb -f "$file" Package)" == ros2-apt-source ]]
  sudo dpkg -i "$file"
  exit
fi
if [[ "${1:-}" == --install ]]; then
  sudo apt-get -o APT::Update::Error-Mode=any update
fi
apt-cache policy "${packages[@]}" libignition-gazebo6 ros-humble-ros-gz-bridge
# 把没有候选版本的包点名报告，全部可用后再模拟安装以检查依赖解算。
for pkg in "${packages[@]}"; do
  candidate="$(LC_ALL=C apt-cache policy "$pkg" | awk '$1=="Candidate:" {print $2}')"
  [[ -n "$candidate" && "$candidate" != '(none)' ]] || { echo "缺少候选包 $pkg"; exit 1; }
done
apt-get -s --no-remove --no-install-recommends install "${packages[@]}"
if [[ "${1:-}" == --install ]]; then
  sudo apt-get -y --no-remove --no-install-recommends install "${packages[@]}"
else
  echo "以上为只读检查。系统安装使用 --install；首次配置官方源使用 --configure-source。"
fi
