#!/usr/bin/env bash
# 每项独立检查，缺少一个命令仍会继续。
cd "$(dirname "$0")/.."
probe() {
  printf '\n$'; printf ' %q' "$@"; printf '\n'
  "$@" || printf '[未通过，退出码 %s]\n' "$?"
}
probe pwd
probe cat /etc/os-release
probe uname -a
probe uname -m
probe lscpu
probe free -h
probe df -h -x tmpfs -x devtmpfs
# 先记录基础工具，再加载 Humble 环境查询 ROS 和 Gazebo 的可执行文件。
for c in python3 gcc g++ cmake git; do probe "$c" --version; done
probe ls /opt/ros
[[ ! -r /opt/ros/humble/setup.bash ]] || source /opt/ros/humble/setup.bash
for c in ros2 colcon ign; do probe command -v "$c"; done
for v in ROS_DISTRO DISPLAY WAYLAND_DISPLAY; do probe printenv "$v"; done
# WSL 网络模式影响开发板发现，WSLg 和 OpenGL 信息用来定位可视化与传感器渲染问题。
probe wslinfo --networking-mode
probe cat /mnt/wslg/versions.txt
probe timeout 15 glxinfo -B
probe ign gazebo --versions
probe ign sdf --versions
probe ign sdf --help
probe ros2 pkg executables ros_gz_sim
probe dpkg-query -W libignition-gazebo6 libignition-sensors6 libsdformat12 ros-humble-ros-gz-bridge ros-humble-rviz2
probe bash -c 'find /usr/lib -name "libignition-gazebo-*-system.so" | sort'
# 清单逐行作为包名传给 apt-cache，在当前软件源中核对候选版本。
mapfile -t packages < config/apt-packages.txt
probe apt-cache policy "${packages[@]}"
