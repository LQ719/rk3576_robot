# 开发环境实测

2026-11-27 在本工程的 WSL 终端执行检查。工作目录位于发行版的 /home 文件系统。最初目录为空，未初始化 Git。/opt/ros 不存在，终端中找不到 ros2、ign、colcon、cmake 和 glxinfo。Ubuntu Universe 已启用，最初仅配置 Ubuntu Jammy 源。

|检查项|本机结果|
|---|---|
|发行版、内核、架构|Ubuntu 22.04.5 LTS，6.18.58.1-microsoft-standard-WSL2，x86_64。WSL 发行版名 Ubuntu-22.04|
|Windows 与编辑器|Windows 11 10.0.26300.9974、WSL 3.0.5.0、VS Code Remote CLI 1.147.0。wsl -l -v 显示 Ubuntu-22.04 Running / 2，docker-desktop Stopped / 2|
|处理器|AMD Ryzen 9 8945HX，16 核、32 逻辑处理器|
|内存、Swap、磁盘|可见内存 7.4 GiB，检查时约 6.0 GiB 可用，Swap 2.0 GiB，Linux 根卷 1007 GiB，安装前剩余约 942 GiB|
|编译环境|Python 3.10.12、GCC/G++ 11.4.0、CMake 3.22.1、GDB 12.1、Git 2.34.1、colcon-core 0.21.3|
|ROS|Humble Desktop 0.10.0，xacro 2.1.1，RViz2 11.2.30。source /opt/ros/humble/setup.bash 后 ROS_DISTRO=humble|
|Gazebo|Fortress / libignition-gazebo6 6.18.0，ignition-tools 1.5.0，Sensors 6.9.0，Rendering 6.6.4，Physics 5.4.0|
|描述格式|libsdformat12 12.9.0。本机 ign sdf 帮助显示默认规格 1.9，工程使用 1.8|
|桥和生成|ros_gz_bridge 与 ros_gz_sim 均为 0.244.27。本机可执行文件 ros_gz_sim create 支持 -world、-topic 和初始位姿|
|DDS|rmw_fastrtps_cpp 6.2.11，Fast DDS 2.6.12，WSL 网络为 mirrored|
|WSLg|1.0.79。DISPLAY=:0，WAYLAND_DISPLAY=wayland-0，X11 和 Wayland socket、/dev/dxg 可见|
|原生 GLX|direct rendering=yes，D3D12 (AMD Radeon 610M)，OpenGL 4.2，Mesa 23.2.1。以适配器变量探测到 NVIDIA GeForce RTX 5060 Laptop GPU 也提供 GL 4.2|
|Gazebo 实际渲染|本机原生 D3D12 在 Ogre2 GL3PlusTextureGpu::copyTo 抛出 UnimplementedException。软件路径 llvmpipe（LLVM 15.0.7，OpenGL 4.5）已通过相机、雷达和 GUI 测试|

## 实际安装

获得用户授权后，在现有 Jammy 的管理员上下文安装官方 ros2-apt-source 1.3.0，更新索引并使用 apt-cache policy 和模拟安装核对候选包。Humble 的 ros_gz 已依赖 Fortress 6.18、Ogre2 和 DART。APT 计划新增 1301 项、更新 9 项依赖、移除 0 项，预计新增占用 3190 MB。下载 ignition-tools 时遇到 HTTP 502，经 ROS 官方仓库入口重新下载，并逐包对照已签名索引的 SHA-256 后由 APT 完成安装。安装结束时 dpkg --audit 输出为空。[Humble 安装](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) · [官方软件源包](https://github.com/ros-infrastructure/ros-apt-source) · [Fortress 配对](https://gazebosim.org/docs/fortress/ros_installation/)

可在另一套已授权的 Jammy 环境复现。首次使用先确认 Ubuntu Universe 和现有 ROS 源。安装脚本默认只读，--configure-source 安装官方源包。--install 更新索引、核对候选并通过 --no-remove 安装。候选清单在 config/apt-packages.txt。ROS 已配置时直接执行依赖核对和安装。

```bash
./scripts/check_environment.sh
./scripts/install_dependencies.sh --configure-source
./scripts/install_dependencies.sh --install
source /opt/ros/humble/setup.bash
ign gazebo --versions
ros2 pkg executables ros_gz_sim
```

最小测试使用发行版自带 shapes.sdf，服务端运行 40 个物理步后退出。项目测试另行加载完整室内世界并生成车体。已在系统插件目录核对 Physics、UserCommands、SceneBroadcaster、Imu、Sensors、DiffDrive 和 JointStatePublisher。实际 Transport 类型和 ROS 端点均在运行时检查。[Fortress 文档](https://gazebosim.org/docs/fortress/) · [Fortress 桥接](https://gazebosim.org/docs/fortress/ros2_integration/)

```bash
ign gazebo -s -r -v 4 --iterations 40 /usr/share/ignition/ignition-gazebo6/worlds/shapes.sdf
```

两种图形客户端都通过 WSLg 显示在 Windows 桌面。auto 模式只在 WSL 的 D3D12 核心版本低于 4.3 时为两个 Gazebo 进程选择 llvmpipe。RViz2 可以单独使用系统驱动。显式 render_mode:=software 可固定 Gazebo 软件渲染，原生驱动升级后可用 render_mode:=native 复测。脚本将 ROS 日志、缓存和临时文件指向工程 .run。Fortress 和 RViz2 自身还会在用户目录生成应用运行记录和窗口首选项。
