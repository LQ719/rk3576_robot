# 配置场景、双轮底盘和传感器

从工程根目录操作。日常修改集中在三份文件中。默认实验室为 10 m × 10 m，机器人向 +X 出发，相机输出 640 × 480 RGB8，雷达整周扫描 360 束，保护节点的上限为 0.30 m/s 和 1.0 rad/s。

|要改的内容|配置入口|何时生效|
|---|---|---|
|地面、外墙、隔墙、门洞、家具、颜色、出生位置|[indoor_lab.yaml](../simulation_ws/src/robot_gazebo/config/indoor_lab.yaml)|下次启动时生成世界和模型|
|底盘、轮子、外观、质量、传感器安装与采样、里程计频率|[robot.yaml](../simulation_ws/src/robot_description/config/robot.yaml)|下次启动时展开 Xacro|
|线速度、角速度、保护输出频率与时限|[control.yaml](../simulation_ws/src/robot_sim_control/config/control.yaml)|下次启动时由 control_guard 读取|

## 原工程的来源与现在的生成路径

路径以下均相对 `simulation_ws/src`。原工程直接读取世界 SDF 和五个手写家具 SDF。机器人在启动时由 Xacro 展开，仓库中没有单独手改的整车 URDF。

|源文件|作用|
|---|---|
|原 `robot_gazebo/worlds/indoor_lab.sdf`|定义物理、重力、灯光、五个系统插件、地面、外墙和隔墙。在世界坐标下通过十个 include 放置家具。现在物理和灯光保存在 [indoor_lab.sdf.in](../simulation_ws/src/robot_gazebo/worlds/indoor_lab.sdf.in)，布局从场景 YAML 生成。|
|原 `robot_gazebo/models/<名称>/model.sdf` 与同目录 `model.config`|分别定义静态模型的零件、碰撞和颜色，以及 `model://` 资源清单。`lab_table` 是桌面和四脚，`blue_chair` 是座板、靠背和椅脚，`cabinet` 是柜体和两扇门，`supply_crate` 是箱体与装饰胶带，`sample_bottle` 是瓶身、瓶颈、瓶盖。现在这五种原型在场景 YAML 的 `models` 中，生成器导出同名 SDF 和清单。|
|[scene.py](../simulation_ws/src/robot_gazebo/robot_gazebo/scene.py) 与 [robot_gazebo/CMakeLists.txt](../simulation_ws/src/robot_gazebo/CMakeLists.txt)|同一生成器用于启动和构建。启动时每个实例有自己的临时世界和模型目录，退出时清理。构建时另外导出可直接交给 Fortress 的 `share/robot_gazebo/worlds/indoor_lab.sdf` 和 `models/*`。|
|[robot.urdf.xacro](../simulation_ws/src/robot_description/urdf/robot.urdf.xacro) 与 `robot.yaml`|生成底盘、左右轮、支撑球、各传感器外壳、光学帧，以及它们的外观、碰撞、质量、惯量与关节。原先写在 Xacro 中的外壳尺寸、质量、材质现在也由 YAML 提供。|
|[gazebo.xacro](../simulation_ws/src/robot_description/urdf/gazebo.xacro)|在同一份车体上挂载 Fortress RGB 相机、GPU LiDAR、IMU、DiffDrive 和 JointStatePublisher。将 YAML 转换为传感器参数和插件的轮距、轮径、里程计频率。|
|[simulation.launch.py](../simulation_ws/src/robot_bringup/launch/simulation.launch.py)|选择配置，展开一次整车 URDF，交给 robot_state_publisher，启动保护节点和可选的 RViz2。|
|[fortress.launch.py](../simulation_ws/src/robot_gazebo/launch/fortress.launch.py) 与 [spawn_robot.py](../simulation_ws/src/robot_gazebo/scripts/spawn_robot.py)|选择生成的世界或传入的 SDF，定位本地模型，按实际世界名配置时钟桥。等待 Gazebo 服务后从同一份 `/robot_description` 生成车辆，确认出现再推进时钟。|
|[bridge.yaml](../simulation_ws/src/robot_gazebo/config/bridge.yaml) 与 [bridge_qos.yaml](../simulation_ws/src/robot_gazebo/config/bridge_qos.yaml)|分别定义 Transport ↔ ROS 的话题、消息、方向与 ROS QoS。相机像素、雷达束数和控制上限由上面三份配置管理。|
|[control_guard.cpp](../simulation_ws/src/robot_sim_control/src/control_guard.cpp)、[guard.hpp](../simulation_ws/src/robot_sim_control/include/robot_sim_control/guard.hpp)、[guard_test.cpp](../simulation_ws/src/robot_sim_control/test/guard_test.cpp)|依次负责 ROS 参数/订阅/定时发布、限幅和时钟/传感器保护逻辑、独立 C++ 回归。独立启动节点时使用 C++ 中的缺省值，工程 Launch 显式加载控制 YAML。|
|[lab_gui.config](../simulation_ws/src/robot_gazebo/config/lab_gui.config) 与 [lab.rviz](../simulation_ws/src/robot_bringup/rviz/lab.rviz)|配置 Gazebo 观察视角和 RViz 的显示项。车载相机图像来自车上的传感器。|

## 修改、启动和导出

第一次使用新版本先运行 `./scripts/build.sh`。工程默认采用 `--symlink-install`，原地修改已有 YAML 后重启即可。需要刷新安装目录内供外部程序直接加载的原生 SDF 时，再执行一次构建。使用普通复制安装的工作区，修改包内文件后须重新安装或传入外部配置路径。

下面的例子保留工程默认文件，只让一辆测试车使用 320 × 240 相机和 180 束整圆雷达。场景从完整 YAML 复制，机器人覆盖文件只写希望变更的键，控制配置使用标准 ROS 参数文件。运行中的工程脚本实例可以用 `./scripts/stop_simulation.sh` 停止。

```bash
mkdir -p .work/my_lab
cp simulation_ws/src/robot_gazebo/config/indoor_lab.yaml .work/my_lab/scene.yaml
cp simulation_ws/src/robot_sim_control/config/control.yaml .work/my_lab/control.yaml
cat > .work/my_lab/robot.yaml <<'YAML'
camera_width: 320
camera_height: 240
laser_samples: 180
YAML
./scripts/start_simulation.sh \
  scene_config:="$PWD/.work/my_lab/scene.yaml" \
  robot_config:="$PWD/.work/my_lab/robot.yaml" \
  control_config:="$PWD/.work/my_lab/control.yaml"
```

`spawn_x`、`spawn_y`、`spawn_yaw` 可逐项覆盖场景的出生点，如 `spawn_y:=0.25`。各值都是世界坐标。传入 `world:=/绝对路径/现场.sdf` 时直接加载该世界，其 XML 决定世界名和实体列表。此时 `scene_config` 仅提供未显式覆盖的出生点。自带模型可以放在该 SDF 同目录、相邻的 `models/` 或导出的兄弟 `models/` 中。

只查看最终物理几何和 XML 时，可以离线导出。以下命令不会启动仿真。用独立目录保存每种场景，避免两套同名模型混用。

```bash
source /opt/ros/humble/setup.bash
source simulation_ws/install/setup.bash
python3 -m robot_gazebo.scene .work/my_lab/scene.yaml .work/my_lab/export
SDF_PATH="$PWD/.work/my_lab/export/models" ign sdf -k .work/my_lab/export/worlds/indoor_lab.sdf
xacro simulation_ws/src/robot_description/urdf/robot.urdf.xacro \
  robot_config:="$PWD/.work/my_lab/robot.yaml" > .work/my_lab/robot.urdf
check_urdf .work/my_lab/robot.urdf
ign sdf -p .work/my_lab/robot.urdf > .work/my_lab/robot.sdf
```

## 场景参数

世界原点在地面中心，地表固定为 z=0。长度为米，偏航为弧度，绕 +Z 逆时针为正。YAML 的数组使用方括号。模型、世界、实例和零件名以英文字母或下划线开头，后面可以使用英文字母、数字、下划线和连字符。实例名 `rk_rover` 和 `architecture` 已有用途。

|字段|含义、单位和修改方法|
|---|---|
|`name`|世界名。改名后 Launch 自动连接 `/world/<name>/clock` 并向同名世界生成车辆，ROS 端继续使用 `/clock`。|
|`spawn: [x,y,yaw]`|初始地面位置（m）与车头方向（rad）。选择能放下整车并留有起步空间的位置。落地前的 z 间隙在机器人配置中。|
|`materials.<材料名>`|RGBA 四个分量，各取 0～1。可添加材料名或修改已有色值，所有引用它的表面同步变色。默认最后一项 1 表示不透明。|
|`floor.size: [长,宽]`、`floor.thickness`、`floor.material`|地面 X、Y 尺寸和板厚（m），以及材质名。板的中心在地表以下半个板厚。|
|`walls.thickness`、`walls.outer_height`、`walls.inner_height`|外墙及默认隔墙厚度、外墙高度、默认隔墙高度（m）。外墙沿地板内缘放置，内表面到中心的距离为对应地面尺寸的一半减去墙厚。|
|`walls.boundary.{north,south,west,east}`|四面外墙各自的材料名。北为 +Y，东为 +X。|
|`partitions.<墙名>.start/end`|两端的 `[x,y]`（m），位于同一墙段中心线上。某轴填 `min` 或 `max` 表示该轴负侧或正侧外墙的内表面。数值端点保持世界坐标。任意两点可形成斜墙，段与段的空隙就是门洞。用空映射 `partitions: {}` 可建成开放空间。|
|`partitions.<墙名>.material/height/thickness`|材料名为必填。可选的单段高度、厚度（m）优先于全局隔墙值。构件从 z=0 向上生长。|
|`models.<模型名>.parts`|同一类家具的零件组列表。新建一个模型名即可增加障碍物种类，并自动获得同名的本地 `model://` 资源。|
|`parts[].box` 或 `parts[].cylinder`|盒体填 `[长,宽,高]`（m），轴向为 Z 的圆柱填 `[半径,高度]`（m）。每组选择一种，尺寸为正。|
|`parts[].centers`|映射 `零件名: [x,y,z]`（m），相对模型原点给出每个零件的几何中心。同形同色的四条腿可共用一组尺寸。模型通常以底部为 z=0。|
|`parts[].material`、`parts[].solid`|前者引用调色板。后者为可选 YAML 布尔值，默认 `true`，同一组几何同时生成 visual 和 collision。`false` 适合胶带等装饰，模型至少保留一个实体零件。|
|`models.<模型名>.scale`|可选 `[sx,sy,sz]`，默认全为 1。正的无量纲倍率同时缩放零件中心、外形、碰撞和顶面。模型含圆柱时，最终 X/Y 倍率须相等。|
|`objects.<实例名>.model`、`pose`|实例引用的模型名以及 `[x,y,z,yaw]`（m、m、m、rad）。默认相对世界，原型可放置多次。删掉条目即移除场内该实例。|
|`objects.<实例名>.scale/recolor`|可选的单实例缩放与换色。缩放与原型倍率逐轴相乘。`recolor` 是“原材料名 → 新材料名”的映射，只影响当前实例。|
|`objects.<实例名>.support`|可选承托实例名。此时 pose 的 XY 与 yaw 相对承托物的局部轴系，z 从最高碰撞顶面算起。拖动、旋转、缩放桌子时，桌上的瓶子会跟随。允许多层承托，引用须存在且无环。非平顶家具需自行选择实际支撑点。|

例如，把北侧西门从 1.30 m 加宽到 1.60 m，可保持 `west_door_jamb.end` 的 x 为 −3.9，将 `middle_wall.start` 的 x 从 −2.6 改为 −2.3。若把地面改成 `[12, 9]`，四面边墙以及使用 min/max 的端点自动就位。其他米制端点、普通家具和出生点保留原坐标，缩小时要检查是否仍在室内。

下面的条目可替换 `objects` 中的 `hall_crate`。默认箱体 0.50 × 0.40 × 0.45 m 会变为 0.70 × 0.60 × 0.63 m，箱体借用调色板中的蓝色。`hall_bottle` 会随箱子移动并升到箱顶。

```yaml
  hall_crate:
    model: supply_crate
    pose: [2.4, -0.65, 0, 0.2]
    scale: [1.4, 1.5, 1.4]
    recolor: {cardboard: blue}
```

## 底盘、外观与安装参数

`base_link` 原点是轮轴中点在地面的投影，X 向前、Y 向左、Z 向上。下列键均位于 `robot.yaml` 顶层。外部机器人 YAML 可只写要覆盖的键，也兼容包含旧版全部键的配置。

|字段|含义、单位和注意事项|
|---|---|
|`body_length`、`body_width`、`body_height`|底盘沿 X/Y/Z 的全尺寸（m）。外观、实体碰撞盒和底盘转动惯量共用这些值。|
|`body_z`、`body_com_x`、`body_mass`|底盘几何中心高度（m）、底盘质心相对原点的前后偏移（m）、底盘质量（kg）。底面高度为 `body_z − body_height/2`。默认后移质心，轮轴和尾球形成支撑三角形。修改电池等配重的等效位置时，同时检查悬空、俯仰与倾覆。|
|`wheel_radius`、`wheel_width`、`wheel_separation`|驱动轮半径、轮胎轴向宽度、左右轮中心距（m）。轮心位置由 `(0, ±wheel_separation/2, wheel_radius)` 生成。两轮内侧净宽应容纳底盘。|
|`wheel_mass`、`wheel_mu`|每个驱动轮的质量（kg）与两方向接触摩擦系数（无量纲）。实心圆柱绕 +Y 轴转动，轴向惯量为 `mr²/2`，另两轴为 `m(3r²+w²)/12`。|
|`wheel_effort`、`wheel_velocity`|单轮 URDF 关节力矩上限（N·m）与角速度上限（rad/s）。底盘 Twist 的限幅单独由保护节点执行。|
|`caster_radius`、`caster_x`、`caster_mass`、`caster_mu`|支撑球半径（m）、相对轮轴的 X 位置（m）、质量（kg）、摩擦系数。球心高度等于半径，各轴惯量为 `2mr²/5`。默认尾支撑摩擦较低，便于原地转向。|
|`spawn_clearance`|生成时给整车的初始离地间隙（m），默认 0.003。落地后由物理接触决定姿态。|
|`body_rgba`、`wheel_rgba`、`metal_rgba`、`accent_rgba`|带引号、用空格分隔的四个 0～1 分量。依次用于底盘、轮胎与相机/雷达外壳、支撑球/安装件/IMU、车头装饰条。灯光和 Fortress 的 URDF 材质转换影响最终显示亮度。|
|`camera_xyz`、`laser_xyz`、`imu_xyz`|各外壳坐标原点相对 base_link 的平移（m），如 `"0.16 0.015 0.21"`。相机与雷达安装柱根据安装点和底盘顶面自动调整，安装柱和车头条是装饰件。|
|`camera_rpy`、`laser_rpy`、`imu_rpy`|相应外壳相对 base_link 的固定轴 roll、pitch、yaw（rad），写作 `"0 0 0.08"`。外壳、传感器测量姿态和 TF 随同一固定关节变化。|
|`camera_size`、`imu_size`|相机与 IMU 盒体的 `[长,宽,高]`（m），使用 YAML 数组。各自的可视、碰撞及箱体惯量取同一组尺寸。IMU 默认装在底盘内。|
|`laser_radius`、`laser_height`|雷达圆柱外壳半径与高度（m），轴向为局部 Z，惯量随半径和高度计算。|
|`camera_mass`、`laser_mass`、`imu_mass`|相应传感器总成的等效质量（kg）。Gazebo 转换 URDF 时会合并固定连杆并换算总惯量，ROS 保留原始 TF 树。|
|`camera_lens_x`|镜头光心沿相机局部 +X 的偏移（m），同时用于渲染相机与 optical TF。改变外壳深度时请检查光心和遮挡。ROS 光学坐标为 +Z 向前、+X 向右、+Y 向下。|

例如，将半径改为 0.06 m、轮距改为 0.36 m，只需修改 `wheel_radius` 和 `wheel_separation`。轮关节、视觉、碰撞、惯量和 DiffDrive 自动使用新值。行驶时可用 `ω左=(v−ω·轮距/2)/半径`、`ω右=(v+ω·轮距/2)/半径` 估算所需角速度，核对单轮关节上限。对实心长方体，绕质心 X 的惯量为 `m(宽²+高²)/12`，其余两轴轮换尺寸。改变底盘高度后，显式配置的传感器位置仍以 base_link 为基准。

## 测量、采样与控制

|机器人配置键|含义、单位和注意事项|
|---|---|
|`camera_width`、`camera_height`|图像宽、高（正整数像素）。影响 RGB8 的行步长、像素数据量与 CameraInfo。较大分辨率会增加渲染、DDS 带宽和板端处理负荷。|
|`camera_fps`、`camera_hfov`|每仿真秒帧数（Hz）、水平视场（rad，介于 0 与 π）。水平焦距约为 `width / (2 tan(hfov/2))` 像素。|
|`camera_near`、`camera_far`|相机近、远裁剪面（m），满足 `0 < near < far`。范围外的表面无法成像。|
|`laser_samples`、`laser_angle_min`、`laser_fov`|每次扫描的束数（整数 ≥ 2）、局部坐标中首束角、水平视场（rad）。+X 为 0，逆时针为正。整圆取 `6.283185307179586`，共 N 个不同方向，步长 2π/N。扇区包含首尾方向，步长 FOV/(N−1)。例如 −π/2 起扫，FOV=π、N=181，得到 −90° 到 +90° 的 181 束。|
|`laser_min`、`laser_max`、`laser_resolution`|最小和最大距离（m）、SDF 的距离分辨率（m）。要求 `0 ≤ min < max`、分辨率为正。实际 GPU 回波还受渲染实现影响。|
|`laser_hz`、`imu_hz`、`odom_hz`|每仿真秒的扫描、IMU 采样、差速里程计与对应动态 TF 发布频率（Hz）。真实墙钟接收率还受实时因子、渲染和订阅端影响。|
|`gyro_stddev`、`accel_stddev`|IMU 每个轴的零均值高斯噪声标准差，单位依次为 rad/s、m/s²，设为 0 可关闭对应噪声。|

控制键放在 `control_guard.ros__parameters` 下。上限和输出 Hz 使用 YAML 浮点数（如 `0.16`、`20.0`），毫秒值使用正整数。重新启动后可用 `ros2 param get /control_guard max_linear` 核对。

|控制配置键|含义、单位和注意事项|
|---|---|
|`max_linear`、`max_angular`|允许的 `linear.x`、`angular.z` 绝对上限（m/s、rad/s），分别对正负方向限幅。检查双轮所需的最大角速度和可用摩擦。|
|`output_hz`|保护节点使用单调墙钟发布安全速度的频率，范围 1～1000 Hz。|
|`timeout_ms`|从本机接收最后一个有效 Twist 起算的墙钟有效期（ms），到期清空目标并输出零速。|
|`clock_stall_ms`|仿真时钟停止前进的墙钟时限（ms）。超过时限后须等时钟恢复且收到新指令。|
|`reset_sensor_max_age_ms`|时间回拨后，新时间线中 camera_info、scan、imu 样本的最大年龄（ms）。同时检查仿真时间差与本机接收年龄。降低传感器频率时，结合最慢采样周期、实时因子和调度延迟选择窗口。|

## 验证修改

```bash
./scripts/run_tests.sh --offline
./scripts/run_tests.sh --gui
```

完整验收会自行启动隔离实例，并检查桥、时钟、TF、键盘、真实世界位姿、碰撞、静默超时、时钟回拨与关键进程退出。额外的变参用例同时改变场地、障碍物、机器人、测量和速度上限。原始配置与读数在每轮 `.run/results/` 中。[本次实测记录](test_report.md)

自定义任务可以在新终端加载 ROS 和工程环境后，分别检查各层的实测结果。

```bash
source /opt/ros/humble/setup.bash
source simulation_ws/install/setup.bash
source scripts/dds_env.sh
ros2 topic echo /camera/camera_info --once --qos-reliability best_effort
ros2 topic echo /scan --once --qos-reliability best_effort --field angle_increment
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
# 在另一终端观察关节，按 name 区分左右，不要依赖数组顺序
ros2 topic echo /joint_states --once --qos-reliability best_effort
```

完整运动验收需要起点附近可前进、可旋转，东墙测试带 y=0 附近可驶近，且扫描中能看到多个距离的障碍物。东墙接触基准按墙内表面减去半个底盘长度计算，前伸的传感器若先碰墙，应按它的碰撞外形重新计算该基准。大幅改变布局、传感器朝向或把限速降到验收运动阈值以下时，请相应设计测试路线和观察窗口。默认技术栈、接口和控制保护的实测基准保存在工程测试报告。单独在板端运行 mock 验证自定义测量时，可用 `python3 mock_rk3576.py --robot-config /路径/robot.yaml` 指定与电脑一致的参数，并保证该程序独占 /cmd_vel。
