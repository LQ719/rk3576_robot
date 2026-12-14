# Fortress 室内目标检测

本目录用机器人的 RGB 相机训练 YOLOv8n。采集器在独立的 Gazebo Transport 分区生成可见实例掩膜。正式运行时，板端识别程序用 ROS 图像和 RKNN 模型出框。数据、权重、预览、运行日志默认放在 Git 已忽略的 `.work/vision`。本次实测见[验收记录](../../docs/vision_results.md)。

## 工程、传感器与目标

电脑端使用 WSL2 Ubuntu 22.04、ROS 2 Humble、Gazebo Sim **Fortress 6.18.0**、Sensors 6.9.0、Rendering 6.6.4、Transport 11.4.2。仿真服务器由 `ign gazebo` 启动。原工程的场景生成器把 YAML 展开为 SDF 世界及本地 `models/<原型>/model.sdf`，同时处理承托、旋转、缩放和改色。默认构建产物在 `simulation_ws/build/robot_gazebo/generated`，正式 launch 另建临时世界。[布局与模型](../../simulation_ws/src/robot_gazebo/config/indoor_lab.yaml) · [世界模板](../../simulation_ws/src/robot_gazebo/worlds/indoor_lab.sdf.in) · [生成器](../../simulation_ws/src/robot_gazebo/robot_gazebo/scene.py)

RGB 安装壳相对 `base_link` 为 (0.157, 0, 0.197) m、RPY (0, 0, 0)。镜头向本体 +X 偏移 0.017 m，光心为 (0.174, 0, 0.197) m。ROS 光学坐标相对相机体旋转 (−π/2, 0, −π/2)。采集时底盘使用原始 0.003 m 出生间隙，光心离地 0.200 m。正式物理运行中底盘随轮胎落地。Gazebo RGB8、640×480、10 Hz、水平视场 60°，对应垂直视场约 46.83°，裁剪 0.04–12 m。实际 CameraInfo 给出 fx=554.25629、fy=554.25625、cx=320、cy=240，斜切与双目平移为零。每张图保存实测 K、P。[车体参数](../../simulation_ws/src/robot_description/config/robot.yaml) · [机械与光学 TF](../../simulation_ws/src/robot_description/urdf/robot.urdf.xacro) · [传感器 Xacro](../../simulation_ws/src/robot_description/urdf/gazebo.xacro)

正式域为 20。`sim_bridge` 将 RGB、CameraInfo、扫描、IMU、里程计、轮关节、里程计 TF 和时钟从 Gazebo 发给 ROS，图像为 Best Effort、深度 2。唯一反方向控制规则把 `/sim/cmd_vel_safe` 桥接到 `/model/rk_rover/cmd_vel`。行驶指令由 `/cmd_vel → control_guard → /sim/cmd_vel_safe → 单向桥 → DiffDrive` 传递。采集世界没有控制源或 ROS 桥。板端扩展使用原有 DDS 接口。[桥接规则](../../simulation_ws/src/robot_gazebo/config/bridge.yaml) · [QoS](../../simulation_ws/src/robot_gazebo/config/bridge_qos.yaml) · [接口](../../docs/interfaces.md)

位置为正式场景的世界坐标，尺寸为模型本地长×宽×高的可视外包络，单位 m，偏航单位 rad。门洞是墙段之间的空隙，柜门是柜体的组成部分。类别表有五项。[类别配置](classes.yaml)

|YOLO / 语义类|类别 / 原型|实例 / 稳定掩膜编号|世界 x, y, z, yaw|尺寸|
|---|---|---|---|---|
|0 / 1|table · lab_table|assembly_table / 17|−2.4, 3.6, 0, 0.1|1.4×0.85×0.775|
|0 / 1|table · lab_table|south_table / 18|1.3, −3.7, 0, 0|同上|
|1 / 2|chair · blue_chair|assembly_chair / 33|−2.4, 2.75, 0, −1.57|0.4425×0.43×0.94|
|1 / 2|chair · blue_chair|south_chair / 34|−0.1, −3.8, 0, 0|同上|
|2 / 3|cardboard_box · supply_crate|east_crate / 49|3.3, 2.1, 0, 0.3|0.50×0.40×0.4525|
|2 / 3|cardboard_box · supply_crate|hall_crate / 50|2.8, −0.63, 0, 0|同上|
|2 / 3|cardboard_box · supply_crate|south_crate / 51|−3.15, −3.1, 0, 0.4|同上|
|3 / 4|cabinet · cabinet|parts_cabinet / 65|4.5, 3.45, 0, 3.14159|0.536×1.12×1.30|
|4 / 5|bottle · sample_bottle|hall_bottle / 81|2.8, −0.63, 0.452, 0|0.092×0.092×0.256|
|4 / 5|bottle · sample_bottle|table_bottle / 82|−2.1, 3.55, 0.775, 0|同上|

## 电脑环境

在工程根目录的 Bash 执行。采集使用系统 Python 3.10 以及已安装的 Humble、Fortress 开发库、OpenCV、Pillow、NumPy、PyYAML。训练脚本在工程内建 venv，按主机选择 CUDA 12.8 或 CPU 的 PyTorch 2.7.1。CUDA 12.8 构建支持本机 Blackwell，训练前以真实 CUDA 张量运算检查设备。转换另用已有 Toolkit2 2.3.2 环境。[PyTorch 官方说明](https://pytorch.org/blog/pytorch-2-7/)

```bash
source /opt/ros/humble/setup.bash
tools/vision/install.sh check
scripts/build.sh --packages-select robot_dataset
tools/vision/install.sh train
export V="$PWD/.work/vision" T="$PWD/tools/vision"
export PY="$V/train-env/bin/python" RKPY="$HOME/lab-ai/.venv/bin/python"
export ZOO="$HOME/lab-ai/rknn_model_zoo/examples/yolov8/model"
export YOLO_CONFIG_DIR="$V/ultra" MPLCONFIGDIR="$V/cache/mpl" OPENBLAS_NUM_THREADS=1
mkdir -p "$YOLO_CONFIG_DIR" "$MPLCONFIGDIR"
```

采集系统依赖另有 `tools/vision/install.sh capture-deps` 入口。已齐备时仅检查，确有缺包时可在取得系统安装授权后以管理员身份执行，使用现有软件源。

训练安装需联网下载官方权重、PyTorch 和 Python wheel。在另一台机器上把 `RKPY` 和 `ZOO` 改成已验证工具链的位置。WSL 的原生 D3D12 GL 4.2 与项目此前测得的限制一致，采集默认使用 Ogre2 + llvmpipe。CUDA 训练仍用 NVIDIA GPU。已有工程的系统依赖清单和首装步骤见[环境说明](../../docs/environment.md)。

## 可见实例与采样

采集器把正式 Xacro 交给 `ign sdf -p`，保留车体、轮子和安装件的可视几何。它把 `front_rgb` 整个传感器复制到同一 link，修改类型为 `segmentation` 并选择 `instance`。姿态、镜头、投影、裁剪与采样周期走同一份描述。每个真实物体的模型上挂 Fortress Label System。原生 panoptic 的第三通道是 Label，前两通道是渲染器自身的实例序号。这里将 Label 编码为 `16 × 语义类号 + 类内序号`，每个模型的全部 visual 共享编号，实例编号可跨视角复查。0 是背景。类别与物体对应关系逐批存入 `scene.json`。深度缓冲让墙、地面、车体和其他家具参与遮挡。[Fortress 原生分割相机](https://gazebosim.org/api/sensors/6/segmentationcamera_igngazebo.html)

每次移动静态车体支架后从 `/world/dataset_lab/pose/info` 回读同一位姿，再等至少两个传感器周期，严格匹配 RGB、实例图、CameraInfo 的整型纳秒时间戳。采集客户端只接受打包的 RGB8。检测框来自同一稳定实例的全部可见像素，用左闭右开边界归一化。小于 12 个可见像素或最短边不足 3 像素的碎片存在掩膜和 `ignored_tiny`，不参与监督。针对性采样要求焦点有至少 60 个可见像素。

每批独立种子改变安全摆放及朝向，承托物移动时瓶子随动。约三分之一批次保留原材质及光照，第零批还保留原布局。其他批次改变颜色、PBR 粗糙度与金属度、环境光和方向光。车体足迹避开隔墙与家具。视角保留水平安装姿态，近距离对准瓶子，同时预留抬高瓶子的取景距离。每十批中第 3、8 批用于 val，第 6 批用于 test，其余用于 train（批号从 0 起）。对全部集合统一去重，比较原始 RGB 的 SHA256 和 20×15 RGB 缩略图平均绝对差（≤2.5/255）。80×60 亮度图极差小于 12 或标准差小于 2 的画面会重新采样。

## 试验集、目视检查与全量采集

每次指定新的输出目录，已有结果会保留。生成中的目录带 `.partial-`，成功后整目录原子改名。恢复一次失败采集时可指定新目录，失败批次的 `render.log` 和已采集帧仍可检查。下面使用本次交付的路径，复现时可给 `D` 指定另一目录。

```bash
export D="$V/indoor"
python3 "$T/collect.py" "$D/pilot" --count 100 --batch-size 10 --seed 3576
python3 "$T/audit.py" "$D/pilot" --image b001_0003
```

打开 `pilot/previews/page-*.jpg` 查看全部试验图。`--image` 会另存全分辨率原图与叠框对照。原图、掩膜和对应标签都在同名文件下。检查遮挡轮廓、多 link 合并、同类实例分离、画幅边缘、瓶盖和背景。逐图审核另以建筑和家具的 SDF 原始盒体和圆柱对稀疏像素做最近视线交点校验。车体自身的遮挡由 Ogre2 原生深度缓冲处理。审核报告记录被建筑遮住的目标射线、分歧数以及前景一致率。这个计算仅用于质检。若发现误标，按实例编号回查该批世界，修正映射或相机同步后重采并复核。

```bash
# 目视核对后把笔记替换成实际结论
python3 "$T/audit.py" "$D/pilot" --review-note '填写实际核对的画面、实例及遮挡结果'
python3 "$T/collect.py" "$D/dataset" --count 2000 --batch-size 50 --seed 7152 --pilot "$D/pilot"
python3 "$T/audit.py" "$D/dataset"
```

数据目录含 `images/{train,val,test}`、`labels/{train,val,test}`、`masks/{train,val,test}` 和 `data.yaml`。每帧在 `frames.jsonl` 记录批次、种子、源场景摘要、底盘与光心世界位姿、仿真纳秒、内参、实例号、可见像素数和框。每批保存完全展开的世界 SDF、材料和光照、实例几何及拒收计数。负样本有空的同名 TXT。审核逐一核对图像、标签、掩膜及清单，验证框、类别、重复、配置分组，统计各类框、小框、碎片和背景数。数据搬迁后更新 `data.yaml` 的绝对 `path` 并重新运行审核。

## 训练前的同图诊断

现有 ONNX 是 Rockchip Model Zoo 的九输出模型。PT 与 ONNX 的有框结果使用同一 RGB letterbox、黑边、/255、DFL 解码口径、逐类 NMS 和反填充坐标。RKNN 输入使用 uint8 NHWC，除 255 已包含在 Toolkit2 配置中。下面在相同的试验 val 图片上比较。COCO 的 dining table、chair、bottle 分别对到 60、56、39。纸箱和柜子在原模型的可比类别中记为空。报告含逐类 AP、固定阈值 P/R、相对 PT 的匹配数、框 IoU 和置信度差。

```bash
export BASE="$V/baseline-final"
mkdir -p "$BASE"
"$PY" "$T/predict.py" pt "$V/assets/yolov8n.pt" "$D/pilot/images/val" "$BASE/pt.json" --nc 80
"$RKPY" "$T/predict.py" onnx "$ZOO/yolov8n.onnx" "$D/pilot/images/val" "$BASE/onnx.json" --nc 80
# 复现现有模型目录旁的 dataset.txt，用绝对路径供 Toolkit2 校准
realpath "$ZOO/bus.jpg" > "$BASE/original-calibration.txt"
(cd "$BASE" && "$RKPY" "$T/predict.py" sim "$ZOO/yolov8n.onnx" "$D/pilot/images/val" int8-sim.json \
  --nc 80 --calibration original-calibration.txt --export-rknn rebuilt.rknn)
python3 "$T/compare.py" "$D/pilot" "$BASE/comparison.json" "$BASE/pt.json" "$BASE/onnx.json" "$BASE/int8-sim.json" --split val
```

Toolkit2 的 x86 模拟器须从 ONNX 在同一进程内 build。板上运行原有二进制的步骤见下文，单独报告后端为 `board`。旧 COCO 模型默认填充值为 0。自定义模型从配套 model.json 读取参数，发布配置为 114 灰边。可用 `--pad 0 --min-side 0` 重现旧的预处理与裁框。一次对照的全部后端使用相同值。

## 迁移学习、转换和独立测试

在训练集和验证集上确定部署配置后，可再采一组独立测试图。下面的命令同时复现本次 200 张原测试图和 100 张额外盲测图的后端对照。额外采集会加载原 2,000 张的图像指纹、检查参考审核摘要，排除共享配置及近重复。十个新批次全部进入 test。

```bash
"$PY" "$T/train.py" "$D/dataset" "$V/training"
"$PY" "$T/export_model.py" "$V/training/fit/weights/best.pt" "$D/dataset" "$V/model"
python3 "$T/collect.py" "$D/holdout" --count 100 --batch-size 10 --seed 237576 --holdout "$D/dataset"
python3 "$T/audit.py" "$D/holdout"
(cd "$V/model" && "$RKPY" "$T/predict.py" sim best.onnx "$D/dataset/images/test" int8-test.json \
  --nc 5 --calibration calibration.txt --export-rknn best.rknn \
  --also "$D/holdout/images/test" int8-holdout.json --also "$D/dataset/images/val" int8-val.json)
"$PY" "$T/predict.py" pt "$V/training/fit/weights/best.pt" "$D/dataset/images/test" "$V/model/pt-test.json" --nc 5 \
  --also "$D/holdout/images/test" "$V/model/pt-holdout.json"
"$RKPY" "$T/predict.py" onnx "$V/model/best.onnx" "$D/dataset/images/test" "$V/model/onnx-test.json" --nc 5 \
  --also "$D/holdout/images/test" "$V/model/onnx-holdout.json"
python3 "$T/compare.py" "$D/dataset" "$V/model/comparison.json" "$V/model/"{pt-test,onnx-test,int8-test}.json
python3 "$T/compare.py" "$D/holdout" "$V/model/holdout-comparison.json" "$V/model/"{pt-holdout,onnx-holdout,int8-holdout}.json
export REL=$(python3 "$T/release.py" "$V/model" "$V/releases")
```

初始配置为 YOLOv8n COCO 权重、100 epochs、640 像素、patience 30、plots=True。脚本实测 CUDA 可用性和空闲显存，有至少 5.5 GiB 时用 batch 16，3.5 GiB 时用 8，其余用 4，可传 `--batch`。训练中断后原命令附加 `--resume`。训练输出 `training/fit/weights/{best,last}.pt`、`results.csv`、`results.png`，专用 `val`、`test` 子目录含混淆矩阵及 PR 曲线。`metrics.json` 中的逐类 P、R 来自 Ultralytics 的工作点。部署对照表另以置信度 0.25、IoU 0.50 给出 P、R。AP50–95 使用从 0.50 到 0.95 的十个 IoU 阈值。[Ultralytics 验证接口](https://docs.ultralytics.com/modes/val/)

ONNX 每个 80、40、20 网格均输出 64 路 DFL、5 路分类 sigmoid、1 路截断分数和。图外按 stride 8/16/32、16 个回归 bin 解码，按类别 NMS。模型区分归一化输入与未归一化 RGB8。代码同时校验形状、顺序和类别。自定义模型在 RGB、校准和板端预处理统一使用 (114,114,114) 灰边。框裁回原图后按训练标注规则剔除最短边小于 3 px 的残条。INT8 从训练集按批次和采集焦点选择 128 张真实 Gazebo RGB，先按实际推理方式填边，再做校准。来源、原图 SHA256、时间戳存在 `model/calibration.json`。`predict.py --also 图像目录 输出.json` 可在同一运行时评估其他分组，复用同一次量化。[Rockchip YOLOv8 官方输出说明](https://github.com/airockchip/rknn_model_zoo/blob/main/examples/yolov8/README.md)

## 板上发布、回退与运动验收

`deploy.sh` 将带内容摘要的独立目录安装到 `/home/cat/robot_vision/releases`，板上先校验每个文件的 SHA256。它复用现有 RKNNLite / NPU Runtime 和 Humble。脚本可交互使用现有 SSH 凭据。若使用 Windows 端已经配好的 SSH，WSL 可用 `VISION_SSH=ssh.exe`。发布目录中 `best.rknn`、`classes.txt`、`model.json` 及解码脚本成套使用。

```bash
export BOARD=cat@192.168.137.229
tools/vision/deploy.sh "$BOARD" "$REL"
# 下行在电脑端打印这次实际发布的板端路径
echo "/home/cat/robot_vision/releases/$(basename "$REL")"
```

板上将 `REL` 设为上一步输出的路径。已有服务可以继续处理原图。独立验收只额外订阅 RGB，`--moving` 另订阅 `/odom`，只对与图像时间接近且有运动的帧计数。暂停已有额外 NPU 负载后测得的帧率更便于与单模型历史值比较。结束验收进程即可回到原有服务。若接入既有服务，先核对它是否使用九输出、动态 `nc`、RGB 灰边 114 和 3 像素最短边，保存原模型及类别路径，再用该服务已有的参数机制一并选择新模型与类别。回退时一并恢复原路径。现有服务的具体入口须以板上实际启动配置为准。

```bash
# 板上，在已能 import rknnlite 和 rclpy 的 Python 环境执行
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python3 "$REL/board_live.py" "/home/cat/robot_vision/evidence/run-$(date +%s)" --moving --frames 180 --timeout 120
```

电脑端按正式启动方式进入原室内环境，用唯一的键盘速度源行驶。通过北侧门洞分别观察装配桌与柜子，走廊可近看箱上瓶子。板上输出 `live.json`、首帧与逐类最高置信度截图，帧详情含时间戳、里程计速度和预测。FPS 按连续通过运动筛选的相邻帧墙钟间隔计算，另存包含停车间隔的 overall_fps。耗时统计 `RKNNLite.inference` 整次调用，包括输入输出开销。现场出现次数不能直接换算成 Precision 或 Recall。独立带标测试集的板端精度可如下复测，传输文件只需 RGB 图片。

```bash
# 电脑端。若凭据在 Windows，可先 export VISION_SSH=ssh.exe
SSH_CMD=${VISION_SSH:-ssh}
export E="/home/cat/robot_vision/validation/$(basename "$REL")"
"$SSH_CMD" "$BOARD" "mkdir -p '$E/pilot' '$E/test' '$E/holdout'"
tar -C "$D/pilot/images/val" -cf - . | "$SSH_CMD" "$BOARD" "tar -C '$E/pilot' -xf -"
tar -C "$D/dataset/images/test" -cf - . | "$SSH_CMD" "$BOARD" "tar -C '$E/test' -xf -"
tar -C "$D/holdout/images/test" -cf - . | "$SSH_CMD" "$BOARD" "tar -C '$E/holdout' -xf -"
# 板上。将 OLD 指向现有服务配置里的原始 COCO RKNN，REL 使用发布目录的绝对路径
export E="/home/cat/robot_vision/validation/$(basename "$REL")"
python3 "$REL/predict.py" board "$OLD" "$E/pilot" "$E/original-board.json" --nc 80
python3 "$REL/predict.py" board "$REL/best.rknn" "$E/test" "$E/custom-board.json" --nc 5 \
  --also "$E/holdout" "$E/holdout-board.json"
# 电脑取回结果，按相同文件名与每张输入的 SHA256 对比
"$SSH_CMD" "$BOARD" "cat '$E/original-board.json'" > "$BASE/original-board.json"
"$SSH_CMD" "$BOARD" "cat '$E/custom-board.json'" > "$V/model/custom-board.json"
"$SSH_CMD" "$BOARD" "cat '$E/holdout-board.json'" > "$V/model/holdout-board.json"
python3 "$T/compare.py" "$D/pilot" "$BASE/with-board.json" "$BASE/"{pt,onnx,int8-sim,original-board}.json --split val
python3 "$T/compare.py" "$D/dataset" "$V/model/with-board.json" "$V/model/"{pt-test,onnx-test,int8-test,custom-board}.json
python3 "$T/compare.py" "$D/holdout" "$V/model/holdout-with-board.json" "$V/model/"{pt-holdout,onnx-holdout,int8-holdout,holdout-board}.json
```

电脑端可在一个终端运行 `scripts/start_simulation.sh gui:=false rviz:=false`，在另一个终端激活 Humble、执行 `source scripts/dds_env.sh`，然后运行 `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.45`。保持唯一的键盘指令源。板端验收退出后原服务可按原方式直接使用。

## 自动测试

```bash
timeout 20 python3 tests/vision_checks.py
timeout 75 python3 tests/vision_checks.py --online
scripts/run_tests.sh --offline
source simulation_ws/install/setup.bash
timeout 300 python3 "$T/motion_sample.py" "$V/motion-repeat"
```

在线回归验证隔墙前后同一桌、椅、瓶的出现和消失。运动回放工具会在三个隔离的本机 DDS 域依次启动正常场景，走现有控制保护和桥接链，每段保存 12 张具有同步运动里程计的 RGB。可将这些 PNG 交给 `predict.py` 的任意后端做外观复查。例如在已经构建的电脑环境中回放，并保存带有后端名称的预测叠框。

```bash
(cd "$V/model" && "$RKPY" "$T/predict.py" sim best.onnx "$V/motion-repeat/images" "$V/motion-repeat/int8-sim.json" \
  --nc 5 --calibration calibration.txt --classes "$REL/classes.txt" --previews "$V/motion-repeat/host-sim-previews")
```
