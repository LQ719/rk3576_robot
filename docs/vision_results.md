# 室内 YOLO 实测记录

2026-12-03 在本工程 WSL2 中执行。代码入口、参数和从空目录复现的命令见[中文操作手册](../tools/vision/README.md)。生成文件在本机 `.work/vision`，仅源文件和本记录纳入版本管理。

## 工程与设备

|项目|实测|
|---|---|
|操作系统与仿真|Ubuntu 22.04.5、WSL2、Humble、Fortress 6.18.0、Ogre2|
|图形驱动|WSLg 默认 D3D12 AMD Radeon 610M、GL 4.2。本次渲染用 llvmpipe|
|训练 GPU|NVIDIA GeForce RTX 5060 Laptop GPU，8151 MiB，compute capability 12.0|
|CUDA 与训练环境|驱动报告 CUDA UMD 13.4，未安装独立 nvcc。工程 venv 中 PyTorch 2.7.1+cu128、torchvision 0.22.1、Ultralytics 8.3.230，实测 CUDA 张量运算通过|
|转换工具链|既有 `~/lab-ai/.venv`，RKNN Toolkit2 2.3.2、ONNX 1.16.1、ORT 1.23.2。旧环境的 torch 为 2.4.0+cu121。Model Zoo 提交 `bad6c7334531becaf90a561988519b7bec34d0ab`|
|相机|同一仿真纳秒的 RGB、panoptic 和 CameraInfo。实测 640×480，K=(554.25629, 554.25625, 320, 240)，分别为 fx、fy、cx、cy|

## 试验集复核

首次采集的 100 张中发现两张近纯色背景图，随后加入亮度对比度筛选并补采。交付的 100 张来自 10 个独立配置，train/val/test 为 70/20/10，10 张为空背景，40 张保留正式材质及光照。全库未发现重复和低对比度残留。共 164 个有效框，依类别顺序为 38 张桌、39 把椅、42 个纸箱、24 个柜体、21 个瓶子实例。13 个瓶子框面积小于 32² 像素，瓶子框宽高的中位数分别为 24、41 像素。

已查看 100 帧联系表并复看补采帧。桌面及分离的桌腿合为一框，重叠的同类纸箱保持独立编号，桌上瓶子保留单独轮廓。独立稀疏几何复核共 181,300 条射线，其中 29,988 条涉及可见前景，1,685 条在到达目标前被建筑挡住。抽中的像素与原生实例图全部一致。在线定向用例先拍到装配桌、椅、瓶，再从中墙背面朝向同一组物体，三者均从原生掩膜中消失。[RGB 与叠框对照](../.work/vision/indoor/pilot/previews/b001_0003.jpg) · [逐类统计与几何检查](../.work/vision/indoor/pilot/audit.json)

## 全量数据

最终采集 2,000 张有效 RGB，用时 674.58 s。40 批独立场景配置按 28/8/4 批分给 train/val/test，各有 1,400/400/200 张。共 3,584 个有效目标框，各类数量为 table 877、chair 780、cardboard_box 925、cabinet 441、bottle 561。筛除 183 个低对比度候选和 12 个近重复候选。另外有 873 个候选的采样焦点不可见或不足 60 个像素，71 个候选不满足纯背景采样条件。[训练数据入口](../.work/vision/indoor/dataset/data.yaml) · [完整审核](../.work/vision/indoor/dataset/audit.json)

全量集含 120 张有场景结构的空背景图。700 张沿用原场景材质和光照，289 个瓶子框面积小于 32² 像素。独立几何审核检查了 3,626,000 条射线，43 处分歧均可在掩膜一像素邻域内找到预期标签，总一致率 99.99881%。27,735 条建筑在前、目标在后的射线全部得到背景标签，七个出现边缘分歧的帧名已写入审核 JSON。

## 通用模型的同图诊断

在上述试验集的 20 张 val 图上比较，三个后端收到的 640×640、RGB、黑边 letterbox 图像逐像素摘要相同。取分数 ≥0.01，逐类 NMS IoU 0.45。PT 与现有 ONNX 各有 20 个检测，全部同类匹配，平均框 IoU 0.99999924，平均绝对分差约 0.00000027。置信度 0.25 时两者各余 2 个检测，目标桌、椅、瓶的正确召回均为 0。纸箱、储物柜没有对应的 COCO 输出类别。

本地 Toolkit2 从现有 ONNX 和相邻 `dataset.txt` 指向的单张 bus.jpg 重建 INT8 模拟器。它在 0.01 时给出 33 个检测，11 个与 PT 匹配，平均 IoU 0.94869。在 0.25 时没有检出。本机留存的原始 RKNN 与重建文件 SHA256 不同。Toolkit2 的 x86 模拟器无法启动由 `load_rknn` 读入的成品。原始二进制的硬件对照需要实板执行。[同图对照明细](../.work/vision/baseline-final/comparison.json)

## GPU 训练及独立测试

RTX 5060 Laptop 上以 yolov8n.pt 初始化，imgsz 640、batch 16、patience 30，完成 100 轮。results.csv 累计训练与验证时间为 1,245.15 s（20 分 45 秒）。重新加载所选 best.pt，400 张 val 的 mAP50/mAP50–95 为 0.9929/0.9762，200 张独立 test 为 **0.9938/0.9800**。最低逐类 Recall 为桌子的 0.9545。以下均为 Ultralytics 在独立测试集上的结果。[best.pt](../.work/vision/training/fit/weights/best.pt) · [last.pt](../.work/vision/training/fit/weights/last.pt) · [训练曲线](../.work/vision/training/fit/results.png) · [测试混淆矩阵](../.work/vision/training/test/confusion_matrix.png) · [测试 PR 曲线](../.work/vision/training/test/BoxPR_curve.png)

|类别|测试实例|Precision|Recall|AP50|AP50–95|
|---|---:|---:|---:|---:|---:|
|table|88|0.9778|0.9545|0.9927|0.9503|
|chair|78|0.9931|1.0000|0.9950|0.9936|
|cardboard_box|102|0.9990|1.0000|0.9950|0.9950|
|cabinet|42|0.9979|0.9762|0.9912|0.9888|
|bottle|66|1.0000|0.9926|0.9950|0.9721|

训练曲线每轮使用 val。最终两套逐类指标保存在同一份结果文件中。[验证和测试明细](../.work/vision/training/metrics.json)

## 部署预处理的验证

第一次沿用旧 Model Zoo 的黑边，独立测试中出现沿图像上下边缘的伪框，有些裁回原图后只剩不到一个像素。随后用 400 张验证图比较填充值。固定置信度 0.25、相同 ONNX 和解码器，黑边下椅子/柜体 Precision 为 0.681/0.185，灰边 114 下为 0.980/0.925。按已定义的可见框规则再过滤最短边不足 3 px 的预测。发布包统一使用灰边重新校准，运行时从 `model.json` 读取填充值和裁框规则。[黑边验证](../.work/vision/padding-check/metrics-0.json) · [灰边验证](../.work/vision/padding-check/metrics-114.json)

最终 INT8 校准使用 128 张 Gazebo 训练 RGB，覆盖全部 28 个训练批次，其中 41 张有正式材质和光照。Toolkit2 报告第一层卷积中有权重 −26.620，并将各输出张量量化为 INT8。部署解码器要求 RKNN Python Runtime 返回反量化的浮点 DFL 和类别概率。导出与所有主机模拟器评估在同一量化会话完成。记录中的 RKNN SHA256 均为 `52eb55bf79371f390b352bf893d9000e8f3cad85f9f0edbc6c04fb948cf94821`。模型大小为 6,306,882 字节。[校准来源](../.work/vision/model/calibration.json) · [九输出 ONNX](../.work/vision/model/best.onnx) · [RK3576 发布包](../.work/vision/releases/gazebo-yolov8n-243d2d313d94b082.tar.gz)

## 冻结后的三后端同图对照

在填边和阈值固定后，另采 100 张只用于复验的图像。10 个新配置与此前的 40 个配置交集为零，采集器对原 2,000 张一并查重。独立复查也得到零个跨集近重复。盲测集含 164 个框、10 张背景，桌/椅/箱/柜/瓶各 44/35/43/24/18 个。181,300 条稀疏射线的几何标签全部与掩膜一致。设定 NMS IoU 0.45，用最低分数 0.01 的预测计算 101 点插值 AP，用置信度 0.25、匹配 IoU 0.50 计算下表的 P 与 R。Ultralytics 训练评估在上一节单列。[新场景审核](../.work/vision/indoor/holdout/audit.json) · [跨集复查](../.work/vision/indoor/holdout/cross-check.json) · [200 张同图结果](../.work/vision/model/comparison.json) · [100 张盲测结果](../.work/vision/model/holdout-comparison.json)

|数据与后端|mAP50|mAP50–95|
|---|---:|---:|
|200 张原测试 · PyTorch|0.9938|0.9652|
|200 张原测试 · ONNX|0.9938|0.9652|
|200 张原测试 · INT8 主机模拟器|0.9879|0.9574|
|100 张新增盲测 · PyTorch|0.9978|0.9613|
|100 张新增盲测 · ONNX|0.9978|0.9613|
|100 张新增盲测 · INT8 主机模拟器|0.9962|0.9578|

|INT8 类别|原测试 P|原测试 R|原测试 AP50|原测试 AP50–95|盲测 P|盲测 R|盲测 AP50|盲测 AP50–95|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|table|0.9670|1.0000|0.9989|0.9073|0.9362|1.0000|1.0000|0.9240|
|chair|0.7755|0.9744|0.9703|0.9668|0.8974|1.0000|1.0000|0.9840|
|cardboard_box|1.0000|0.9902|1.0000|0.9895|0.9773|1.0000|1.0000|0.9829|
|cabinet|1.0000|0.9762|0.9703|0.9674|0.9200|0.9583|0.9901|0.9901|
|bottle|1.0000|1.0000|1.0000|0.9560|0.9412|0.8889|0.9911|0.9082|

在 200 张原测试图上，PT 与 ONNX 的 377 个阈上框逐一匹配，平均 IoU 为 0.9999993。INT8 有 397 个阈上框，376 个与 PT 匹配，平均 IoU 为 0.9866。INT8 的椅子误报多于浮点模型。新增盲测中瓶子有 18 个，PT 检出 17 个，INT8 检出 16 个。两组仿真数据都达到本次 mAP50 ≥ 0.85、逐类 Recall ≥ 0.80 的目标。盲测瓶子的样本量最小。[400 张验证图的部署结果](../.work/vision/model/validation-deploy.json)

## 正式世界运动图像

使用正式 launch、原车体、桥和 control_guard，在装配间、储物间、走廊分别短程行驶。三段各采到 12 张 `/camera/image_raw`，采样时轮里程计前进速度均约 0.075 m/s。三段分属独立本机 DDS 会话，RGB 和里程计来自运行中的正式世界。[运动 RGB](../.work/vision/motion/images) · [装配间里程计与图像时戳](../.work/vision/motion/assembly.json)

用最终 RKNN 对应的主机模拟器回放这 36 张图。装配间 12/12 帧检出桌、椅、瓶，储物间 12/12 帧检出柜、箱，走廊 12/12 帧检出箱、瓶。走廊另有 6/12 帧将画面下部地面误识别为椅子，分数 0.31–0.65，同帧 PT 没有这项误报。三景对照固定取每段第六帧，另保留最高分的地面误报。图中文字标明电脑 Toolkit2 后端，推理输入只有 RGB。[三景检测回放](../.work/vision/motion/host-sim-views.jpg) · [走廊地面误报](../.work/vision/motion/host-sim-previews/hall_11.jpg) · [逐帧 INT8 预测](../.work/vision/motion/int8-sim.json)

## 工程回归

离线工程契约 7 项和 C++ guard 单元通过。真实 Fortress 的模拟板接口、Transport 与性能、物理闭环、控制节点故障、桥故障和自定义配置六组均通过。专项测试覆盖同一物体的非连通部件、左闭右开边界、填充还原、五类 DFL、逐类 NMS、相邻 RGB 行有填充字节的解包、重复图和定向墙体遮挡。发布脚本在工程内的临时目录实际完成两次相同版本的传输和校验。[原工程在线回归](../.run/results/20261203-182457-451357/summary.json)

一次单独运行 PT 诊断时，Ultralytics 首次导入在用户目录创建了默认配置。已将此次创建的目录移回工程，并修正入口。清除配置环境变量后复测，诊断使用输出目录下的配置，用户目录未再生成该文件。[独立调用复测](../.work/vision/probe/project-only.log)

## 鲁班猫 3 实板状态

指定地址为 `192.168.137.229`。Windows OpenSSH 客户端已连接 SSH 服务，使用用户确认的 `cat` 账户和已配置公钥尝试登录，服务端返回 `Permission denied (publickey,password)`。本次尚未读取板端服务配置或上传发布包。9.51 FPS 和 32.21 ms 为用户给出的原服务历史基线。新模型的实板帧率、NPU 调用耗时、硬件精度和板端截图待登录后采集。[SSH 实测](../.work/vision/board-ssh.log) · [发布、实板对照与回退命令](../tools/vision/README.md#板上发布回退与运动验收)

凭据可用后，在工程根目录发布已校验的版本。

```bash
VISION_SSH=ssh.exe tools/vision/deploy.sh cat@192.168.137.229 \
  .work/vision/releases/gazebo-yolov8n-243d2d313d94b082
```

在板上现有 RKNNLite 与 ROS Python 环境运行运动验收。电脑端同时启动原场景并通过唯一的 `/cmd_vel` 来源行驶。板上输出目录使用本次运行时间区分。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
REL=/home/cat/robot_vision/releases/gazebo-yolov8n-243d2d313d94b082
python3 "$REL/board_live.py" "/home/cat/robot_vision/evidence/run-$(date +%s)" --moving --frames 180 --timeout 120
```

### 已上传模型的配套文件

2026-12-03 晚，用户先将 `best.rknn` 上传至鲁班猫 3。随后通过 Windows OpenSSH 和 SCP，在 `cat@192.168.137.229` 上按完整 SHA256 找到了 `/home/cat/robot_vision/gazebo-yolov8n-int8-gv4BtPdb/best.rknn`。板端补齐同目录的 9 个文件，逐个核对模型和文件摘要后返回成功。板端配置入口为该目录的 `model.json`，此次操作仅涉及文件补传和完整性校验。新模型的实板推理性能仍待采集。[板端安装回执](../.work/vision/companion-check/board-install.json) · [原始数据定义、转换参数与上传命令](../.work/vision/rk3576-companion-243d2d313d94b082/RK3576_MODEL.md)
