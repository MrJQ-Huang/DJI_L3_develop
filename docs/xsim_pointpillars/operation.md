# XSIM PointPillars 第70轮权重：AT128部署与实时检测

日期：2026年11月26日。项目位置：`/home/agpc/Desktop/agps-perception-v1`。

## 当前已完成

- 原交付包735个文件逐项摘要通过；补充dataset源码中的三个关键文件与作业3999训练身份摘要一致。
- 使用原生DatasetTemplate、PointFeatureEncoder、DataProcessor及PointPillar数值实现。
- 在Thor ARM64编译了原始IoU/NMS及roiaware算子；CPU体素化依赖为spconv 2.3.6、cumm 0.4.11，版本号与训练环境对应。
- 127项模型状态全部严格加载，FP32推理，禁用TF32；未使用TensorRT、FP16或重新训练。
- 三帧参考样例的框数与类别匹配一致：73、39、71；最大框中心差约0.71mm，最大尺寸差约0.96mm，最大yaw差约0.00047rad，最大分数差约0.00024。
- 实测AT128单帧离线回放及连续20帧推理、保存、BEV和3D可视化均已跑通。
- 17项输入与缓存回归检查通过；另已验证原生CUDA NMS、空帧无旧预测、原生体素化保留前32点的顺序、重复FP32推理逐项一致。

当前实时 GUI 另已完成检测范围限制与 GPU 混合精度加速；共 34 项输入、缓存、ROI 和 GUI 回归检查通过。下文的原始 FP32 记录仍作为可复算基线保留，CLI 默认也仍使用原始 FP32 精度和训练范围。

参考预测来自服务器既有batch=4测试，本机采用batch=1。上述是初步数值回归，不是新执行的服务器batch=1对照，也不是实车检测精度验收。

## 启动

### 实时可视化上位机

双击桌面 **XSIM 实时点云检测**，或执行：

```bash
bash /home/agpc/Desktop/agps-perception-v1/scripts/run_xsim_pointpillars.sh gui
```

进入界面后点击“启动”。若完整上位机已运行 AT128 采集，程序发现 UDP 2369 占用时默认选择“订阅已有 AT128 采集”；否则选择“启动 AT128 驱动并推理”。启动时会核验登记 SN、点云 frame、源码、完整 YAML 和权重摘要。停止仅释放本窗口的订阅及它自行启动的驱动，不会终止其他上位机的采集。

**GUI 检测范围为 X=0～10 m、Y=−4～+4 m**，边界包含在内，Z 范围及角度限制沿用训练配置。该范围在模型坐标下应用，先裁剪输入，再按检测框中心限制输出；跨边界目标的框角点可能在范围之外。**点云显示范围保持原状**，仍可选择原训练视场或全部有效点；原始数据不删除。模型的 480×512 BEV 网格、权重和训练 YAML 不变，没有通过缩小网格改变锚点坐标。

“采集与推理”中可选择 FP32、TF32 或 FP16。本机经过数值对照后默认选择 **FP16 GPU 混合精度、FP32 后处理/NMS**；停止后可切回“FP32 · 原始精度基线”。原权重仍以 FP32 严格加载，未重新训练或替换原生 NMS。若本地 `acceleration_validation.json` 不存在或未通过，默认回退 FP32。启动时也可明确指定：

```bash
bash scripts/run_xsim_pointpillars.sh gui --precision fp32
```

操作：

- 点云为清晰的浅蓝灰色；车辆绿框、行人橙框、骑行者蓝框。单击表格可高亮框并查看尺寸、中心和 yaw。
- 左键旋转、右键平移、滚轮缩放；支持三维投影视图、俯视和适应点云。
- 显示分数可调 0.10～0.99，三类可分别隐藏；**只筛选画面和表格**。模型的 0.10 分数阈值和 0.70 NMS 阈值不变。
- 点大小 1～6 px，点数比例 100/80/60/40/20%；可切换训练视场内点云与全部有效点。这些设置不改变模型输入和快照数据。
- “暂停画面”保留当前显示帧，后台推理继续；恢复后直接显示最新帧。超过 2 秒的旧帧、暂停或停止状态会明确标记。
- “保存当前帧快照”保存**当前显示的那一帧**，包括暂停时显示的历史帧。保存完整原始数据与全部原生预测，不受显示分数、类别或点数比例影响。
- 侧栏显示源帧率、推理帧率、模型耗时、接收至预测/显示提交的延迟、点数和最新帧策略跳过数。延迟以主机 ROS 接收为起点，不含雷达扫描时间或屏幕实际扫描输出。

每次启动单独建立 `data/xsim_pointpillars/gui_runs/<时间戳>/`：

```text
<run>/
├── model_identity.json      # 原始模型及源码身份、FP32
├── settings.json            # 采集模式、模型坐标变换、缓存容量
├── predictions.jsonl        # 逐帧区域内预测、区域外框计数和来源元数据
├── ros-source.log           # 容器订阅与驱动日志
├── summary.json             # 停止后写入运行状态、处理数量
└── snapshots/<时间戳_源帧号>/
    ├── snapshot.json        # complete 才表示完整写入；失败时保留 writing
    ├── raw_xyz.npy          # 原始 XYZ，未按画面抽样
    ├── transformed_xyz.npy  # 全部有效模型坐标点
    ├── model_xyz.npy        # 检测区域内的推理实际输入
    ├── display_xyz.npy      # 原训练视场点云，未按检测区域裁剪
    ├── pointcloud2.data     # 含全部原始字段的数据区
    ├── predictions.npz     # 中心在检测区域内的预测及逆变换后完整姿态
    ├── native_predictions.npz # 原生后处理的全部框，含区域外提议，供复查
    ├── result.json         # 来源、时间、模型身份、变换、预测
    ├── display.json        # 分数、类别、点数比例、相机视角、画面年龄
    └── view.png            # 当前点云画面
```

实时窗口不自动录制每一帧的全部点云；需要连续原始数据保存时，使用下方诊断 CLI 或已有录制工具。每台窗口的源缓存与 GUI 交换缓存各只保留最新一帧；后台忙时跳过历史帧，不把跳帧等同于网络丢包。错误详情显示于日志；若加载或取帧失败，可停止后重试。

Qt 使用本机 `python3-pyqt5`，在 XSIM 虚拟环境中仅链接 `PyQt5` 包，不把整个系统 Python 包目录加入环境，避免覆盖已验证的 NumPy/Torch 依赖。重建 GUI 依赖和桌面入口：

```bash
bash /home/agpc/Desktop/agps-perception-v1/scripts/xsim_pointpillars/install_gui.sh
```

本机实测两轮启动/停止/重连共处理 26 帧，完整快照保存成功，800×600 窗口可操作；点云渲染器为 NVIDIA Thor。短测中源点云约 10 Hz、推理约 5.5～5.8 Hz；去掉前两帧后模型耗时中位数约 87～90 ms，接收至预测约 256～258 ms。此项是实时链路和界面验收，不代表目标检测精度通过或达到源端全帧处理。原始记录为 `data/xsim_pointpillars/gui_validation.json` 及所列运行目录。

### 检测范围与 GPU 加速验收（2026年11月26日）

对相同的 5 份裁剪后输入（2 份 AT128 实测、3 份服务器样例），分别预热并重复执行：

| 精度 | 模型侧耗时中位数 | 区域内预测相对 FP32 |
|---|---:|---|
| FP32 | 75.5 ms | 基线 |
| TF32 | 23.8 ms | 框数和类别一致，最大中心差 1.2 mm |
| FP16 混合精度 | 17.1 ms | 框数和类别一致，最大中心差 3.9 mm |

比较门限为中心 20 mm、尺寸 20 mm、yaw 0.01 rad、分数 0.01；五份样例全部通过，选择最快且至少提升 10% 的通过模式作为 GUI 默认。含一份区域内无检测框样例，因此不能将其理解为五份都有有效目标。数值对照报告为 `data/xsim_pointpillars/acceleration_validation.json`，逐样例预测在 `acceleration_benchmark/`。

随后在实际 GUI 中进行两轮启动/停止和重连，共处理 124 帧；推理频率约 9.8～10 Hz，模型侧中位数约 30～34 ms、接收至预测约 92～99 ms。实时结果包含 GUI、采集和系统调度竞争，不能直接套用离线 17 ms。显示点云逐帧核对与原有 FOV 处理一致，推理输入及输出框中心均在指定区域内；完整快照和 800×600 布局检查通过。原始记录在 `data/xsim_pointpillars/gui_roi_validation.json`。

CPU 前处理已取消恒等坐标变换和 float32 恒等往返时无必要的二次角度检查，保留点顺序及边界语义。该版本未更改功耗模式、系统时钟、雷达回波模式或设备网口。精度加速采用 PyTorch autocast（[官方说明](https://docs.pytorch.org/docs/2.10/amp.html)），数值对照不替代真实目标检测准确率验收；启动预热仍可能跳过源帧。

改动前代码备份：`data/xsim_pointpillars/change_backups/pre_roi_acceleration_20261126_161529.tar.gz`。精度回退只需在 GUI 选择 FP32；该操作仍保留本次要求的 10 m × 8 m 检测范围。

### 命令行诊断与保存

```bash
cd /home/agpc/Desktop/agps-perception-v1
```

重新运行三帧参考样例：

```bash
bash scripts/run_xsim_pointpillars.sh reference
```

回放已经保存的实测AT128原始XYZ：

```bash
bash scripts/run_xsim_pointpillars.sh offline \
  --input data/xsim_pointpillars/preflight_20261126_101959/raw_xyz.npy \
  --metadata data/xsim_pointpillars/preflight_20261126_101959/capture.json \
  --confirm-sensor-frame
```

临时启动现有AT128驱动，处理20帧后退出：

```bash
bash scripts/run_xsim_pointpillars.sh live \
  --start-driver --frames 20 --confirm-sensor-frame
```

连续运行直至按Ctrl+C：

```bash
bash scripts/run_xsim_pointpillars.sh live \
  --start-driver --frames 0 --confirm-sensor-frame
```

如果完整上位机已经运行AT128驱动，去掉 `--start-driver`，仅订阅已有话题。程序默认使用现有 `agps` ROS容器；可通过 `--container` 指定另一个有同套驱动与设备配置的ROS容器。占用中的UDP端口不会被接管。

`--confirm-sensor-frame` 表示确认当前雷达以1.8m高度水平安装，原始XYZ为米、X前/Y左/Z上。该确认基于用户提供的安装条件；左右目标方向及物理高度仍需现场核对。没有自动加减1.8m或拟合、压平地面。

若有独立标定得到的坐标变换，可使用 `--transform matrix.json` 替代该确认；文件内容为4×4刚体矩阵，方向是 **model_from_input**，平移单位为米。预测同时保存逆变换后的中心和完整xyzw姿态四元数，不将含俯仰/横滚的框错误地压缩成一个雷达yaw。

## 保存与可视化

每次执行都会在 `data/xsim_pointpillars/runs/` 下建立新的带时间戳目录，启动时打印 `OUTPUT` 路径。

```text
<run>/
├── model_identity.json          # 权重、YAML摘要、严格加载及运行环境
├── summary.json                 # 处理数量、源帧跳过情况
├── index.html                   # BEV结果入口
├── ros-source.log               # 实时模式的驱动与订阅诊断
└── <frame>/
    ├── raw_xyz.npy              # 输入坐标系下的原始XYZ
    ├── transformed_xyz.npy      # 去除无效点后，变换到模型坐标的XYZ
    ├── model_xyz.npy            # 最终FOV和ROI裁剪后的float32 N×3
    ├── pointcloud2.data         # 实时模式原始消息数据区，含全部字段及padding
    ├── predictions.npz          # 原生框、类别、分数；另含输入系框中心和完整姿态
    ├── result.json              # 原始消息布局、时间戳、计数、矩阵、预测、耗时
    ├── bev.png                  # 部分帧生成的BEV图
    └── cloud_boxes.html         # 首帧独立3D交互图
```

打开run目录中的 `index.html` 可选择已绘制的BEV帧，并进入首帧3D视图。HTML包含绘图库，可离线打开。

实时模式默认每处理10帧绘图一次，另补画最后一帧；**每一帧实际处理的数据与预测仍完整保存**。可用 `--render-every 1` 为每个已处理帧绘图，但绘图会占用处理时间。可视化最多显示10万BEV点或3万3D点，该抽样不进入推理或保存的模型输入。

## 数据定义与预处理

- 设备：AT128，SN `AT37CB509C33CD54`，`192.168.1.202`经`mgbe3_0`回传到`.88:2369`。
- 话题：`/calibration/at128/points`；frame：`at128_lidar`。
- 一条消息为SDK扫描回调输出的完整有效点云，不是GUI预览点。驱动剔除非有限点及全零占位点，不额外降采样、删地面或叠帧。
- 实测PointCloud2小端、`point_step=27`。字段为x/y/z/intensity/ring/confidence/timestamp；按字段类型、偏移、点步长及行步长解析。
- 模型只消费XYZ；collate阶段增加的batch索引由原生框架管理。
- 当前UDP协议4.3实测回波模式为`0x39`（双回波），echo_number=2；基线保留当前模式，没有自动改成单回波。
- ROS头时间为主机发布时刻；SDK逐点timestamp在此解析器中来自相应数据包的传感器时间，不能视为已包含逐激光发射时间修正。没有显式运动补偿。
- 本轮采样的雷达内部时间与主机日期不一致，不能直接用于跨设备同步。每帧记录点时间范围及与主机的粗略一致性标志；静态单帧推理只消费XYZ，不使用这一时间做补偿或同步。
- 自启动驱动时丢弃第一条SDK启动消息，避免启动中途接入的短扫描；订阅已运行驱动时不丢弃首条订阅消息。当前稳定扫描的有效点时间跨度约52ms。原始UDP序号连续性仍未做完整验收。
- 顺序为：解析、有限值检查、去除零占位点、经已确认的刚体变换进入模型坐标、FOV和ROI裁剪、连续float32三列数组、原生prepare_data与体素化。
- 水平FOV为[-60°,60°]，垂直FOV为[-12.5°,2.4°]；ROI为 `[0,-40.96,-4] <= XYZ < [76.8,40.96,4]`。
- 保留点顺序。原生voxel为[0.16,0.16,8]、每voxel最多32点、最多60000个voxels。没有额外外部VoxelGrid。
- 分数阈值0.1、NMS阈值0.7及类别顺序保持原YAML。空输入返回空检测，不复用上一帧。

## 本次实测性能及限制

连续20帧测试中，模型侧prepare/H2D/前向/NMS合计时间中位数约76ms，ROS订阅接收至预测完成约197ms，后者不含雷达扫描采样时间。首帧冷启动更慢。

此次从源序列1处理至51，共处理20帧，按最新帧策略跳过31帧；绘图和完整磁盘保存也计入消费循环开销。因此这次诊断模式没有达到源10Hz全帧处理。跳过源帧不能解释为已测得网络丢包。缓存容量为一帧，消费者变慢不会积压历史图像。

尚未通过的实车验收包括：独立人工目标核对、实际左右轴方向检查、安装精确姿态测量、真实标注精度和运动扫描效果。室内结构上的低分预测需要人工检查；三类框有输出不意味着现场目标识别正确。当前双回波、运动扫描与训练虚拟瞬时扫描的差异也已保留记录。

## 文件身份、兼容适配与重建

模型资产已复制到 `data/xsim_pointpillars/models/`，运行不再依赖Downloads原文件是否保留。

原交付源码在 `data/xsim_pointpillars/source_job3999_20261126/`；实际运行副本在 `data/xsim_pointpillars/runtime/L4DR/`。运行副本只收紧模块导入注册表，避免导入未配置模型的额外算子；配置使用的数值模块保持原文件内容，启动会逐项验证源码摘要。

依赖源码使用官方固定版本：spconv v2.3.6、cumm v0.4.11。cumm仅补充了现代编译器要求的`<cstdint>`头文件。PointPillars所需原始CUDA扩展直接编译为sm_110；未替换NMS或体素化算法。

环境在 `data/xsim_pointpillars/environment/`，通过只读搜索路径复用本机已验证的Torch 2.10/cu130基础环境，新依赖安装在独立环境中。因此不应删除原 `data/perception/environments/trt-fp16/` 基础环境。模型不依赖该环境的YOLO权重或推理服务。

源码与基础Torch环境仍在时，可执行以下脚本重建：

```bash
bash scripts/xsim_pointpillars/build_environment.sh
```

完整验收记录在 `data/xsim_pointpillars/deployment_validation.json`；依赖清单在`environment.freeze.txt`，编译日志在同一目录的`build-*.log`。
