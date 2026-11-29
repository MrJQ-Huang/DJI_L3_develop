# 自有 BEV L/CL 前向部署

## 2026-11-10：现场行人弱监督试用适配

CL 可选适配器 `data/bev/artifacts/adapters/pedestrian-weak2d-20261110/manifest.json`
使用旧录包中人工二维人员区域训练行人分类器，其他网络参数冻结；只重新计算原模型
NMS 后已有 Pedestrian 提案的分数。原框、朝向、类别、顺序和 Car/Cyclist 分数保留。
显示门槛仍为0.30，完整点云及其原始强度不改写。L模式继续使用原模型。

固定检查中，8帧调整数据的人员匹配从0/8到6/8，4帧历史检查从1/4到4/4，
12帧经图像复核的空场均无可见候选。实际配置的 TensorRT 后端原版/适配版各29次
真实推理复验通过。离线单帧总耗时中位数约411/414ms，不包含实时采集和Qt显示。
详见 `data/bev/verification/adaptation-20261110/REPORT.txt`。

这是相关历史片段上的二维复核，历史图像此前已被查看，源样例目视复核也晚于固定
历史检查，不能称为独立盲测或3D AP。228和397两帧仍漏检；没有三维框真值，尚不能
认定定位、尺寸、朝向或新人员泛化准确。适配器不能恢复原模型未提出的人员目标。
原本的安装几何仍为试运行估计，界面“试运行”标识继续保留。

模型、设备序列号、当前几何与标定会话哈希均绑定到适配器；参数变化会拒绝加载并
明确报错，不会静默使用旧适配参数。新标定完成后需重新验证适配器。
恢复原模型时，将 `deploy/bev_lcl/configs/front_lcl.json` 的
`model_adapter_manifest` 设为 `null` 并重启独立BEV服务；不删除录包和标定数据。
本轮原配置备份为 `data/bev/verification/adaptation-20261110/front_lcl-before-adapter.json`。

状态：2026-11-06。Thor 上已部署独立 FP32 PyTorch 环境及可选的 CL 图像 CNN/FPN
TensorRT FP32 加速镜像，固定样本数值回归通过；已根据人工安装估计与当前地面点云建立试运行配置，
实机三维检测精度及实时性仍需验证。不能将样例回放或二维测距视为实机 BEV 验收。

## 原软件中的操作

继续使用原桌面图标，或运行：

```bash
cd /home/agpc/Desktop/agps-perception-v1
bash scripts/start_perception.sh gui
```

总览的“检测方案”选择 `YOLO二维检测+测距` 或 `BEV三维检测`，然后使用
原“目标检测”开关。默认 YOLO。切换不重启相机/雷达、不改变标定参数；旧桥接
退出后再启动所选桥接，清除旧结果。十路相机仍保留预览，BEV 当前只支持
cam1+AT128 的前向区域，其他九路不冒充支持环视 BEV。

BEV 首次实机试运行默认 **L（激光雷达三维检测）**。它不使用图像像素特征，
但当前适配仍使用cam1几何/帧配对与前视投影。**CL（相机+激光雷达融合）**
已完成GPU固定样本和实机录包推理；原始 Torch 路径曾因帧龄超限丢弃结果，
现可选择下述 TensorRT 路径，但持续性能仍以完整 GUI 实测为准，不作为默认实时
保证。不扩大原1秒帧龄或0.1秒配对容差来掩盖限制。

BEV 服务由原启动器在宿主机启动，空闲时不加载模型。GUI 使用独立文件 IPC，
不安装深度学习依赖，不挂载 Docker socket。关闭检测释放模型；CUDA 进程
上下文可保留少量显存，这不代表模型仍在推理。

没有有效实机模型参考坐标时，会显示“待确认模型坐标与标定”。此状态
不是驱动失效，也不能通过关闭标定检查解决。YOLO 可继续使用。

当前 `front_at128_trial` 是明确的试运行配置：用户估计安装高度约1.82米、
朝前且居中；当前地面拟合距离约1.86米。虚拟模型坐标的XY原点取AT128，
朝向按安装前向并对地面调平，参考高度来自五帧训练样例近场道路的诊断估计
约0.46米。它不是已测量的车辆base_link，也未证明跨设备模型精度。
界面以“试运行”标识；原始强度不缩放，保留与训练数据分布不同的事实。

## 已验证的离线样例

正式运行镜像 `agps-bev-lcl:runtime-20261105`，环境安装于容器 `/opt/bev`。
独立于 `.venv-perception` 和原 GUI/ROS 容器。所有活动模型必需参数严格加载：
L 80 项、CL 437 项。五帧两模式的预处理数组逐元素相同；框/分数按原包
atol=0.002、rtol=0.0002 检查，未放宽阈值。

实测 FP32 单固定样例，预热 3 次、测量 10 次，包含读盘、预处理、推理、NMS：

| 模式 | p50 | p95 | PyTorch峰值allocated |
|---|---:|---:|---:|
| L | 119 ms | 130 ms | 约281 MiB |
| CL | 601 ms | 666 ms | 约11.1 GiB |

这是受控离线测量，不含设备采集、时间配对、GUI显示，也不是十路并行速度。
上表是早期 Torch 路径数据；FP16 未启用，TensorRT FP32 的可选部署见下节。
FP32 数值回归通过不等于现场识别精度通过，也不等于达到流畅实时。

首轮实机L已在原1秒帧龄上限、0.1秒主机接收时间配对限制下得到不同帧的
三维候选，采样时原帧年龄约0.52～0.69秒；这是通路验证，不是准确率或稳定FPS
验收。实机录包CL热态总处理约0.89秒，其中预处理约0.21秒、预测约0.65秒，
加上传输/等待后会超限。候选中有低置信输出，未经现场标注不能认定为真实目标。

用户空场检查发现0.11～0.23分的车辆/行人误检。原模型后处理阈值0.1仅用于
保留候选，不适合把每个候选都作为最终目标展示。界面显示阈值与模型后处理
分开管理：总览BEV方案旁的“显示置信度”默认0.30，可调整0.10～0.95。
鸟瞰图和相机投影同时过滤，并显示“展示数/原始候选数”；调整无需重启模型。
调整显示不改变原始输出、权重、回归结果或录制数据，也不证明
真实识别精度改善。

输入迁移存在实际分布差异：包内五帧L预处理后约1.86万～2.49万点，
当前某帧AT128前向输入约10.76万点；VoD这些样例强度中位数约114～141，
AT128当前原始强度显著更低。场景还从道路换为室内墙面、桌椅、标定板。
这些差异需要在相同实机数据上诊断和必要的场景适配，不能盲目缩放强度或
凭单次空场调整算法阈值后宣称已解决误检。

需要查看真实模型对包内样例的三维结果时，在总览选择 BEV 并开启检测，再执行：

```bash
bash scripts/bev/manage.sh up
python3 scripts/bev/control.py demo --mode CL --frame 00000
```

这是 Thor 实际推理，明确标为数据集回放，不能叠加到实时 cam1。
其他样例编号：00200、04673、05073、08385。

```bash
python3 scripts/bev/control.py live   # 切回真实输入；几何未确认时继续阻止输出
python3 scripts/bev/control.py off    # 停止检测
bash scripts/bev/manage.sh status     # 查看服务状态
bash scripts/bev/manage.sh down       # 宿主机停止独立 BEV 服务容器
```

`live`默认选择L。仅诊断CL时可用 `python3 scripts/bev/control.py live --mode CL`；
超时结果会被丢弃，不会伪装成实时输出。CLI模式会显示在原上位机中。

## Phase2：可选 TensorRT FP32 部署与回滚

最终决策为 **SINGLE TensorRT（single-pending）**，`latest_successor=false`。
successor 原型保留为显式 opt-in 实验，不随本次部署启用；最终实测数字与证据见
[Phase2 报告](../../data/bev/verification/realtime-phase2/REPORT.txt)为准。
已验证的 single-pending TRT 阶段在12相机原 GUI 下约1.453次首 paint/秒，
相机主机接收至首次 Qt paint 完成的 P50 约737ms。这不是曝光至屏幕延迟，
也不构成流畅实时或现场人车识别准确率验收。`latest_successor` 是独立实验开关，
不因选择 TRT 自动启用；本次部署保持关闭。

加速只替换 CL 的图像 backbone 与 neck；点云、几何散射和检测头保留原模型。
先严格加载 CL 的437项参数，再挂接引擎；L 路径不使用此引擎。权重 SHA256 为
`3103e01c9d4173ac8d1959ffe8a4cb6523b63210fe80f8d25de715b64352297d`。
已认证 manifest 位于 `data/bev/artifacts/engines/image-cnn-fp32-phase2/manifest.json`，
绑定权重、ONNX、engine 与回归报告哈希，以及 Thor SM110、TensorRT10.16.2.10、
固定 NCHW 输入 `1×3×1216×1952`、FP32 和关闭 TF32。更换版本或硬件需重新构建与
认证，不能仅改 manifest 中的哈希。引擎兼容性参考
[NVIDIA 官方说明](https://docs.nvidia.com/deeplearning/tensorrt/latest/inference-library/engine-compatibility.html)；
该链接随官方版本更新，本项目运行版本仍以 manifest 为准。

引擎重建使用 `scripts/bev/tensorrt_experiment.py` 的
`export → build → validate → walking → certify` 流程，在独立构建环境和新的输出目录执行。
`build` 保持 FP32、关闭 TF32；`validate` 检查原五帧，`walking` 检查八个 adjustment
录包输入，`certify` 仅在两组原容差检查通过后生成 manifest。原容差仍是
atol=0.002、rtol=0.0002，并检查类别顺序；这两组回归不是标注 GT、holdout 或精度提升证明。
实际服务适配另由 `scripts/bev/verify_accelerated_backend.py` 验证；GPU 验证只在服务
空闲且已安排独占验证时执行，不能与现场推理争用。输入、权重和校正文件保持原样。

运行库已单独暂存于 `data/bev/artifacts/runtime-trt-package/`（含来源哈希清单）。
完成下述停服、核验步骤后，才可重建独立加速镜像；不要在运行中覆盖镜像 tag：

```bash
docker build -f deploy/bev_lcl/container/Dockerfile.tensorrt \
  -t agps-bev-lcl:trt-fp32-phase2-20261106 data/bev/artifacts/runtime-trt-package
```

该镜像基于 `agps-bev-lcl:runtime-20261105`，只在 `/opt/bev-trt` 增加隔离运行库，
不覆盖 base 镜像、原 GUI、YOLO 或 Torch 环境。manager 根据
`deploy/bev_lcl/configs/front_lcl.json` 的非空 `image_engine_manifest` 选择固定加速镜像；
空值选择 base。加速容器传入固定 `PYTHONPATH=/workspace:/opt/bev-trt/python`，
base 传入 `/workspace`，不继承任意宿主搜索路径。配置路径相对于配置文件目录：

```json
"image_engine_manifest": "../../../data/bev/artifacts/engines/image-cnn-fp32-phase2/manifest.json",
"image_engine_required": false,
"latest_successor": false
```

`image_engine_required=false` 时初始化或执行失败会保留原 Torch GPU 回退，并报告
`torch_fallback` 和原因；`true` 时失败报错，不回退。确认加速必须在实际 CL 推理后查看
`status.json` / `result.json` 的 `provenance.loading.image_backend == "tensorrt"`，
并核对 runner 哈希；仅有 ready、无异常或镜像名称均不足以证明引擎在运行。

启用、重建和回滚都在无录制/求解的维护窗口进行，并暂停 GUI 自动重启检测。
以下命令只管理独立 BEV 容器，操作期间不要更改相机/雷达或标定：

1. **保持当前镜像与配置不变**，先关闭 GUI 的目标检测，再在宿主机执行
   `bash scripts/bev/manage.sh stop`（等待 disabled 且 models_loaded 为空），然后
   `bash scripts/bev/manage.sh down` 停止受管容器。
2. 在修改配置或重新构建同名镜像前，核验归属、当前镜像及已停止状态，并保存不可变 ID：

   ```bash
   bev_stopped_id="$(python3 - <<'PY'
   import runpy
   manager = runpy.run_path('scripts/bev/manage.py')
   info = manager['inspect_owned']()
   if not info or info['State']['Running']:
       raise SystemExit('需要已核验且停止的受管 BEV 容器')
   print(info['Id'])
   PY
   )"
   ```

   核验失败就停止操作；不用强制删除或名称通配符绕过检查。
3. 启用时设置上述 manifest；**回滚时将 `image_engine_manifest` 设为 `null`、
   `image_engine_required` 和 `latest_successor` 设为 `false`**，保留其余配置。
   需要重建加速镜像时，也在步骤2之后执行，不覆盖 base tag。
4. 仅删除步骤2核验的停止容器：`docker rm "$bev_stopped_id"`，不加 `-f`；随后
   `bash scripts/bev/manage.sh up`。回滚时将由空 manifest 选回 base 镜像。
   **不能先清空引擎路径再执行 down/归属核验**：manager 会按新配置选择镜像并拒绝
   尚存的旧容器。更换配置或镜像必须启动新进程；仅关闭再开启检测不会更换容器环境。
5. 新进程先空闲，用户开启检测后再核对实际 backend、首结果和原帧年龄。
   新进程首次导入、模型加载及引擎初始化与热态计时分别记录；不以缓存结果冒充冷启动通过。

## 数据和版本位置

- 原始交付：`data/bev/bundles/20261105/bev_vehicle_bundle/`，保持原文件内容。
- 工作副本：`data/bev/workspaces/20261105/bev_vehicle_bundle/`。
- 可重放源码补丁：`deploy/bev_lcl/patch_runtime.py`，只修改工作副本的导入和
  预处理追溯字段，保留模型计算、权重、阈值与原配置。
- 原生算子源码：`data/bev/artifacts/mmcv-2.0.1/`，构建修正为 C++17。
- 原生 wheel：`data/bev/artifacts/wheels/`，本机 aarch64、Python3.12、sm_110。
- 环境配方与锁：`deploy/bev_lcl/container/Dockerfile`、`requirements.lock.txt`。
- 设备配置：`deploy/bev_lcl/configs/front_lcl.json`。
- 初步安装记录：`deploy/bev_lcl/configs/installation_estimate.json`；
  `scripts/bev/initialize_geometry.py` 使用静态完整点云生成可追溯试运行配置。
- 独立校正文件：`data/bev/calibration_assets/`，由
  `scripts/bev/prepare_calibration_assets.py`复制并记录哈希。容器内按已有
  符号链接的目标路径只读挂载这些独立副本，运行时不依赖原半成品工程。
- 状态与结果：`data/bev/runtime/{control,status,result}.json`。
- GPU 回归与测试证据：`data/bev/verification/`。

环境实际为 torch2.10.0+cu130、torchvision0.25.0+cu130、MMCV2.0.1、
MMEngine0.8.4、MMDet3.1.0、NumPy1.26.4。MMDetection3D 使用交付包修改源码，
没有用 pip 上游包替换。CUDA 扩展由本机 CUDA13.2 编译，GPU 运算和完整固定
样本已实际验证。包内服务器 x86 环境仅作来源记录。

需要重建时使用 `scripts/bev/build_environment.sh`。现有构建容器不会被脚本
覆盖；重建前先检查其产物。新编译 wheel 的哈希可能因构建时间变化而变化，
必须记录新构建身份，不能静默替换锁文件中的已验证二进制。

## 实机接入剩余条件

1. 用安装尺寸或静态点云测量建立 `T_model_from_lidar`、地面高度和前向定义，
   明确虚拟模型参考系与真实设备的关系。数据集参考系不能直接当车辆原点。
2. 在选定会话中继续使用 cam1–AT128 直接标定，并匹配序列号、分辨率和frame。
   当前全环视视觉网络待验收，不作为这条前向路径的替代来源。
3. 原完整点云通道已增加可选 measured intensity，和 XYZ 一起原子保存；旧
   XYZ 文件继续支持原测距，但不会被伪造成 XYZI。需要启动更新后的订阅进程，
   采集一组当前完整输入。没有强度不能填零后宣称等价。
4. 相机原图去畸变、同 K 投影、BGR/RGB、1936×1216 resize 和1952 padding
   均需维持与固定样例一致。L 仍需要前视相机视锥几何。
5. 原始时钟域保留，当前匹配采用主机接收时间且明确不宣称硬同步；移动时需
   测量真正采集偏差及扫描影响。
6. 同一录包对比 L/CL，检查人车三维位置、尺寸、朝向及误检；之后才测持续
   实时性能和与十路 YOLO 的资源竞争。

当前不会启动车辆控制，不接入Radar、不合并双LiDAR、不修改模型范围冒充360°。
离线移植通过后，后续工作应优先完成上述实机几何和输入确认。
