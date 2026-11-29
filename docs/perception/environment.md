# 独立感知运行环境

## 接入路径与隔离边界

推理使用宿主独立 Python 3.12 venv；GUI 使用独立 `agps-perception-ui` 容器中的 Ubuntu 22.04 / ROS Humble / Python 3.10。安装不使用宿主全局 pip，不更改宿主驱动、CUDA Toolkit 或原 `agps` 容器；GUI 字体与 MVS 动态库缓存只在独立 GUI 容器内准备。

```bash
cd /home/agpc/Desktop/agps-perception-v1
source scripts/perception/env.sh
# PERCEPTION_PYTHON=/home/agpc/Desktop/agps-perception-v1/.venv-perception/bin/python
# PERCEPTION_MODEL=/home/agpc/Desktop/agps-perception-v1/data/perception/models/yolov8m.pt
```

主进程通过以上两个变量调用独立 worker，交换协议见 `docs/perception/interface-contract.md`。不要从 ROS Python 进程直接导入此 venv 的 torch，也不要把 venv 的 site-packages 加入 ROS PYTHONPATH。`run.sh` 清除 PYTHONPATH/PYTHONHOME/LD_LIBRARY_PATH/LD_PRELOAD，在代码根运行独立解释器，传递 CLI 参数，使用 `exec` 保持信号转发；不启动 GUI、不访问相机或雷达。

运行产物位于已忽略的 `.venv-perception/` 和 `data/perception/`，不提交模型、缓存或运行数据。日常安装、桌面入口和操作步骤见 [operation.md](operation.md)；本文说明环境固定方式、自检与故障排查。

## Thor 官方支持依据

核验主机：Ubuntu 24.04.5、aarch64、Python 3.12.3、NVIDIA Thor、驱动 595.78，`nvidia-smi` 显示最高 CUDA 13.2。该值是驱动能力，不意味着 Python 必须加载 CUDA 13.2 运行库。

- NVIDIA [Thor CUDA Setup](https://docs.nvidia.com/jetson/agx-thor-devkit/user-guide/latest/setup_cuda.html) 的 CUDA 13.0 deviceQuery 示例列出 Thor compute capability 11.0。
- PyTorch [v2.10.0 仓库支持矩阵](https://github.com/pytorch/pytorch/blob/v2.10.0/RELEASE.md#pytorch-cuda-support-matrix) 的 aarch64 CUDA 13.0 行包含 Blackwell 11.0；该文件表标题仍写 2.9，因此最终以安装 wheel 的 `get_arch_list()` 和实际 Conv2d、矩阵乘及 YOLO 推理验证为准。
- 官方 [cu130 wheel 索引](https://download.pytorch.org/whl/cu130/torch/) 提供 CPython 3.12、manylinux aarch64 的固定 `2.10.0+cu130` wheel。
- NVIDIA [CUDA release notes](https://docs.nvidia.com/cuda/cuda-toolkit-release-notes/index.html) 列出 CUDA 13.x 最低驱动 580，CUDA 13.2 对应 R595，驱动对旧运行库向后兼容。当前 595.78 可运行 cu130。

因此选择 venv 内 CUDA 13.0 运行库，避免 CUDA 12.x wheel 缺失 Thor 的 `sm_110` 支持。无需安装 Toolkit 或更改现有容器，也不需要 `nvcc` 执行预训练推理。

## 固定软件、模型与来源

核心依赖为 torch `2.10.0+cu130`、torchvision `0.25.0+cu130`、ultralytics `8.3.221`、lap `0.5.12`；其余直接依赖见 `requirements/perception.txt`。全部 55 个运行时包的 wheel URL、版本和 SHA-256 由 `requirements/perception-cu130.lock.txt` 固定，pip 25.3 单独由 `perception-bootstrap.txt` 固定版本与 hash。完整自检已核对全部 56 个固定包（运行时包及 pip）和本地 56/56 wheel SHA-256，见 `data/perception/logs/environment-integrity.json`。初始锁文件核验见 `data/perception/logs/lock-validation.json`，原始安装报告也保存在 logs 目录。torch/torchvision 为 BSD-3-Clause；Ultralytics 与官方模型采用 AGPL-3.0，另有 Enterprise 授权选项，见 [官方许可说明](https://www.ultralytics.com/license)。CUDA/cuDNN 运行库使用 NVIDIA 随包许可证。

默认模型为 [官方 YOLOv8m](https://docs.ultralytics.com/models/yolov8/) COCO 预训练检测模型，默认推理尺寸960、置信度0.30，支持80类；首次配置筛选 COCO ID `0,1,2,3,5,7`（人、自行车、汽车、摩托车、公交、卡车），已有运行设置优先。2026-11-01因逆光坐姿漏检，从nano升级为medium，未更改PyTorch/Ultralytics依赖或GUI环境。选型依据与边界见 [检测对照](detection-quality.md)。

- 默认权重：[assets v8.3.0 / yolov8m.pt](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8m.pt)
- 默认权重 SHA-256：`5d4a90cdc7a21786cc59cd19778e9eafff836df9e2da32524737c7ee6efe4fe5`
- 原 `yolov8n.pt` 保留在资源清单中，用于轻量回退和历史基准复现；下述旧基准仍使用nano，并非medium性能。
- Ultralytics `v8.3.221` 源码 commit：`e544db43838fd058370cad216bf82a7639f29b35`
- 官方样例 [bus.jpg](https://raw.githubusercontent.com/ultralytics/ultralytics/e544db43838fd058370cad216bf82a7639f29b35/ultralytics/assets/bus.jpg)：街景人物与公交；SHA-256 `c02019c4979c191eb739ddd944445ef408dad5679acab6fd520ef9d434bfbc63`。
- 官方样例 [zidane.jpg](https://raw.githubusercontent.com/ultralytics/ultralytics/e544db43838fd058370cad216bf82a7639f29b35/ultralytics/assets/zidane.jpg)：人物；SHA-256 `16d73869e3267a7d4ed00de8e860833bd1657c1b252e94c0c348277adc7b6edb`。

样例真实文件存于 `data/perception/examples/`，供本地验证。它们来自官方 AGPL-3.0 源码分发；仓库未单独声明照片的独立授权，不将其描述为公有领域图片。精确 URL、大小与校验和也保存在受版本控制的 `scripts/perception/assets.json`。下载器先校验，下载至临时文件并核对固定 SHA-256 后原子替换；不会加载不匹配的权重。

## 安装、离线验证和启动

```bash
# 仅在独立 venv 内安装；公网下载，完整依赖带 hash。
bash scripts/perception/install.sh
source scripts/perception/env.sh

# 离线校验本地权重和官方图片。
"$PERCEPTION_PYTHON" scripts/perception/download_assets.py --verify-only

# 真实离线推理及性能测试；分别起 CUDA 和 CPU 子进程。
"$PERCEPTION_PYTHON" scripts/perception/benchmark.py

# 查看推理 CLI 参数。
bash scripts/perception/run.sh --help

# 实际模块图片推理（默认输出一个新的 data/perception/offline 子目录）。
bash scripts/perception/run.sh image data/perception/examples/bus.jpg --device 0
# 显式 CPU fallback。
bash scripts/perception/run.sh image data/perception/examples/bus.jpg --device cpu

# 后台 worker 由主进程管理生命周期；这里以前台方式示范，Ctrl-C 停止。
bash scripts/perception/run.sh worker --device 0 --runtime-dir data/perception/runtime
# CPU fallback: 将上行 --device 0 改为 --device cpu。
```

基准脚本预先加载 BGR 图片，FP32、imgsz=640、batch=1、confidence=0.25，默认预热 5 次再计时 20 次，CPU 4 线程。计时覆盖 Python predict 调用与 GPU synchronize，不含图片读取、模型加载和标注写盘；另记首次 predict 时间、内部各阶段耗时与 P95。输出 `data/perception/benchmarks/benchmark.json`、各设备 JSON 及标注图片。报告中的 FPS 是串行离线图片吞吐，不等于十相机实时性能。

基准脚本在导入推理库前启用 Python audit hook，禁止 DNS 及 IPv4/IPv6 socket 连接/发送，权重和图片仅从磁盘读取；这是 Python 网络调用阻断，不是操作系统网络命名空间隔离。环境设置 `YOLO_OFFLINE=true`、`YOLO_AUTOINSTALL=false`、`MPLBACKEND=Agg`，Ultralytics/Matplotlib 缓存写入 data。此处不生成 TensorRT engine，也不会触发训练。

## 宿主 worker 生命周期与容器 GUI

```bash
# 默认自动做 CUDA Conv2d/matmul/NMS 探测，失败明确记录原因并选择 CPU。
bash scripts/perception/start.sh start
bash scripts/perception/start.sh status
bash scripts/perception/start.sh stop

# 已运行时切换设备：先停止，再启动；start 不会修改一个正在运行的 worker。
bash scripts/perception/start.sh stop
bash scripts/perception/start.sh start --device cpu

# 可显式指定；这两个路径都是宿主路径。
bash scripts/perception/start.sh start --device cpu \
  --runtime-dir /home/agpc/Desktop/agps-perception-v1/data/perception/runtime \
  --config /home/agpc/Desktop/agps-perception-v1/calibration_system/perception/configs/default.json
```

可用环境变量 `PERCEPTION_RUNTIME`、`PERCEPTION_CONFIG`、`PERCEPTION_DEVICE` 覆盖默认值。`--model` 优先于配置文件 model，配置 model 优先于 `PERCEPTION_MODEL`；device 默认 auto（可由环境变量/CLI 覆盖），max-age 未显式指定时尊重配置，默认配置为 5 秒。

`start` 仅在配置一致时幂等。管理器合并默认配置、指定 JSON、CLI 覆盖，并保存实际启动配置快照 `.host-worker-config-<id>.json`；worker 读取该快照，避免源 JSON 在启动期间被改写。PID 记录另存配置来源、语义摘要、完整有效配置、模型内容 SHA-256、解释器和影响设备的环境变量。同路径 JSON 原地修改、换配置路径、模型内容/路径变化、device/max-age/fusion 参数变化，重复 start 均返回 JSON `configuration_mismatch`、`needs_restart=true` 与字段差异，退出码 **4**；不会沿用旧参数却报告启动成功，也不会自动重启。旧记录缺少启动摘要时返回 `configuration_unverified`（同为 4），不猜测已加载配置。操作者需要显式 stop 后再 start；新启动会写入完整摘要。

`status` 返回 running、managed、configuration_recorded、health 与 heartbeat_age_s；未运行退出码 **3**，发现未知 worker 持锁退出码 **4**。`stop` 校验 PID、启动时间、完整命令行、工作目录、UID 和新记录的 boot ID，再通过 pidfd 发送 SIGTERM，最多等待 20 秒，不发送 SIGKILL。未知进程或伪造/失效 PID 记录不授予停止权限；未知 worker 持锁时 start/stop 都明确拒绝。PID 元信息、控制锁和日志仍是 `.host-worker.json`、`.host-control.lock`、`host-worker.log`。心跳表明 worker 已启动；后端仍为懒加载，不能仅凭心跳判定已推理成功。

fusion 配置既可写入 JSON，也可传给管理器：

```bash
bash scripts/perception/start.sh start --config /host/perception.json \
  --fusion --calibration-session '/host/session with spaces' \
  --lidar-runtime-dir /host/new-runtime/clouds
# --no-fusion 可显式覆盖 JSON 的 fusion_enabled=true。
```

这些参数通过实际配置快照及 CLI 传到视觉 worker；路径按宿主解析，管理器不修改标定会话内容。已有 worker 需要上述不同参数时，先显式 stop，再执行 start。auto 对已运行 worker 复用其既定设备做一致性比较，不在重复 start 时额外探测 GPU；需要重新自动选设备也应先 stop。

`start.sh` 在执行独立 Python **之前** 清除 PYTHONPATH/PYTHONHOME/LD_LIBRARY_PATH/LD_PRELOAD；管理器另从 worker 子进程环境移除 ROS_/AMENT_/COLCON_ 前缀和 CMAKE_PREFIX_PATH，并设置独立 PATH 与 `PYTHONNOUSERSITE=1`。不 source ROS，不导入系统 ROS 包。显式 `--device 0` 会尊重调用者选择，不静默改为 CPU。

GUI 容器 `agps-perception-ui` 由 `scripts/launch_perception_gui.sh` 创建和启动，其代码根为 `/workspace`，原标定 data 只读挂 `/calibration-data:ro`。worker 在宿主新工作区运行；双方仅共享**新工作区** `data/perception/runtime`，不会写入原标定数据。不要在 Python 3.10 GUI 容器内执行宿主 Python 3.12 venv 或启动脚本。

统一入口 `bash scripts/start_perception.sh gui` 先检查或启动宿主 worker，再启动 GUI。实时 PID、设备、健康状态和配置记录以 `bash scripts/perception/start.sh status` 为准，不依赖文档中的运行快照。

跨挂载路径必须满足：

1. 请求 `image_path` 使用相对于 runtime 根的路径，例如 `cam1/frame-xxxx.png`；容器绝对路径 `/workspace/...` 在宿主不可用。生产者与消费者均使用此约定。请求/结果分别位于 `requests/camN.json` 与 `results/camN.json`，帧文件位于 `camN/`，具体格式以交换协议为准。不要通过创建宿主 `/workspace` 软链接规避协议问题。
2. 两边使用相同数字 UID/GID 或等效权限。交换模块 `mkstemp` 原子写出的文件默认 0600；容器若以 root 写帧，普通宿主用户可能无法读取。launcher 使用宿主用户的数字 UID/GID 启动 GUI（本机验证 UID 2001），并仅恢复该用户已拥有的 video/render 设备组，详见下文 NvRm 诊断。
3. 使用本机 POSIX 文件系统共享目录；双方 `time.monotonic()` 应使用同一宿主时钟域，不要另设容器 time namespace 偏移。

## 实测状态

2026-11-01 本机实测完成。torch `2.10.0+cu130`、torchvision `0.25.0+cu130`、Ultralytics `8.3.221` 均已真实安装，venv 禁用系统 site-packages。Thor 计算能力 `[11, 0]`，wheel 架构列表为 `sm_80 sm_90 sm_100 sm_110 sm_120 compute_120`；CUDA Conv2d、矩阵乘、NMS 与实际 YOLO 检测通过。GPU 与 CPU 均可运行，无需 CPU 替代 GPU。

离线基准（5 次预热＋20 次计时，FP32，最长边 640、rect padding，batch=1，CPU 4 线程）：

| 官方图片 | 设备 | 平均墙钟 ms | P95 ms | 串行 FPS | 人车检测 |
| --- | --- | ---: | ---: | ---: | --- |
| bus.jpg | Thor CUDA | 7.53 | 8.70 | 132.76 | 4 人＋1 公交 |
| bus.jpg | CPU | 77.01 | 77.70 | 12.98 | 4 人＋1 公交 |
| zidane.jpg | Thor CUDA | 5.48 | 6.21 | 182.62 | 2 人 |
| zidane.jpg | CPU | 65.56 | 66.70 | 15.25 | 2 人 |

原始逐次计时、SHA-256、设备信息、检测框与阶段耗时：`data/perception/benchmarks/benchmark.json`。标注图片在同目录。测试期间没有启动 GUI、相机采集或雷达采集，也没有调整功耗/频率配置；数字仅代表当前机器当时的单张离线表现。

真实应用接口验证：

- image CLI：`data/perception/cli-cpu/` 与 `data/perception/cli-cuda/` 均产生原图、中文标注 PNG 和合法 result.json；每张返回 4 人＋1 公交＋1 停止标志。首次调用含模型加载，CPU 1194.70 ms、GPU 1766.87 ms，不与预热基准混用。
- worker CPU：`data/perception/worker-smoke/cpu-c17c8321/smoke-report.json`；GPU：`data/perception/worker-smoke/0-5bfd08cb/smoke-report.json`。使用真实 `LatestFrameExchange.publish()` 写请求，读取与 request_id/generation 等字段匹配的结果，实际检测人物与公交。首次 worker 请求分别为 1351.49 / 1954.60 ms，包含懒加载；均低于 5 秒时效。
- 已验证相对 runtime 图片路径、requests/results 布局、health.json、幂等 start、status、SIGTERM stop。测试故意设置无效 PYTHONHOME 和 ROS PYTHONPATH，检查 worker 环境已清除它们。所有测试 worker 已停止，测试不使用默认共享 runtime。
- image/worker 的 `distance_m`、`position_m`、`lidar_id` 均为 null，没有生成假测距。
- `CUDA_VISIBLE_DEVICES=''` 的独立探测明确返回 CPU 与 `torch.cuda.is_available() is False` 原因；结果在 `data/perception/logs/cpu-fallback-probe.json`。

复跑 worker 验证：`source scripts/perception/env.sh` 后执行 `"$PERCEPTION_PYTHON" scripts/perception/smoke_worker.py --device cpu` 或 `--device 0`。每次生成新的测试 runtime 并自动停止，不覆盖 GUI runtime。

### 已知上游 wheel 元数据告警

原始 `pip check` 返回 1，唯一输出为 `nvidia-cusparselt-cu13 0.8.0 is not supported on this platform`。官方 aarch64 wheel 内的 WHEEL 文件写的是非标准 `Tag: py3-none-manylinux2014_sbsa`。其实际下载 SHA-256 `400c6ed1cf6780fc6efedd64ec9f1345871767e6a1a0a552a1ea0578117ea77c` 与 [官方 PyPI 0.8.0 元数据](https://pypi.org/pypi/nvidia-cusparselt-cu13/0.8.0/json) 一致；没有修改/重打包上游 wheel 或已安装元数据。该告警不是本次 YOLO CUDA 失败，真实 GPU 推理已通过；不据此宣称所有 cuSPARSELt 运算均经过验证。

安装器使用 `check_environment.py` 保留原始退出码和告警，只在 aarch64、版本 0.8.0、确切 sbsa tag、且输出只有这一行时将它列为已知上游例外；任何其他依赖检查错误仍失败。完整结果在 `data/perception/logs/environment-check.json`。因此不把此次环境描述为“原始 pip check 完全通过”。

CPU fallback 始终使用同一个独立 venv 与权重，明确指定 `--device cpu` 运行基准；应用配置 `device: "cpu"`。CUDA 子进程失败时会把完整错误写入报告，父进程另起 CPU 子进程，不复用可能处于错误状态的 CUDA 上下文。基准 `auto` 总是测试两者，并记录 `selected_device`；它不自动更改应用配置。

## 完整自检与独立部署复现

```bash
source scripts/perception/env.sh
# 版本、依赖关系、导入来源、安装文件 RECORD hash、模型与样例、完整 wheel 集。
"$PERCEPTION_PYTHON" scripts/perception/check_environment.py --assets \
  --wheelhouse data/perception/wheels --output data/perception/logs/environment-integrity.json
# --quick 只跳过安装文件 RECORD hash，保留版本/依赖/导入检查。

# 补齐固定 wheel；联网只下载缺失项，按锁文件校验后原子落盘。
"$PERCEPTION_PYTHON" scripts/perception/prepare_wheels.py
# 只读复核本地全集，不联网：
"$PERCEPTION_PYTHON" scripts/perception/prepare_wheels.py --offline

# 真正新建第二个 venv，完全从本地 wheel 安装，不覆盖运行中的 .venv-perception。
"$PERCEPTION_PYTHON" scripts/perception/reproduce_environment.py
# 真实进程生命周期、配置/fusion 传递回归；不使用 GUI 的 runtime。
"$PERCEPTION_PYTHON" scripts/perception/test_lifecycle.py
```

2026-11-01 完整自检通过：56 个固定包（55 个运行时包＋pip）、21,453 个已安装文件、5,196,963,756 字节按 RECORD 验证，10 个关键模块从独立 venv 导入；模型/样例与 **56/56 wheel SHA-256** 通过。编译生成的 pyc、RECORD 本身等无 hash 条目单独计数，不虚称已对其做 wheel 文件哈希验证。原始 pip check 的 cuSPARSELt 已知例外仍原样报告。

完整复现证据：`data/perception/deployment-check/87e1b7c810/report.json`。新环境位于该目录的 `.venv/`，保留供审阅；未替换生产 worker 的解释器。bootstrap/runtime 安装均使用本地 file URL、`--no-index --no-cache-dir --require-hashes`，代理指向不可用地址；安装报告记录实际 wheel。完整自检、真实 CPU/GPU 图片推理、真实 CPU worker 请求/结果/启停全部通过。反例检查只在标记为一次性测试环境的新 venv 内暂改文件并恢复：版本偏移、lap 文件内容损坏、外部 PYTHONPATH 均被正确拒绝。对应 `negative-checks.json` 保留错误与恢复结果。这验证的是当前 Ubuntu/驱动上的全新 Python 环境，不是重装宿主操作系统。

生命周期回归 `data/perception/lifecycle-check/ff4e803b43/` 四组实进程用例通过，涵盖同配置重复启动、不同文件/参数拒绝、同路径 JSON 修改、模型字节修改、无摘要旧记录、未知 worker/伪造命令行记录不发送信号、明确 stop 后新配置启动。fusion 的 CLI/JSON 两种输入以及含空格的宿主路径均验证实际 worker health 和真实图像返回；测试故意不提供有效标定，确认保留人车框、fusion_error 可见、测距 null。该测试不替代融合算法的有效点云精度测试。

## GUI 容器依赖、字体和派生镜像

GUI 使用 **容器内 Python 3.10 / PyQt5 5.15.6 / Qt 5.15.3**，不是宿主推理 venv。完整基础包版本在 `scripts/perception/gui-dependencies.json`；base image 已含 python3-pyqt5、python3-opencv、python3-numpy、python3-scipy、python3-pil、Qt/XCB/GL 库及 fontconfig。只增加 `requirements/perception-gui-apt.txt` 所列的 `fonts-noto-cjk=1:20220127+repack1-1`，不会安装或升级容器的 torch、ROS 或其他 Python 包。

字体来源为 Ubuntu 官方 [固定 .deb](https://ports.ubuntu.com/ubuntu-ports/pool/main/f/fonts-noto-cjk/fonts-noto-cjk_20220127+repack1-1_all.deb)，SHA-256 为 `e804b3474a79bd70d5f03f590e2d06dbc5ce17f48be7cfaf6c48086471edd5be`，已真实下载并校验。字体上游为 [Noto CJK](https://github.com/notofonts/noto-cjk)，许可见安装包 `/usr/share/doc/fonts-noto-cjk/copyright`（SIL OFL 1.1）。

```bash
# 默认也是 --check：检查已存在、已运行且挂载本工作区的专用 GUI 容器。
bash scripts/perception/prepare_gui.sh --check
# 只在缺失/版本不符时装入固定字体包；同时配置只读挂载的 MVS 库目录并刷新本容器动态库缓存。
# 如检测到 apt/dpkg 正在运行，返回 4，等待现有安装结束后重试，不抢占锁。
bash scripts/perception/prepare_gui.sh --install
# 构建新镜像；不创建/启动/替换容器，不启动工作台。
bash scripts/perception/prepare_gui.sh --build
```

脚本默认容器 `agps-perception-ui`，拒绝操作原 `agps`，且核对 `/workspace` 必须对应本工作区。`--check` 不改系统包，只在 `data/perception/gui/` 写检查 JSON 和字体探针 PNG。检查实际模块导入、精确 dpkg 版本、fontconfig 命中和 [Qt QRawFont 字形索引](https://doc.qt.io/archives/qt-5.15/qrawfont.html)：`Noto Sans CJK SC` 必须注册，测试中文的 glyph ID 不得为 0。使用 offscreen/software QGuiApplication＋QImage，不创建工作台窗口，不连接相机/雷达，不接入 DISPLAY。不是只检查包名存在。

本机新容器检查通过，`data/perception/gui/check.json` 显示匹配 Noto Sans CJK SC、missing_glyphs=[]；`font-probe.png` 已人工查看，无方框。故意指定不存在的字体家族时检查失败，见 `negative-font-check.json`。若安装字体后已有 GUI 进程仍显示方框，关闭并重新启动 GUI，使其重新加载字体缓存。

`scripts/perception/Dockerfile.gui` 的输入固定为 base image digest `agps@sha256:55e9f65bae57019f159f1a2487620f0e11df136dc072bccbf5b7bdabbea0f932` 和上述字体包。构建器先校验本地 base tag 的 image ID/digest，再把本地 tag 传给 Docker，避免对本地 agps 镜像进行不必要的公共 registry 查询；只发送约 61 MB 最小构建上下文，build RUN 禁用网络，安装后必须通过同一字体检查。没有修改原 base image。

已成功构建 `agps-perception-ui:perception-env-v1`，image ID `sha256:af97389dc92285aa836266000030eaaa860dc357a450b909188aeab2d6add40e`；构建证据为 `data/perception/gui/build-report.json`。镜像内保留 `/opt/perception-gui/environment-check.json` 与 `font-probe.png`。这里保证固定依赖输入与检查可重复，不承诺构建时间/字体缓存等生成内容使 OCI image ID 跨重建逐字节一致。

**启动时的环境准备**：`scripts/launch_perception_gui.sh` 在容器运行且挂载完成后执行 `prepare_gui.sh --check`，失败则执行 `--install`；安装命令包含同样的检查，失败会中止启动。准备脚本通过 `docker exec --user 0` 仅在独立容器内安装字体、更新 MVS 动态库缓存，随后 GUI 仍以宿主 UID/GID 运行，无需以 root 启动整个 launcher。基于原 base 重建容器时必须重新执行准备；派生镜像可预装上述依赖，但挂载 SDK 后仍需检查。


## GUI NvRm 权限与进程组

2026-11-01 的 `gui-launch.log` 出现 `NvRmMemInitNvmap failed: error Permission denied` 和 `NvRmGpuLibOpen failed`。只读检查确认：`agps-perception-ui` 的 NVIDIA runtime 已映射 `/dev/nvmap`（root:44，0440）和 `/dev/dri/renderD*`（root:993，0660）；`Privileged=false`、`CapAdd=null`。宿主用户 UID/GID=2001，已有 video=44、render=993；原 `docker exec --user 2001:2001` 产生的 GUI 子进程却只有组 2001。故障是进程丢失 supplementary groups，并非缺少设备映射。

`scripts/perception/exec_gui_user.sh` 固定操作专用 `agps-perception-ui`，先验证 `/workspace` 对应当前 worktree，拒绝宿主 root；从宿主 getent 读取 video/render 的数字 GID，且必须同时属于调用者现有 `id -G`。不传入其他宿主组，不修改容器 passwd/group 或设备权限。容器内短暂以 UID 0 执行基础镜像已有的 `/usr/bin/setpriv`（util-linux），设置这些组后立即降到调用者 UID/GID，清空 inheritable/ambient/bounding capabilities 并设置 `--no-new-privs`；ROS setup、Python 和 GUI 都在降权后执行。`launch_perception_gui.sh` 通过此公共入口启动，正在运行的容器无需重启。

同一容器的基线与修复探针记录在 `data/perception/verification/launcher-permissions/`：

- `baseline-gl.json` / `.stderr`：UID 2001、groups=[2001]，读取 nvmap 被拒绝并复现 NvRm 报错。基线仍能创建 OpenGL context，因此这些日志本身不能证明整个 GPU 渲染完全不可用。
- `fixed-gl.json` / `.stderr`：UID/GID 2001、groups=[44,993]，nvmap 可读，NVIDIA Thor/PCIe OpenGL 4.6 context 成功，无 NvRm/Permission denied；五类 Cap 字段全 0，NoNewPrivs=1。
- `pointcloud-gl.log`：通过相同降权入口在真实 xcb 桌面运行已有 `tests/gui/test_pointcloud_gl.py`，2 项通过，验证 GPU 点云 framebuffer、点大小、旋转及窗口尺寸变化。只创建临时测试视图，不枚举或连接相机/雷达。
- `launcher-help.log`：实际 `launch_perception_gui.sh --help` 全链路成功，验证依赖检查、会话路径、降权与 GUI 参数转发，未启动第二个采集 GUI。

复核命令（已存在专用运行容器及 launcher 写入的 Xauthority 时）：

```bash
bash scripts/perception/exec_gui_user.sh id
bash scripts/perception/exec_gui_user.sh env QT_QPA_PLATFORM=xcb \
  python3 -m pytest tests/gui/test_pointcloud_gl.py -q -p no:cacheprovider
```

本修复没有新增 privileged、capability、设备映射、网络配置或宿主组成员资格；既有 GUI/worker 保持运行，旧 `agps` 容器不变。当前 GUI 进程不会自动获得新组，下次正常启动时生效；不自动终止或重启用户会话。

## 真机相机无帧：实际原因与已验证修复

故障记录（2026-11-01）：未配置 MVS 库路径的 `agps-perception-ui` 非 privileged 容器在十路测试中出现 frames=0/read_errors 持续增长。对 cam1 `DB2189859` 做短 snapshot 后确认：**SDK 已取得原始帧，RGB8 像素转换返回 `0x8000000c`**。SDK 官方本地头文件 `/opt/MVS/include/MvErrorDefine.h` 和 `Samples/aarch64/Python/MvImport/MvErrorDefine_const.py` 定义该值为 `MV_E_LOAD_LIBRARY`。这里的 read_errors 也统计转换异常，不能直接当作网络收包失败。

只读对比发现旧容器已有 `/etc/ld.so.conf.d/zz-mvs.conf` 指向 `/opt/MVS/lib/aarch64`，新容器没有此搜索路径；三方依赖 `ldd libFormatConversion.so` 没有缺项，问题是按库名延迟 dlopen 时找不到 MVS 库。SDK 入口在 Python 启动后改写 `os.environ['LD_LIBRARY_PATH']` 并不足以证明运行时加载器使用该路径。

受控短试：仅对新容器 snapshot 进程预设 `LD_LIBRARY_PATH=/opt/MVS/lib/aarch64`，立即取得 1920×1200 完整图、lost_packets=0。随后通过 `prepare_gui.sh --install` 在**新容器内部**写入 `/etc/ld.so.conf.d/zz-perception-mvs.conf` 并执行 `ldconfig -X`（只更新缓存，不尝试修改只读 SDK 的符号链接）；不再额外设置 LD_LIBRARY_PATH 的默认 snapshot 同样成功。两次均为单帧短试，脚本 finally 关闭采集和设备。完整证据为 `data/perception/camera-diagnostics/diagnosis.json`、baseline.log、library-path.log、repaired-default.log 及 PNG/JSON。

`prepare_gui.sh --check` 使用 `--require-mvs`：在全新子进程按库名加载 `libMvCameraControl.so`、`libMVGigEVisionSDK.so`、`libFormatConversion.so` 并记录 SDK 版本，**不 Initialize/枚举/打开相机**。未配置库路径时检查失败，修复后通过。`--install` 在新容器以 root 准备字体和 SDK 缓存；遇到正在运行的 apt/dpkg 明确退出，不强占锁。它不安装内核模块、修改网卡/IP、提高权限或改 Docker HostConfig。

派生 GUI 镜像包含进程启动时的 `LD_LIBRARY_PATH=/opt/MVS/lib/aarch64` 以及 MVS ld.so 配置，便于 `/opt/MVS:ro` 挂载后直接使用。SDK 本体仍由宿主只读挂载，没有打包进镜像；镜像构建时没有 SDK，故构建只验证 GUI/字体，SDK 校验必须在运行容器挂载后执行。

**capability 建议：本次故障不需要新增 capability 或 privileged。** 宿主虽然加载了 gevfilter，旧容器可见 `/dev/NeuGEVFilter`、新容器不可见，但修复转换库搜索路径后，保持新容器原来的权限和设备映射即能收图。无需为此错误添加 `--privileged`/NET_ADMIN。修复后的 UID 2001 十路真实取流已完成 90 秒验证，每路约 25 FPS，无丢包及 read_errors；证据见 `data/perception/verification/live-ten-fixed/report.json`。后续真实运行记录见 `data/perception/verification/live-final/report.json`。采集帧率与检测端到端帧率必须分别评估；现场暗光结果不代表正常照明下的人车检测精度。

单帧复核证据：`data/perception/camera-diagnostics/recheck-20261101-012425.json`。默认 snapshot 约 0.98 秒取得 cam1 首帧 1920×1200、lost_packets=0，随后关闭设备；前后 Docker HostConfig 一致，`Privileged=false`、`CapAdd=null`。该记录验证无额外权限的单帧取流，十路吞吐以并发测试报告为准。

本次枚举实际为 **12 台物理相机**，cam1 通过完整序列号选择，未依据枚举顺序。样例偏暗（P99=2）属于画面/曝光条件，不能与“无原始帧/转换失败”混淆；未为此调整曝光、分辨率或 IP。SDK 的 `XOpenDisplay Fail` 在成功的无窗口 snapshot 中也出现，不是此次无帧故障的根因。原 `agps` 仅做只读比较，未改动配置或依赖。

### cam1 几何节点只读证据

`scripts/perception/query_camera_nodes.py` 已在新容器对序列号 `DB2189859` 实测，结果保存在 `data/perception/camera-diagnostics/cam1-geometry-nodes.json`。没有调用 Set 接口或启动采集；整个 SDK 初始化、枚举、打开、查询和关闭流程耗时 0.355 秒，CloseDevice/DestroyHandle/Finalize 均返回 0。

| 节点 | 实际读取类型 | 测试时读取值 | 成功接口返回码 |
| --- | --- | --- | --- |
| ReverseX / ReverseY | bool | false / false | 0x00000000 |
| BinningHorizontal / BinningVertical | enum | 1 / 1 | 0x00000000 |
| DecimationHorizontal / DecimationVertical | enum | 1 / 1 | 0x00000000 |
| Width / Height | int | 1920 / 1200 | 0x00000000 |
| OffsetX / OffsetY | int | 0 / 0 | 0x00000000 |

四个 Binning/Decimation 节点的 enum 支持值均为 `[1, 2, 4]`；`MV_XML_GetNodeInterfaceType` 成功返回类型 9。它们使用 `MV_CC_GetIntValueEx` 时却全部返回 `0x80000109`（MV_E_GC_NODE_NOT_FOUND）。因此 metadata 不能把 int 读取失败等同于节点不存在，应查询节点类型或继续尝试 enum；失败值保留未知，不能默认填 1 或 false。本证据仅覆盖此型号此台设备当时的配置。
