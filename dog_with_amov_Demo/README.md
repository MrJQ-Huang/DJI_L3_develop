# 绝影 X30 机器狗 + AMOV P450 无人机 空地协同激光雷达感知系统 (`dog_with_amov`)

本目录实现了以**云深处绝影 X30 机载感知主机（`192.168.1.106`）作为联合感知主电脑**、**AMOV P450 无人机（Jetson Orin NX）无线接入机器狗 5G 热点**的实时三维点云配准、双端位姿/运动轨迹可视化与三维行人目标级融合系统。

## Windows 网页控制台

Windows 10/11 地面站只需 Python 3.8+、NumPy、LZ4 和支持 WebGL 2 的 Edge / Chrome。实机连接还要启用 Windows 可选功能中的 OpenSSH 客户端。Three.js r164、OrbitControls、STLLoader 和 8 个 STL 已随仓库打包。网页只向本地服务取资源，无需安装 ROS。

### 首次联网准备

在 PowerShell 中执行以下命令。已有仓库可在该仓库中执行 `git switch dog_with_amov` 和 `git pull --ff-only origin dog_with_amov`，然后进入 `dog_with_amov_Demo`。

```powershell
git clone --branch dog_with_amov --single-branch https://github.com/MrJQ-Huang/DJI_L3_develop.git
cd DJI_L3_develop\dog_with_amov_Demo
python -m pip install -r requirements-win.txt
.\start_web_console.bat
```

也可以双击 `start_web_console.bat`。脚本检查 Python 和依赖，仅在缺包时运行 pip，随后启动服务并打开 [本地控制台](http://127.0.0.1:8080)。外场断网前请先装好依赖。若需转移到同架构、同 Python 版本的离线 Windows，在联网 Windows 执行 `python -m pip download -r requirements-win.txt -d wheels`，拷贝后运行 `python -m pip install --no-index --find-links wheels -r requirements-win.txt`。

### 连接和使用

1. 有线连接 X30 内网，使用同网段未占用的 IPv4 地址，或连接热点 `X30021369_5G`。确认本机到 `192.168.1.106` 走正确的网卡，P450 也需接入狗端网络。可用 `Test-NetConnection 192.168.1.106 -Port 22` 检查。
2. 默认 `--mode auto` 在 TCP 22 不可达时进入仿真。仿真设备遥测、行人、飞行和录制计数均为模拟数据，不写狗端 SSD。仅体验界面时用 `python -m web_console.server --mode demo`，避免自动连接。实机开机后点击“连接实机”。SSH 可达但认证失败时界面会提示错误。
3. 实机首次使用前请在可信网络核对主机身份，可先用 `ssh ysc@192.168.1.106` 确认指纹。控制台使用 OpenSSH 的 accept-new 策略，自动信任新主机，拒绝已知密钥变更。点击“配置免密 SSH”，输入 IP、用户和密码，或执行 `python scripts/setup_x30_ssh.py`。程序使用 `ssh-keygen` 创建专用无口令密钥 `~/.ssh/id_ed25519_x30`，保留已有密钥，向远端追加公钥并做免密校验。密码通过本机 WebSocket 和一次性 SSH_ASKPASS 子进程环境传递。Windows 配对需要允许 PowerShell Add-Type，已有免密配置可跳过配对。请保护好本机私钥。
4. 每次实机连接会先在 `/home/ysc/dog_with_amov_bridge/` 原子校验并同步全套狗端核心模块（`remote/*.py`、`dog_perception/*.py`、`air_ground_core/*.py`），自动清理残留旧会话后拉起联合感知进程。网页右栏提供 **“同步狗端”** 与 **“同步机载”**（经狗端跳板原子更新无人机 `/home/amov/MrJQ_develop/p450_perception/` 核心模块），也可在命令行运行 `python scripts/sync_onboard.py --target all --run-uav-tests` 一键完成双端同步与机载单元测试验收。
5. **单次配准锚定保持与分离共图（Anchor-and-Hold）**：同场完成首次全局配准（`LOCKED`）或“同向快锁”后，变换矩阵自动持久锚定。当机器狗与无人机向不同区域机动分离（零视场重叠）或遇到无线瞬时抖动时，系统自动切入 **`ANCHORED · 分离保持`** 状态，依托机载 `FAST-LIO` 与狗端 SLAM 独立低漂移里程计持续输出无人机点云与位姿（绝不闪烁清零），并在 `SharedExplorationMap`（`0.28 m` 体素）中实时拼合双机各自探索过的三维共享地图；双机重逢进入高可观重叠区时自动执行带防跳变护栏的机会式回环精修。右栏支持随时勾选 **“冻结当前锚定”**、**“分离累积共图”** 或点击 **“清空共图”**。`AGW1` 下行支持自适应坐标量化比例尺（`±64 m` 内 `2 mm` 精度，超远距分离自动扩展至 `±320 m` 无截断）。
6. **双端同步无损数据采集与自定义目录拉取**：网页右栏 **“双端同步采集”** 面板采用两阶段同步启动屏障（X30 预备落盘 → 无线握手触发 P450 开启录制 → 收到机载确认后毫秒级同步开闸），确保双机在同一 `session_id` 下严格同步采集并直接写入各自机载 NVMe SSD（采集期间零额外无线带宽占用，且保留 15 GiB 剩余空间安全保护）。采集完成后，可在面板点击 **“刷新”** 选择会话，点击 **“选择目录…”**（或手动输入任意本地保存路径，默认 `./datasets`）一键拉取双端数据并可选自动解包为标准 `float32 .bin` 点云。
7. 浏览器关闭后后台继续运行。切换仿真可断开实机，终端 Ctrl+C 停止服务。默认仅回环访问。显式使用 `--host 0.0.0.0` 时远程浏览器仅允许观察，HTTP 无加密或登录验证，请仅在受信任局域网使用。本机管理请打开 127.0.0.1 地址。

### Linux 启动与开发检查

```bash
./scripts/start_web_console.sh --mode auto --port 8080
# 或在装有依赖的虚拟环境中
python3 -m web_console.server --mode demo --port 18080
# 另一个终端，在装有 pytest 的开发环境中
python3 -m pytest -q tests/test_web_console.py
```

后端入口还支持 `--mode ssh --x30-host 192.168.1.106`。协议与数据流见 [WEB_CONSOLE_PLAN.md](WEB_CONSOLE_PLAN.md)。浏览器统计的是 AGW1 下行速率，TCP 22 探测耗时、浏览器心跳和机载 P45E RTT 分开显示。

## 1. 系统拓扑与网络架构

| 节点 | 角色 | 网络接口与固定 IP | 运行模块 |
| --- | --- | --- | --- |
| **JueYing X30 主控** (`x30-perception`) | **空地联合感知主电脑** + 狗端激光感知 | 内网/热点局域网 `192.168.1.106/24`（热点 `X30021369_5G`） | 原生 `localization_rosnode` + OpenVINO INT8 `PointPillars/CenterPoint` + `x30_joint_perception.py` |
| **AMOV P450 无人机** (`tegra-ubuntu`) | 空中激光雷达+视觉感知节点 | 无线 `wlP1p1s0`: `192.168.1.50/24`（连狗 `X30021369_5G`）<br>有线 `enP8p1s0`: `192.168.1.11/24`（接机载 MID-360S `.100`） | `uav_onboard/p450_perception/aircraft.sh`（`FAST-LIO` + TensorRT `CenterPoint` + `YOLO11s` + `P45E v2.1`） |
| **地面调试电脑** (ROS 2 Humble) | RViz2 联合点云/位姿/轨迹监控端 | 有线或无线 `192.168.1.123/24` (`192.168.1.124/24`) | `scripts/x30_joint_ros2_bridge.py` + `rviz2` |

> **同网段双网卡路由隔离说明**：AMOV 有线口（接 `192.168.1.100` MID-360S 雷达）与机器狗 Wi-Fi 热点同处 `192.168.1.0/24`。AMOV 通过 NetworkManager `/32` 主机路由将 `192.168.1.100/32` 锁定在 `enP8p1s0`，将 `192.168.1.106/32` 锁定在 `wlP1p1s0`（配置名 `x30-dog-wifi`），实现机载雷达采集与空地 Wi-Fi 传输零冲突并发（实测无线 RTT `~1.0–1.8 ms`）。

## 2. 目录结构

- `dog_perception/`：狗端 3D 行人检测推理（OpenVINO INT8 `PointPillars` / `CenterPoint`、地面归一化、3D 卡尔曼跟踪）与 `X30E` 转置 LZ4 二进制流协议（支持单端 `CH_CLOUD` 与空地同步帧 `CH_JOINT`）。
- `air_ground_core/`：部署在狗端 Python 3.8 主机上的空地协同核心库（适配 X30 360° 全向激光雷达点云配准 `registration.py`、跨平台目标级融合 `object_fusion.py`、`P45E v2.1` 客户端 `uav_client.py`）。
- `remote/`：部署到狗端 `/home/ysc/dog_with_amov_bridge/` 的机载服务：
  - `x30_joint_perception.py`：**狗端空地联合感知主控**（采集狗端 `/lidar_points` + 无线拉取 AMOV `192.168.1.50` `P45E v2.1` 流 + 全局点云配准 + 行人目标融合 + 双端三维姿态与轨迹跟踪）。
  - `x30_onboard_perception.py`：狗端单机 3D 行人感知与数据采集节点。
- `scripts/`：
  - `start_joint_rviz2.sh`：**一键启动空地联合点云 + 双端三维位姿 + 运动轨迹 RViz2 可视化**。
  - `x30_joint_ros2_bridge.py`：地面端 ROS 2 Humble 桥接节点（发布联合点云、双端 `PoseStamped`、持久化 `Path` 运动轨迹、3D 机器狗/四旋翼姿态模型与融合目标框）。
  - `start_x30_rviz2.sh` / `x30_ros2_bridge.py`：狗端单机感知 RViz2 启动脚本。
  - `export_onboard_models.py`：导出狗端 OpenVINO INT8/FP32 ONNX 模型（输出至 `models/`）。
  - `connect_x30_wifi.sh`：地面端无线切换至 `X30021369_5G` 热点辅助脚本。
- `configs/x30_amov_joint.rviz`：空地联合点云、双端 3D 机体位姿坐标轴与运动轨迹 RViz2 配置文件。
- `OUTDOOR_REGISTRATION_PLAN.md`：已采纳的室外 `20~30 cm` 近距启动三级级联配准方案设计文档。
- `DEVELOPMENT_PLAN.md`：总体开发方案说明。

## 3. 快速启动

### 3.1 一键启动狗端 + AMOV 联合点云、位姿与轨迹 RViz2

```bash
./scripts/start_joint_rviz2.sh
```

启动后 RViz2（`Fixed Frame: map`）将实时绘制：
- **青蓝色点云** (`/x30/lidar_points`)：绝影 X30 实时 360° 激光点云；
- **橙金色点云** (`/amov/lidar_points`)：AMOV 无人机实时配准激光点云；
- **三维位置与姿态** (`/x30/pose`, `/amov/pose`, `/air_ground/platform_markers`)：绝影 X30 四足立体模型 + 狗头航向箭头 + 三轴姿态坐标；AMOV X 型四旋翼立体模型（前绿/后橙机头识别桨盘）+ 三轴姿态坐标 + 离地高度垂线与地面投影环；
- **双端运动轨迹** (`/x30/trajectory`, `/amov/trajectory`, `/air_ground/trajectory_markers`)：机器狗地面移动轨迹与无人机三维飞行轨迹（含高度幕布线与里程统计）；
- **空地融合 3D 行人目标框** (`/air_ground/fused_target_markers`)：翠绿 `[DOG+UAV 共视]`、天蓝 `[DOG 狗端]`、橙色 `[UAV 无人机]`。

### 3.2 导出狗端机载模型（首次部署或更新权重时）

```bash
python3 scripts/export_onboard_models.py --out-dir models
```

## 4. 双端同步无损数据集规范与命令行拉取

采集数据面向**双端离线 SLAM / 跨视角配准**与**三维点云目标检测离线训练及在线模型对照评测**设计（不依赖 RTK）：

| 平台与机载路径 | 文件 / 目录 | 内容与格式说明 |
| --- | --- | --- |
| **机器狗 X30**<br>`/home/ysc/dog_with_amov_data/datasets/<session_id>/dog_x30/` | `clouds/*.tbin.lz4` | 全分辨率无损 `float32 (N, 5)`：`[x, y, z, intensity, offset_time_s]`（保留逐点相对扫描时间，供离线运动去畸变） |
| | `imu.csv` | 原生高频 `/imu/data`（时间戳、四元数姿态、三轴角速度、三轴线加速度） |
| | `kinematics.jsonl` | `/leg_odom` 腿部里程计、`/odom`、`/joint_states` 12 关节角、`/robot_gait_state` 步态与定位匹配残差 |
| | `images/*.jpg` + `camera_frames.jsonl` | 可选 `5 Hz` `/camera/left/rect/image` 视觉参考帧 |
| | `frames.jsonl` | 逐帧 SLAM `TF(map <- base_link)`、地面高度、狗端原始候选框与跟踪框、在线空地配准矩阵及全局融合目标 |
| | `clock_sync.jsonl` + `calibration.json` | 双机双向 `ping/pong` 时钟偏移/RTT 序列、同步握手耗时、`/tf_static` 外参与相机内参快照 |
| **无人机 P450**<br>`/home/amov/MrJQ_develop/datasets/<session_id>/uav_p450/` | `raw_clouds/*.tbin.lz4` | 原生 `LivoxCustomMsg` 无损 `float32 (N, 5)`：`[x, y, z, reflectivity, offset_time_s]` |
| | `deskewed_clouds/*.tbin.lz4` | `FAST-LIO` 去畸变水平地面系无损 `float32 (M, 4)`：`[x, y, z, intensity]`（可直接用于 3D 检测标注与评测） |
| | `imu.csv` + `odometry.csv` | `200 Hz` `/livox/imu` 原生惯导与 `FAST-LIO` `/Odometry` 6DoF 轨迹 |
| | `images/*.jpg` + `rgb_frames.jsonl` | 可选 `5 Hz` D435i RGB 参考图像及机载 `YOLO11s` 2D 检测框与耗时 |
| | `frames.jsonl` + `calibration.json` | 逐帧机载 `CenterPoint/PointPillars` 原始 3D 框、几何聚类、3D 跟踪轨迹、`fastlio_mid360.yaml` 与相机外参快照 |

除网页控制台可视化选择任意本地目标目录拉取外，也可使用跨平台命令行工具 [dataset_tool.py](scripts/dataset_tool.py)：

```powershell
# 1. 查看双端 SSD 上的历史采集会话
python scripts/dataset_tool.py list

# 2. 拉取最新会话到自定义文件夹并自动解包为标准 float32 .bin 点云
python scripts/dataset_tool.py pull --session latest --out-dir D:\MyDatasets --unpack-bin
```

勾选 **“解包为标准 `.bin` 点云”**（或传入 `--unpack-bin`）后，工具会在保留原始 `.tbin.lz4` 的同时生成：
- `dog_x30/clouds_xyzi_bin/*.bin` 与 `uav_p450/deskewed_clouds_xyzi_bin/*.bin`：标准 `4` 列 `float32 [x, y, z, intensity]`（`np.fromfile(path, dtype=np.float32).reshape(-1, 4)`，直接兼容 `OpenPCDet` / `MMDetection3D` / `labelCloud`）；
- `dog_x30/clouds_xyzit_bin/*.bin` 与 `uav_p450/raw_clouds_xyzit_bin/*.bin`：完整 `5` 列 `float32 [x, y, z, intensity/reflectivity, offset_time_s]`（`reshape(-1, 5)`，供离线 LIO 去畸变建图）。
