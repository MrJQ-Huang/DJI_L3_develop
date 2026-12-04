# 空地协同多模态感知与联合标定系统 (Air-Ground Perception System)

面向 **NVIDIA Thor（车端 / Linux ARM64）** 与 **AMOV P450（机载端 / Jetson Orin NX）** 的空地一体多传感器标定、三维动态补盲建图与跨视角多模态联合目标检测系统。

本分支完整收录已实机联调跑通的**双端全套核心源码、标定与推理桥接脚本、UI 工作台及自动化回归测试**：
- **车端 / Thor 主工作台（仓库根目录）**：十路海康环视相机、禾赛 `AT128 / QT128` 激光雷达、`ARS548` 毫米波雷达联合标定与采集；车端 `XSIM PointPillars (FP16)` 实时 3D 检测、`YOLOv8m + AT128` 视觉测距，以及「空地协同」三维融合态势工作台。
- **机载端 / P450 感知推流套件（`uav_onboard/`）**：`Livox Mid-360` + `Intel RealSense D435i` 独占锁采集、`FAST-LIO` 运动去畸变与里程计桥接、`CenterPoint / CUDA-PointPillars` + `YOLO11s` 双模型 TensorRT 推理，以及零 ROS 依赖的 `P45E v2.1` 受限 SSH 多路复用二进制协议服务端。

> **Thor 实车桌面一键启动速查**：若已在 Thor 部署基础环境，可直接参考 [README_THOR.md](README_THOR.md) 复制单段命令一键拉起 `AT128` 桥接与「空地协同」桌面界面。

---

## 1. 系统架构与时空对齐流水线

```mermaid
flowchart LR
    subgraph UAV["P450 无人机端 (uav_onboard/)"]
        M360["Livox Mid-360\n10 Hz 点云 + IMU"] --> LIO["FAST-LIO + lio_bridge.py\n运动去畸变 / 重力水平系变换"]
        D435["RealSense D435i\n640x480@15Hz RGB"] --> UYOLO["YOLO11s (TRT)\n2D 目标检测"]
        LIO --> U3D["CenterPoint / PointPillars (TRT)\n机载 3D 目标检测"]
        U3D --> UFUSE["fusion_tracker.py\n机载 2D-3D 关联与时序跟踪"]
        UYOLO --> UFUSE
        LIO --> P45E["server.py (P45E v2.1)\nLZ4 点云 + JPEG + 位姿 + 3D 航迹"]
        UFUSE --> P45E
    end

    subgraph THOR["NVIDIA Thor 车端工作台 (calibration_system/)"]
        AT128["Hesai AT128 / QT128\n10 Hz 完整帧历史槽"] --> REF["VehicleStaticReference\n静态基准图 & 地面法向拟合"]
        AT128 --> XSIM["xsim_service.py\nXSIM PointPillars (FP16, ~15Hz)"]
        CAMS["10x 海康环视相机\ncam1 ~ cam10"] --> CYOLO["YOLOv8m + 激光测距\n& 2D 视锥弱框救援"]
        P45E == "受限 SSH 隧道\nClockAlignment 单调时钟同步" ==> CLIENT["UavStreamClient\n纯 Python CDR/LZ4 解码"]
        CLIENT --> REG["GravityConstrainedBBS3D + ICP\n频域加速全局配准 (~206ms) + 6阶段进度HUD"]
        REF --> REG
        REG --> VOXEL["DynamicAwareVoxelMap\n动态目标剔除 + 空地盲区体素补盲"]
        REG --> FUSER["GlobalAirGroundObjectFuser\n双层互证唤醒 + 跨类消歧 + 多帧率抗闪烁"]
        XSIM --> FUSER
        CYOLO --> FUSER
        VOXEL --> GUI["AirGroundPage (OpenGL 60FPS)\n[CAR]蓝 / [UAV]橙 / [CAR+UAV]绿"]
        FUSER --> GUI
    end
```

---

## 2. 核心功能亮点

### 2.1 空地协同实时建图与加速配准
- **频域加速全局位姿对齐（`~6.5×` 提速）**：`GravityConstrainedBBS3D` 对车端静态基准体素预计算二维 `rfft2` 并在频域聚合高度层，配合向量化分支定界细化与由粗到精点面 ICP（`2,000 → 6,200` 点），在 Thor ARM64 上从 `119°` 任意初始偏航角恢复全局位姿仅需 **约 `206 ms`**（残差 `< 1 cm`）。
- **六阶段可视化对齐进度条与 3D HUD 浮层**：针对机载驱动启动与 `FAST-LIO` 惯导初始化过程，在 **3D 视口底部居中浮层** 与 **状态栏进度胶囊** 同步展示 `步骤 1/6（SSH 唤醒驱动）→ 2/6（首帧与 RTT 时钟同步）→ 3/6（FAST-LIO 初始化）→ 4/6（子图累积）→ 5/6（BBS3D+ICP 求解）→ 6/6（配准锁定 100%）`，锁定 `2.4 s` 后浮层自动淡出。
- **动态感知盲区体素地图**：自动剔除车/机动态目标旋转包围盒内的拖影残点，实时区分车端直视体素与无人机跨障碍补盲体素（`补盲来源 / 高度 / 反射率` 三种着色模式，支持一键隐藏室内天花板）。

### 2.2 空地协同多模态联合目标识别
- **三类角色高对比度编码与共视双框**：
  - **`[CAR]` 车端识别（亮蓝 `#2ea8ff`）**：车端 `XSIM PointPillars` 与 `YOLOv8m` 识别目标；
  - **`[UAV]` 机载盲区识别（亮橙 `#ff922b`）**：无人机越障识别目标，自动按标定外参反投至车端对应可见光画面形成透视补盲虚线框；
  - **`[CAR+UAV]` 空地共视融合（亮绿 `#2ee59d`）**：勾选 **「共视双框」** 可同时叠加蓝色车端原始虚线框与橙色机载原始虚线框，直观核验双端空间对齐重合度。
- **四项联合识别增强机制**：
  1. **双层置信度互证唤醒**：单源维持 `0.35` 强门限抑制室内杂波误报；当车端弱候选框（`0.19 ~ 0.35`）与无人机观测在共视门限内空间互证时，按联合概率 $1 - (1 - P_{\text{car}})(1 - P_{\text{uav}})$ 唤醒为共视目标，未互证弱框绝不单独建轨。
  2. **2D 视觉视锥遮挡救援**：当车端 `YOLOv8m` 检出高置信度 2D 框但因局部遮挡导致保守激光测距 `position_m=None` 时，自动投影车端弱 3D 激光框进行 `IoU ≥ 0.20` 匈牙利匹配，恢复精确三维框并升级为 `cam+lidar`。
  3. **VRU 跨类关联与视觉优先投票**：允许 `1.0 m` 内 `person ↔ cyclist` 跨类关联，存在类别分歧时优先采信具备视觉证据（`cam+lidar` / `fused` / `cam+range`）的一端，消除稀疏激光点云将行人误判为骑行者造成的重叠双框。
  4. **多帧率共视保持与运动补偿**：针对车端 `~15 Hz` 与机载 `~5.7 Hz` 帧率差，内置 `0.55 s` 双源保持窗口与基于航迹速度 $\mathbf{v}_{xy}$ 的时间戳对齐加权融合，消除绿框与单源框间的高频闪烁；并对单源低分纯激光边缘框（`< 0.45`）执行连续两帧命中确认。

### 2.3 全 UI 交互按需控制与多传感器标定工作台
- **按需交互原则**：进入「空地协同」页面后，**默认仅开启车端 `AT128` 点云流**；`车端点云`、`启动车端3D检测`、`开启车端相机`、`启动车端YOLO`、`连接飞机`、`启动机载感知` 全部由界面按钮实时独立控制。
- **完整标定基座**：保留「总览」「相机调试」「激光雷达」「联合标定（十路相机内参 + 相邻外参 + 20 组相机-激光外参留出验证）」「数据管理」「ARS548 毫米波」全套页面。

---

## 3. 仓库目录结构

```text
.
├── calibration_system/
│   ├── air_ground/                 # 空地协同核心模块
│   │   ├── cdr_light.py            # 零 ROS 依赖轻量 CDR / LZ4 / CameraInfo 解码器
│   │   ├── uav_client.py           # P45E v2.1 SSH 客户端与单调时钟同步 ClockAlignment
│   │   ├── registration.py         # 静态基准图、频域加速 BBS3D 与由粗到精点面 ICP
│   │   ├── voxel_map.py            # ARM64 加速动态感知三维体素地图 (< 9 ms / 44万体素)
│   │   ├── object_fusion.py        # 双层互证唤醒、2D 视锥救援、VRU 消歧与全局卡尔曼航迹融合
│   │   ├── vehicle_inputs.py       # AT128/QT128 完整帧历史、XSIM 与车端 YOLO 交换读取器
│   │   ├── xsim_service.py         # 车端 XSIM PointPillars (FP16) 独立子进程管理服务
│   │   ├── runtime.py              # 后台融合调度线程与 6 阶段对齐进度状态机
│   │   ├── gl_map_view.py          # 原生 OpenGL 深度缓冲三维视图、目标徽标与进度 HUD 浮层
│   │   ├── page.py                 # 「空地协同」单窗口交互工作台页面
│   │   └── recorder.py             # 双端原始流同步录制与倍速离线回放
│   ├── xsim_pointpillars/          # 车端 PointPillars 推理适配与无头实时守护脚本 headless_live.py
│   ├── perception/                 # 车端多路 YOLOv8m + 激光测距流水线与帧交换协议
│   ├── integrated_calibration/     # 十路相机 + AT128/QT128 内外参联合标定核心与 C++ 工具
│   ├── radar/                      # ARS548 毫米波雷达调试与角反标定
│   └── ui/                         # 主窗口导航、响应式玻璃风格组件与总览页
├── uav_onboard/                    # P450 无人机机载端完整源码（部署至飞机 ~/MrJQ_develop/）
│   ├── p450_perception/            # 机载 FAST-LIO 桥接、CenterPoint/PointPillars + YOLO11s 与 P45E 服务端
│   │   ├── aircraft.sh             # SSH 受限公钥强制入口（开启 LIO 与推理服务）
│   │   ├── server.py               # P45E v2.1 多通道流式编码与动态参数控制服务
│   │   ├── lio_bridge.py           # Mid-360 自定义点云时间窗校验、运动去畸变与水平地面系转换
│   │   ├── centerpoint.py          # 机载 CenterPoint 短距 TensorRT 推理封装
│   │   ├── fusion_tracker.py       # 机载 2D/3D 检测关联、视锥提议与 M-of-N 3D 航迹管理
│   │   ├── calib/                  # Mid-360 ↔ D435i 外参与 FAST-LIO 配置文件
│   │   ├── build_tools/            # Jetson TensorRT 引擎构建脚本、CUDA 核与 CUDA-PointPillars 源码
│   │   └── rviz_ws/                # 可选机载 RViz2 调试面板源码
│   └── p450_sensor_view/           # 机载底层传感器守护启动器 aircraft.sh（含 .capture.lock 独占锁）
├── scripts/
│   ├── air_ground/                 # Thor↔UAV 受限 SSH 配置脚本与实机 5 秒预检工具
│   ├── perception/                 # 车端激光桥接 lidar.sh、环境检查与 YOLO 推理服务管理
│   └── check_release_contents.py   # 发布门禁（拦截私钥、超限二进制、模型权重与运行日志）
├── drivers/                        # 海康 MVS、大恒 Galaxy 与 ARS548 Nebula 驱动适配
├── docs/                           # 空地协同、联合标定与车端感知详细操作文档
├── tests/                          # 车端单元回归与 PyQt5 无头 GUI 端到端回放测试套件
├── README_THOR.md                  # NVIDIA Thor 现场一键启动手册与桌面守护脚本
└── run.sh                          # 车端主程序入口（自动隔离配置海康 MVS aarch64 动态库路径）
```

---

## 4. 部署与环境配置

> **资产隔离约定**：模型权重（`.pt` / `.onnx` / `.engine`）、现场标定会话（`data/`）、录包文件与 SSH 私钥均**不纳入 Git**，在目标机器按下方路径放置或软链接即可。

### 4.1 车端（NVIDIA Thor / Ubuntu 22.04 + ROS 2 Humble）

1. **安装宿主机基础依赖**：
   ```bash
   sudo apt-get update
   sudo apt-get install -y python3-pyqt5 python3-numpy python3-scipy python3-opencv \
     python3-yaml python3-lz4 python3-pytest openssh-client iproute2 netcat-openbsd \
     build-essential cmake libpcl-dev libopencv-dev
   ```
2. **驱动与标定工具准备**：
   - 海康机器人 Linux SDK 默认安装于 `/opt/MVS`（`run.sh` 已自动仅注入 `$MVS_ROOT/lib/aarch64` 与 `MVCAM_GENTL_CLPROTOCOL_PATH`，**切勿将 `/opt/MVS/bin` 加入 `LD_LIBRARY_PATH`**，以免其自带旧版 `libQt5` 与系统 `PyQt5` 冲突）。
   - 如需从源码编译禾赛驱动与离线标定工具：
     ```bash
     bash scripts/prepare_hesai_sdk.sh
     bash calibration_system/integrated_calibration/drivers/hesai_at128/scripts/build.sh
     bash calibration_system/integrated_calibration/tools/cam1_at128p/fast_calib_offline/build.sh
     ```
3. **关联车端模型与标定会话资产**（若从已有工程目录迁移，可直接建立软链接）：
   - 联合标定会话：`data/integrated_calibration/sessions/<会话名>/session.json`
   - 车端 `XSIM PointPillars` 虚拟环境与权重：`data/xsim_pointpillars/{.venv, checkpoints/, configs/}`
   - 车端 `YOLOv8m` 感知环境与权重：`data/perception/{venv, models/, local.json}`

### 4.2 机载端（AMOV P450 / Jetson Orin NX + ROS 2 Humble）

1. **同步机载源码至飞机 `/home/amov/MrJQ_develop`**：
   ```bash
   scp -r uav_onboard/p450_perception uav_onboard/p450_sensor_view amov@<UAV_IP>:/home/amov/MrJQ_develop/
   chmod +x /home/amov/MrJQ_develop/p450_perception/aircraft.sh \
            /home/amov/MrJQ_develop/p450_sensor_view/aircraft.sh
   ```
2. **放置模型并构建机载 TensorRT 引擎**：
   - 将 `yolo11s.onnx`、`pointpillar.onnx` 及 `centerpoint_short_range/` 下的 ONNX 权重放入飞机 `/home/amov/MrJQ_develop/p450_perception/models/`；
   - 在飞机端执行 TensorRT 引擎编译：
     ```bash
     cd /home/amov/MrJQ_develop/p450_perception
     bash build_tools/build_jetson_engines.sh
     ```
   - 确保飞机已编译部署 `/home/amov/p450_experiment/install/setup.bash`（含 `livox_ros_driver2` 与 `fast_lio`）。

### 4.3 配置 Thor ↔ P450 免密受限 SSH 链路

在 Thor 端生成专用客户端密钥（保存在仓库外 `~/.ssh/p450_thor_ed25519`）：
```bash
bash scripts/air_ground/setup_thor_uav_link.sh --generate-key
```
将脚本输出的受限公钥行追加到飞机 `amov` 用户的 `~/.ssh/authorized_keys`：
```text
restrict,command="/home/amov/MrJQ_develop/p450_perception/aircraft.sh" ssh-ed25519 AAAA...
```
完成后可在 Thor 端运行 5 秒真机链路与四通道报文预检：
```bash
python3 scripts/air_ground/preflight_check.py --probe-uav
```

---

## 5. 快速启动与日常操作

### 5.1 Thor 桌面一键启动（推荐）
打开 [README_THOR.md](README_THOR.md)，在 Thor 终端直接粘贴执行其中的单段启动脚本，脚本将自动：
1. 复用宿主机/容器内已有 `AT128` 雷达驱动并确保完整帧历史桥接在线（绝不重复抢占 `UDP 2369`）；
2. 自动探测无人机当前处于 Wi-Fi 链路（`192.168.5.71`）或无线接收网口直连（`192.168.1.11`）并预填地址；
3. 加载最新标定会话并直达 **「空地协同」** 页面（默认仅开启车端 `AT128` 点云流）。

标准命令行启动方式：
```bash
./run.sh gui --integrated-session data/integrated_calibration/sessions/<已验收会话>
```

### 5.2 空地协同界面交互流程
1. **车端点云与检测**：
   - 进入页面后约 `0.6 s` 自动完成车端静态基准图建立；可通过视口上方 **`车端点云`** 勾选框或「设备」页 **`车端点云流`** 按钮随时实时暂停/恢复车端点云。
   - 按需点击 **`启动车端3D检测`** 开启 `XSIM PointPillars (FP16)`（右侧可调 `范围 m` 与 `车阈值`，室内建议 `10 ~ 15 m`，室外可调至 `30 ~ 75 m`）。
   - 按需点击 **`开启车端相机`** / **`启动车端YOLO`** 打开海康环视相机画面与可见光检测（右上角下拉框支持实时切换 `cam1` ~ `cam10`）。
2. **连接无人机与位姿对齐**：
   - 在「设备」页确认无人机 IP（可点 **`切WiFi/直连`** 在 `192.168.5.71` 与 `192.168.1.11` 间一键切换），点击 **`连接飞机`**。
   - 观察 3D 视口底部与状态栏的 **`步骤 1/6 → 6/6`** 实时对齐进度条；飞机起飞或摆放时对准与车前重叠的墙角/立柱，通常在 `FAST-LIO` 初始化完成后首轮求解即自动锁定（`LOCKED`）。
   - 若处于高度对称长走廊，可在「配准与回放」页点击 **`车前同向快锁`** 或输入 `Δx / Δy / Δz / Δyaw` 点击 **`应用微调`**（已核准初值时可勾选 **`强制锁定手动位姿`**）。
3. **开启机载感知与融合观察**：
   - 连接成功后点击 **`启动机载感知`**（支持在线切换 `CenterPoint` / `PointPillars` 后端及调节机载点云/可见光阈值 `0.10 ~ 0.80`）。
   - 在 3D 融合地图与「目标态势」表中核对 **`[CAR]`（蓝）**、**`[UAV]`（橙）**、**`[CAR+UAV]`（绿）** 目标 ID、距离、方位角与地面速度；点击表格任意行可在 3D 地图、车端相机画面与机载 D435i 画面中同步高亮该目标。
4. **双端录制与离线回放**：
   - 在「配准与回放」页点击 **`开始录制`**，双端同步事件流将保存至 `data/air_ground/recordings/<时间戳>/`；
   - 点击 **`离线回放`** 或通过命令行无硬件复现完整空地融合过程：
     ```bash
     ./run.sh gui --air-ground-replay data/air_ground/recordings/<录制目录>
     ```

---

## 6. 自动化测试与发布校验

本分支包含完整的车端单元回归、无头 GUI 端到端回放测试、机载端感知协议测试以及发布内容安全门禁：

```bash
# 1. 车端空地配准、体素建图、双层互证目标融合与无头 GUI 回放测试（37 项）
PYTHONPATH=. QT_QPA_PLATFORM=offscreen python3 -m pytest \
  tests/test_air_ground_*.py tests/gui/test_air_ground_page.py -v

# 2. 机载端 LIO 去畸变、P45E v2.1 协议与 2D/3D 融合跟踪测试（14 项，需 ROS 2 Humble 环境）
bash -c 'source /opt/ros/humble/setup.bash && \
  PYTHONPATH="uav_onboard/p450_perception:uav_onboard/p450_sensor_view:${PYTHONPATH:-}" \
  python3 -m pytest uav_onboard/p450_perception/test_*.py -v'

# 3. 仓库纯净度校验（确保无私钥、无超限二进制、无模型权重或运行产物混入）
python3 scripts/check_release_contents.py
```

---

## 7. 常见问题排查

| 现象 | 原因与解决办法 |
| :--- | :--- |
| 启动时报 `Could not find the Qt platform plugin "xcb"` | 环境变量误将 `/opt/MVS/bin` 加入了 `LD_LIBRARY_PATH`。请始终通过 `./run.sh gui` 或 [README_THOR.md](README_THOR.md) 启动，仅加载 `/opt/MVS/lib/aarch64`。 |
| 海康相机报错 `convert frame to RGB8 failed: 0x8000000c` | 缺少海康像素转换动态库路径；确认 `/opt/MVS/lib/aarch64` 存在且通过 `./run.sh` 启动。 |
| 提示 `UDP 2369` 已被占用或无车端点云 | 宿主机已有容器（如 `agps`）正在运行禾赛驱动；保留原驱动不杀进程，使用 `bash scripts/perception/lidar.sh start --lidar AT128 --session <会话路径>` 订阅话题写入共享帧历史槽。 |
| 机载连接提示 `A P450 sensor stream is already active` | 飞机端 `.capture.lock` 文件锁仍在占用（存在未退出的旧会话）；断开旧连接或在飞机端结束残留进程后重连即可自动释放。 |
| 无线网口从开发机移至 Thor 后连不上飞机 | 在「空地协同 → 设备」页点击 **`切WiFi/直连`** 按钮将 IP 切换为 `192.168.1.11`，并确认 Thor 对应网口已配置 `192.168.1.x/24` 同网段地址。 |
| 车端画面未显示橙色 UAV 透视补盲框 | 确认启动时已加载通过验证的 `camX–AT128` 联合标定会话、当前所选相机已开启且目标位于该相机前方视锥内。 |

---

## 8. 更多专题文档

- Thor 现场一键启动脚本与状态监控：[README_THOR.md](README_THOR.md)
- 空地协同详细验收规程：[docs/air_ground/operation.md](docs/air_ground/operation.md)
- 十路相机与双激光联合标定流程：[docs/calibration/workflow.md](docs/calibration/workflow.md)
- 车端独立环境感知部署与维护：[docs/perception/operation.md](docs/perception/operation.md)
