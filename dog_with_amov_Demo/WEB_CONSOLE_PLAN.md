# 绝影 X30 + AMOV P450 跨平台网页端 3D 联合感知控制台开发计划书 (`WEB_CONSOLE_PLAN.md`)

> **版本**：v1.0（完整版方案）  
> **协同分工**：Antigravity 制定架构规范与验收标准；**Codex (`codex://threads/01a28221-b318-7141-a569-557573ea1b7f`) 负责全部代码实现、本地自测与 GitHub `dog_with_amov` 分支同步推送**。  
> **目标运行端**：本机 Ubuntu 开发验证完毕 -> 推送至 `https://github.com/MrJQ-Huang/DJI_L3_develop` (`dog_with_amov` 分支) -> **Windows 端 `git pull/clone` 后直接一键部署运行（无需安装 ROS 2）**，同时也兼容在 Ubuntu 或狗端主控 (`192.168.1.106`) 直接运行。

---

## 1. 核心目标与运行拓扑

用户在 **Windows 电脑** 上通过有线或机器狗热点 Wi-Fi（`X30021369_5G`，外场无互联网）接入局域网，要求在 Windows 浏览器（Edge / Chrome）中获得与当前本地 RViz2 完全一致的三维态势观察能力，并具备双端识别模型一键启停/切换与双机通信健康度实时诊断功能。

### 1.1 跨平台部署链路（零 ROS 依赖）

```text
[AMOV P450 无人机 192.168.1.50]
  │  (X30021369_5G Wi-Fi, P45E v2.1: FAST-LIO + TensorRT CenterPoint/PointPillars)
  ▼
[绝影 X30 主控电脑 ysc@192.168.1.106]  <── 联合感知主电脑
  │  运行 remote/x30_joint_perception.py
  │  (采集狗端雷达/TF/关节/电量 + 拉取 AMOV 流 + BBS3D/ICP 配准 + 目标级融合)
  │  (SSH 二进制流 X30E CH_JOINT + 双向 JSON 控制指令)
  ▼
[Windows 客户端 (或 Ubuntu 本机)]
  │  运行 python -m web_console.server  (Windows 一键双击 start_web_console.bat)
  │  - 自动检测/一键配置 Windows -> X30 SSH 免密密钥 & 自动同步最新机载脚本到狗端
  │  - 本地提供 HTTP 静态资源 (离线 Three.js + X30 STL 网格) + 二进制/JSON WebSocket
  │  - 支持 Live SSH 实机模式 & Demo 离线仿真模式（无狗时亦可完整演示 UI 与 12 关节 URDF）
  ▼
[Windows 浏览器 http://127.0.0.1:8080]
  - WebGL 60 FPS 渲染：真实 12 关节动态 X30 URDF + AMOV 四旋翼 + 双色点云 + 双轨迹 + 3D 融合框
  - 一键开关/热切换狗端与无人机端识别模型、调节阈值、配准控制、轨迹清空、录制开关
  - 三段链路诊断仪表盘（Win<->X30、X30 本机状态/电量/温度、X30<->AMOV Wi-Fi RTT/LIO/配准残差）
```

---

## 2. 目录与新增/修改文件清单

所有开发在 `/home/mrjq311/AirGround/dog_with_amov_Demo` 完成并测试通过后，同步至 `/home/mrjq311/Bot/DJI_L3_develop/dog_with_amov_Demo` 并推送到远端 `origin/dog_with_amov`：

1. **`remote/x30_joint_perception.py`（修改，增量扩展运行时控制与狗端遥测）**
2. **`web_console/__init__.py`（新增）**
3. **`web_console/ws_proto.py`（新增，纯 Python 3.8+ 标准库 `asyncio` HTTP + RFC 6455 WebSocket 服务端 + `Int16` 点云二进制打包协议，零第三方 Web 框架依赖）**
4. **`web_console/ssh_bridge.py`（新增，跨平台 Windows/Linux SSH `X30E` 流式客户端、指令下发、双机连通性主动探测、Windows SSH 免密配对与机载脚本一键 `scp` 同步）**
5. **`web_console/demo_sim.py`（新增，高保真离线仿真数据源：驱动 12 关节行走步态 X30 URDF + 盘旋 AMOV + 模拟室内/室外点云 + 行人融合框 + 响应全部模型开关/切换按钮，便于无实机自测与 Win 端首次部署验证）**
6. **`web_console/server.py`（新增，Web 控制台主入口，支持 `--mode auto|ssh|demo`、`--port 8080`、`--host 127.0.0.1|0.0.0.0`、`--x30-host 192.168.1.106`）**
7. **`web_console/static/vendor/`（新增，本地离线打包 `three.module.js`、`OrbitControls.js`、`STLLoader.js`，严禁依赖任何外网 CDN URL！）**
8. **`web_console/static/index.html`、`style.css`、`app.js`、`urdf_x30.js`（新增，深色工程级 RViz2 Web 界面与 3D 渲染器）**
9. **`requirements-win.txt`、`start_web_console.bat`、`scripts/start_web_console.sh`（新增，Windows 双击一键安装/启动脚本与 Linux 启动脚本）**
10. **`tests/test_web_console.py`（新增，覆盖二进制点云编码、RFC 6455 握手/帧收发、控制指令状态机及 HTTP 静态/STL 资源返回）**

---

## 3. 各模块详细技术规范（零歧义实现契约）

### 3.1 机载主控扩展 (`remote/x30_joint_perception.py`)

保持对现有 `scripts/x30_joint_ros2_bridge.py` 的 **100% 向后兼容**（`CH_JOINT` 包格式不变，仅在 `meta` JSON 中新增字段、在 `control_loop` 中新增命令）：

1. **狗端识别运行时热控制（线程安全）**：
   - 新增状态字段：`self.dog_detect_enabled = True`（可通过 `--dog-disabled` 启动参数或运行时指令切换）。
   - 当 `dog_detect_enabled == False` 时：`dog_inference_loop` 不执行 OpenVINO 推理，清空当前狗端检测输出并 `sleep(0.15)` 降功耗，但点云归一化、位姿/轨迹与点云流照常以 `10 Hz` 发送！
   - 支持运行时热切换狗端模型（`pointpillars` `256`/`320` INT8 与 `centerpoint` `320` FP32）：通过 `self._pending_detector_cfg` 队列/锁在 `dog_inference_loop` 线程内部安全重建 `self.detector`（切勿在 `control_loop` 线程直接替换正在推理的 `self.detector`），切换期间通过 `meta["dog_model_state"]` 上报 `"loading"` -> `"running"` / `"paused"` / `"error"`。
   - 支持运行时动态调整 `self.args.conf`、`self.args.detect_hz`，以及开关 `self.recorder`（`record_enabled: bool`）。

2. **无人机端运行时控制（透传 `P45E v2.1`）**：
   - 新增 `self.uav_link_enabled = True`、`self.uav_detect_enabled = True`、`self.uav_lidar_model = args.uav_lidar_model`、`self.uav_conf = args.uav_conf`。
   - 当收到 `set_uav_config`：
     - 若 `link_enabled == False`：优雅关闭 `self.uav_client` 并停止自动重连，状态置为 `"paused"`；
     - 若 `link_enabled == True`：允许重连，且在 `snap.state == "connected"` 时立即调用 `self.uav_client.send({"cmd": "set_config", "enabled": self.uav_detect_enabled, "map_stream": True, "lidar_backend": self.uav_lidar_model, "lidar_conf": self.uav_conf})`。
   - 支持 `reconnect_uav` 命令：强制断开并立即重连 `192.168.1.50`。

3. **点云带宽预算动态调节 & 轨迹清空**：
   - `{"cmd": "set_stream_budget", "dog_max_points": int, "uav_max_points": int, "stream_hz": float}`：允许前端切换 `高密 (42k/22k)`、`标准 (20k/12k)`、`省流 (8k/5k)`、`仅目标与模型 (0/0)`。
   - `{"cmd": "clear_trails"}`：清空 `self._dog_trail`、`self._uav_trail` 并重置里程计数 `self._dog_distance_m = 0.0`、`self._uav_distance_m = 0.0`。
   - 保留已有的 `realign` 与 `coarse`（机头同向快锁）指令。

4. **双机连接与狗端本机遥测扩展（写入每帧 `meta["telemetry"]`）**：
   - **狗端系统状态（每 1.0 秒采样一次缓存，零性能开销）**：
     - CPU 负载 `os.getloadavg()[0]`、最高核心温度（读取 `/sys/class/thermal/thermal_zone*/temp` 最大值 `/ 1000.0`，失败则为 `None`）；
     - 狗端电池信息：用通用 ROS 1 `rospy.AnyMsg`（或运行时反射 topic 类型 `rostopic.get_topic_class`）订阅 `/battery_level`（或 `/battery/level`）与 `/battery/voltage`，安全解析数值（若话题未发布或类型不同，绝不抛异常，返回 `None`）；
     - 狗端雷达实际输入频率 `dog_lidar_hz`、定位状态 `pose_valid`；
   - **无人机链路与机载状态**：
     - 从 `uav.statuses` 提取：`uav_lidar_state`（`running / preview / loading / error`）、`uav_lidar_backend`、`uav_lidar_fps`、`uav_infer_ms`、`uav_rgb_state`；
     - 从最新 `uav.cloud.metadata` 提取：`uav_odom_valid`、`uav_odom_degenerated`、`uav_input_points`、`uav_clock_synced`；
     - 统计重连次数 `uav_reconnect_count`、最近一次帧到达距今秒数 `uav_last_frame_age_s`、以及 1.5s 周期对 `192.168.1.50:22` 的轻量非阻塞 TCP 探测结果 `uav_tcp_reachable`（即使 `P45E` 暂停连接，也能显示无人机 Wi-Fi 是否在线！）。
   - **当前配置回显 `meta["active_config"]`**：
     - 包含 `dog_detect_enabled`, `dog_model`, `dog_grid`, `dog_conf`, `dog_detect_hz`, `record_enabled`, `uav_link_enabled`, `uav_detect_enabled`, `uav_lidar_model`, `uav_conf`, `dog_max_points`, `uav_max_points`, `stream_hz`，使网页端按钮状态始终与机载真实状态严格同步。

---

### 3.2 Windows / Linux 跨平台后端 (`web_console/`)

1. **零编译纯标准库 HTTP + WebSocket 服务 (`web_console/ws_proto.py`)**：
   - 使用 Python `asyncio.start_server` 单端口（默认 `8080`）同时处理：
     - 普通 HTTP `GET /`、`GET /static/...`、`GET /meshes/<file>.STL`（映射 `robot_model/meshes/*.STL`，带 `Cache-Control: public, max-age=3600`）、`GET /api/status`；
     - WebSocket `GET /ws`（标准 RFC 6455 `Sec-WebSocket-Key` SHA-1 握手、分片/掩码解码、Ping/Pong 保活、单客户端队列 `maxsize=2` 最新帧覆盖防积压）。
   - **WebSocket 帧格式（高效混合传输）**：
     - **下行二进制帧 (`opcode=0x2`)** 用于高频 3D 态势帧（`10 Hz`）：
       - Magic `b"AGW1"` (`4B`) + `json_len` (`uint32 LE`) + `dog_pts_count` (`uint32 LE`) + `uav_pts_count` (`uint32 LE`)
       - `meta_json_bytes`（UTF-8 JSON，包含位姿、12 关节角、轨迹增量/全量、融合目标框、遥测与当前配置，剔除大体积点云数组）
       - `dog_xyz_mm`（`int16 LE`, `shape=(N_dog, 3)`, 单位 `2 mm`，即 `coord_m * 500.0` 裁剪到 `int16`，`±65.5 m` 范围精度 `2 mm`，每点仅 `6 Bytes`！比 `float32 XYZI` 省 **62.5%** 无线带宽！）
       - `uav_xyz_mm`（`int16 LE`, `shape=(N_uav, 3)`, 单位 `2 mm`）
     - **上行文本帧 (`opcode=0x1`)** 用于浏览器控制指令与前端 RTT 心跳：
       - `{"cmd": "web_ping", "client_ts": ...}` -> 服务端立即回复文本帧 `{"type": "web_pong", "client_ts": ...}` 计算浏览器到后端的精确 RTT；
       - 其余控制指令（`set_dog_config`, `set_uav_config`, `reconnect_uav`, `set_stream_budget`, `realign`, `coarse`, `clear_trails`, `switch_source_mode`, `sync_remote_scripts`, `setup_ssh_key`）由后端执行或转发至狗端 `x30_joint_perception.py` 的 stdin。

2. **Windows 兼容 SSH 桥接与一键部署辅助 (`web_console/ssh_bridge.py`)**：
   - **严禁使用 Linux 专属命令**：
     - 不要传 `-F /dev/null`（Windows `ssh.exe` 下 `/dev/null` 路径不存在会报错！）；
     - 不要调用 `ip route get`；统一用 Python `socket.create_connection((x30_host, 22), timeout=1.2)` 检测 Windows <-> X30 TCP 22 连通性与握手耗时 `win_to_x30_tcp_ms`！
     - `subprocess.Popen` 必须使用二进制管道（`text=False`），并在连接命令中使用远端 `bash -lc "source /opt/ros/noetic/setup.bash && exec python3 -u /home/ysc/dog_with_amov_bridge/x30_joint_perception.py ..."`。
   - **SSH 密钥自动定位与一键免密配对**：
     - 默认优先查找 `Path.home() / ".ssh/id_ed25519_x30"`，若存在则附加 `-i <key>`，否则使用系统默认 SSH 密钥/配置；
     - 提供 **一键配置免密登录 API / UI 弹窗 (`setup_ssh_key`)** 及独立脚本 `scripts/setup_x30_ssh.py`：在 Windows 或 Linux 上若尚未配置免密，用户输入狗端 IP（默认 `192.168.1.106`）、用户名（`ysc`）与密码（默认 `'`，在前端输入框由用户确认提交，**严禁在代码仓库硬编码明文密码**），自动调用 `ssh-keygen` 生成 `~/.ssh/id_ed25519_x30` 并把公钥写入狗端 `~/.ssh/authorized_keys`。
   - **机载脚本自动/一键同步 (`sync_remote_scripts`)**：
     - 因为机器狗当前关机，等用户在 Windows 端拉取代码并开机连接机器狗时，狗端 `/home/ysc/dog_with_amov_bridge/` 上的 `x30_joint_perception.py` 和 `wire_stream.py` 需要更新到最新版本。
     - `ssh_bridge.py` 在 SSH 连通后（以及前端点击 **“同步更新狗端机载服务”** 按钮时），自动通过 `scp`（或单条 SSH tar/cat 流，100% 兼容 Windows OpenSSH）将本地最新的 `remote/x30_joint_perception.py`、`remote/x30_onboard_perception.py`、`dog_perception/wire_stream.py` 校验同步到狗端 `/home/ysc/dog_with_amov_bridge/`，随后再拉起联合感知流！

---

### 3.3 网页端 3D 渲染与交互界面规范 (`web_console/static/`)

界面采用深色工业工程面板布局（左栏：图层与视角控制；中区：60 FPS Three.js 3D 视口 + 顶部状态横幅；右栏：双机通信诊断仪表盘 + 狗端/无人机端模型一键控制台）：

1. **坐标系约定（必须严格使用 ROS 右手系 Z-Up！）**：
   - 在 Three.js 初始化时设置 `THREE.Object3D.DEFAULT_UP.set(0, 0, 1)`、`camera.up.set(0, 0, 1)`，`XY` 平面铺设 1m 间隔地面网格（`60m × 60m`），使所有后端坐标 `[x, y, z]` 与四元数 `[qx, qy, qz, qw]` **零坐标轴翻转直接对应**！

2. **真实 12 自由度动态 X30 URDF 前端运动学 (`web_console/static/urdf_x30.js`)**：
   - 通过 `STLLoader` 异步加载并缓存 `/meshes/` 下的 8 个正缩放 STL（`torso.STL`, `hip.STL`, `hip_mir_y.STL`, `hip_mir_x.STL`, `hip_mir_xy.STL`, `thigh.STL`, `thigh_mir_y.STL`, `shank.STL`）。
   - 严格按照 `robot_model/X30.urdf` 构建 `THREE.Group` 运动学树：
     - 根节点 `base_link` -> `TORSO`（银灰金属材质 `#c2c9d4` + 鼻端 `[+0.484, 0, +0.015]` 高亮翠青色前视灯带 `#0af5b8` + 尾端 `[-0.490, 0, +0.012]` 暗红尾灯 `#eb2e2e` + 4 颗真实安装倾角的 MID-360 雷达圆柱罩 + 鼻前 `+0.52m -> +1.30m` 无遮挡航向大箭头）：
       - `FL` (`+0.291, +0.08, 0`): `FL_HipX_joint` (axis `[-1,0,0]`) -> `hip.STL` -> `[0, +0.11675, 0]` `FL_HipY_joint` (axis `[0,-1,0]`) -> `thigh.STL` -> `[0, 0, -0.30]` `FL_Knee_joint` (axis `[0,-1,0]`) -> `shank.STL` -> `[0, 0, -0.31]` `FL_FOOT` (黑色橡胶球 `r=0.034`)
       - `FR` (`+0.291, -0.08, 0`): `FR_HipX_joint` (axis `[-1,0,0]`) -> `hip_mir_y.STL` -> `[0, -0.11675, 0]` `FR_HipY_joint` (axis `[0,-1,0]`) -> `thigh_mir_y.STL` -> `[0, 0, -0.30]` `FR_Knee_joint` (axis `[0,-1,0]`) -> `shank.STL` -> `[0, 0, -0.31]` `FR_FOOT`
       - `HL` (`-0.291, +0.08, 0`): `HL_HipX_joint` (axis `[-1,0,0]`) -> `hip_mir_x.STL` -> `[0, +0.11675, 0]` `HL_HipY_joint` (axis `[0,-1,0]`) -> `thigh.STL` -> `[0, 0, -0.30]` `HL_Knee_joint` (axis `[0,-1,0]`) -> `shank.STL` -> `[0, 0, -0.31]` `HL_FOOT`
       - `HR` (`-0.291, -0.08, 0`): `HR_HipX_joint` (axis `[-1,0,0]`) -> `hip_mir_xy.STL` -> `[0, -0.11675, 0]` `HR_HipY_joint` (axis `[0,-1,0]`) -> `thigh_mir_y.STL` -> `[0, 0, -0.30]` `HR_Knee_joint` (axis `[0,-1,0]`) -> `shank.STL` -> `[0, 0, -0.31]` `HR_FOOT`
   - 每帧根据 `dog_pose_world` 更新 `base_link` 位姿，并根据 `dog_joint_states`（兼容小写 `fl_hipx` 与 `FL_HipX_joint`；无实时数据时回退站立角 `HipX=0, HipY=-0.72, Knee=1.44`）调用 `setRotationFromAxisAngle` 实时驱动四条腿关节！

3. **AMOV 四旋翼、双色点云、运动轨迹与 3D 融合目标框**：
   - **AMOV P450 四旋翼模型**：橙金中心机舱 + X 型四机臂 + 前二翠绿/后二琥珀旋翼环 + `1.15m` 机头方向箭头 + 离地高度垂线与地面十字投影环，实时反映 `uav_pose_world` 三维位置与 `Roll/Pitch/Yaw` 倾角。
   - **双色高性能点云 (`THREE.Points` + 预分配 `BufferAttribute`)**：
     - 预分配 `50,000` 点 `Float32Array` 缓冲区复用（严禁每帧 `new BufferGeometry()` 造成 GC 卡顿！）；
     - 狗端点云青蓝色 (`#2ed2ff`)，无人机配准点云橙金色 (`#ff9624`)，支持前端点大小调节与图层显隐开关。
   - **双端持久化运动轨迹**：机器狗青色轨迹线 + 无人机三维橙色飞行轨迹线（含离地高度幕布垂线与里程显示）。
   - **3D 融合行人框与 CSS2D / Sprite 标签**：按 `role` 着色（`CO_OBSERVED` 翠绿 `#2ee59d`、`VEHICLE_ONLY` 天蓝 `#2ea8ff`、`UAV_BLIND_SPOT` 橙色 `#ff922b`），显示编号、角色、置信度、距离与速度。
   - **视角快捷栏**：`自由视角`、`跟随机器狗`、`跟随无人机`、`全局俯视 (Top-Down)`。

4. **右侧控制与通信监控面板**：
   - **数据源与部署卡片**：显示当前模式（`实机 SSH` / `离线 Demo 仿真` 一键切换）、狗端 IP 配置、**`一键同步狗端脚本`** 按钮、**`配置免密 SSH`** 弹窗按钮。
   - **双机连接与通信诊断卡片**：
     - `Win/本地 <-> X30 主控 (.106)`：WebSocket RTT、TCP 22 状态与延迟、接收帧率 (`Hz`)、实时带宽 (`MiB/s`)；
     - `X30 主控 (.106) 本机`：雷达输入状态、SLAM 定位 (`VALID/LOST`)、模型推理耗时 (`ms`)、电池电量/电压、CPU 负载与温度；
     - `X30 (.106) <-> AMOV (.50)`：`X30021369_5G` Wi-Fi 在线探测、P45E 状态、无线 RTT (`ms`)、FAST-LIO 里程计状态、机载推理耗时 (`ms`)、重连次数；
     - `空地配准状态`：`WAITING / SEARCHING / LOCKED / DEGRADED` 状态徽章、残差 (`cm`)、内点率 (`%`)、子图帧数，附 **`重新自动配准`**、**`机头同向快锁`**、**`清空轨迹`** 按钮。
   - **狗端识别一键控制卡片**：`开启/暂停识别` 拨动开关、模型选择（`PointPillars INT8 320` / `PointPillars INT8 256` / `CenterPoint FP32`）、置信度滑块、狗端 SSD 录制开关。
   - **无人机识别一键控制卡片**：`连接/断开无人机流` 开关、`开启/暂停机载识别` 开关、模型选择（`CenterPoint TensorRT` / `PointPillars TensorRT`）、置信度滑块、`强制重连` 按钮。
   - **点云无线带宽档位卡片**：`高密` / `标准` / `省流` / `仅模型与目标框` 一键切换。

---

## 4. GitHub 分支同步与 Windows 部署清单（关键验收项）

1. **Git 跟踪文件检查（切勿漏传静态资产！）**：
   - 检查 `/home/mrjq311/Bot/DJI_L3_develop/.gitignore`：确保 **`dog_with_amov_Demo/robot_model/X30.urdf`**、**`dog_with_amov_Demo/robot_model/meshes/*.STL`（8 个 STL 共 `6.8 MB`）** 以及 **`dog_with_amov_Demo/web_console/static/vendor/*.js`** **全部纳入 Git 版本控制**（不要被忽略！），同时继续忽略 `.venv_export/`、`.wheels_cp38/`、`data/`、`models/*.onnx`。
   - 注意本机推送 GitHub 时端口 22 可能超时，`/home/mrjq311/.ssh/config` 已配置 `github.com -> ssh.github.com:443`，推送目标为 `origin dog_with_amov`。

2. **Windows 一键启动体验 (`start_web_console.bat` & `README.md`)**：
   - `start_web_console.bat` 自动检查 Python 环境、若缺少 `numpy` 或 `lz4` 自动执行 `pip install -r requirements-win.txt`、启动 `python -m web_console.server --mode auto --port 8080` 并自动调用 `start http://127.0.0.1:8080` 打开默认浏览器（`--mode auto`：若 `192.168.1.106:22` 可达则自动进入 `ssh` 实机模式，若不可达则平滑进入 `demo` 仿真模式并在页面顶部提示“当前机器狗离线，已进入仿真预览，狗开机后点击‘连接实机’即可自动切入”）。
   - 更新 `dog_with_amov_Demo/README.md`，补充清晰的 **Windows 端拉取与一键部署步骤**（有线 / 连接 `X30021369_5G` Wi-Fi 两种方式）。

3. **自动化测试与本地验收标准**：
   - 运行 `pytest tests/test_web_console.py` 全部通过；
   - `python3 -m py_compile` 校验 `remote/x30_joint_perception.py` 及 `web_console/*.py` 全部零语法错误（且确保 `remote/x30_joint_perception.py` 兼容狗端 Python 3.8 语法，不使用 Python 3.10+ 裸 `X | Y` 类型注解）；
   - 在本机后台启动 `python3 -m web_console.server --mode demo --port 18080`，验证 `/`、`/static/vendor/three.module.js`、`/meshes/torso.STL`、`/api/status` 与 `/ws` 二进制帧及模型开关控制指令收发全部返回正常；
   - 将 `/home/mrjq311/AirGround/dog_with_amov_Demo` 最新代码（含此前修复的 URDF 模块与本次新增的 `web_console`）完整同步至 `/home/mrjq311/Bot/DJI_L3_develop` 的 `dog_with_amov` 分支，提交并 `git push origin dog_with_amov`。
