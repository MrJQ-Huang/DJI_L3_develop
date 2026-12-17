# 绝影 X30 狗端机载点云行人识别与空地实时目标级融合方案 (`v2.0` 联合定稿版)

> **核心定位（`v2.0` 架构重构）**：
> 1. **识别模型 100% 在机器狗机载端（`x30-perception` / `192.168.1.106`）本地运行并本地落盘数据**，地面站无需 GPU 推理，断网亦不影响狗端识别与采数。
> 2. **空地协同第一步聚焦“实时目标级融合”**：不跨网传输原始点云、RGB 图像或构建全局体素地图；狗端与阿木 P450 无人机各自在机载端检测出 3D 行人目标后，仅发送极轻量**目标 + 位姿流（~1–5 KB/s）**，实时同步至统一世界坐标系 `W = map_dog` 进行时间对齐、关联融合与态势展示。
> 3. 本方案由 Antigravity 与 Codex（`01a28221-b318-7141-a569-557573ea1b7f`）基于 `.106` 实机 OpenVINO FP32/INT8 压测、温控监测与源码逐行核对联合收敛，详尽实验数据见 [CODEX_ONBOARD_EVAL.md](CODEX_ONBOARD_EVAL.md) 与 [CODEX_PLAN_REVIEW.md](CODEX_PLAN_REVIEW.md)。

---

## 一、 狗端机载算力实测结论与关键技术决策

### 1. 为什么部署在 `.106` (`x30-perception`) 以及实机散热边界
- **硬件核实**：`.106` 为 Intel Core i7-1185G7E（4 核 8 线程，支持 **`AVX512F + AVX512_VNNI`**，无原生 `BF16`；31 GiB RAM，181 GB 持久化 NVMe SSD），原生定位导航运行时整机 CPU 空闲约 **79%~84%**。而 `.105` 为 RK3588（`overlayroot` 重启还原且负载已达 `5.05`），故模型明确部署在 **`.106`**。
- **关键散热约束（实机发现）**：X30 采用密封被动散热机身，仅运行现有定位导航业务时 CPU 封装温度已处于 **77–89°C（中位 78–81°C）**；连续高负载推理会触发内核 package thermal throttle。
- **资源隔离与温控策略**：
  - 推理进程在独立虚拟环境中以低优先级绑核运行（`nice -n 19 taskset -c 1,2,3`，仅限 3 个跨物理核逻辑线程，OpenVINO 单流 3 线程、禁自旋，完全不改原有 ROS 定位/导航亲和性与优先级）；
  - 采用 **最新帧覆盖槽（忙时自动跳旧帧）+ 热稳态节拍控制（默认 5 Hz 新检测测量 + 10 Hz `map_dog` 系卡尔曼跟踪平滑输出，视散热余量上探 8–10 Hz）**；维护窗口可进一步加装用户态 Intel OpenCL 运行时验证 Iris Xe 核显 (`8086:9a49`) FP16 分担检测头。

### 2. 狗端机载模型选型反转：`PointPillars` 双半球混合 INT8 为实时首选
经对现有 `CenterPoint` 与 `PointPillars` 缩网格静态校验及 `.106` 真机 `/loc_body_points`（26,656 点/帧）实测：
- **`CenterPoint` (`centerpoint_short_range`)**：全卷积支持无损缩至 `320×320`（`±25.6 m`，主干算力降 75% 至 `34.8 GMACs`），但在无独显 CPU 上耗时仍比同视距 `PointPillars` 慢 **5 倍以上**，故定位为**狗端低频/离线精度对照基线**（解码启用 `cp_ros_v1` `yaw = wrap(-atan2(rot0,rot1)-π/2)` 修正）。
- **`PointPillars` 拆图无插件 + 双半球 `batch=2` 混合 INT8（狗端实时主力）**：
  - 修复原 ONNX `ReduceMax_166.keepdims` 并拆去 `PPScatterPlugin`，中间用 NumPy/Cython 仅散射真实有效柱；
  - **必须保留前后双半球翻转合并为 `batch=2` 一次批推理**（实测若强改为单张全向方图，后方 180° 行人最高置信度会从双半球的 **`0.740` 暴跌至 `0.192`**，同时必须保持原图锚点相位 `r0 = (496 - H) / 2`）；
  - **`.106` 真机 3 线程 OpenVINO CPU 实测耗时**（从内存点云解包、特征构建、PFE+Scatter 到检测头筛选）：
    - **FP32 `320×168×2`（覆盖约 `±25.6 m`）**：中位 **`256.2 ms`**（约 3.9 Hz）
    - **混合 INT8 `320×168×2`（覆盖约 `±25.6 m`）**：首测 **`109.5 ms`**（支持 **5 Hz** 稳态档）
    - **混合 INT8 `256×136×2`（覆盖约 `±20.5 m`）**：首测 **`71.3 ms`**（支持 **5–8 Hz** 稳态低延迟档）

---

## 二、 总体实时架构（狗端机载检测 + 纯目标级空地融合）

```mermaid
flowchart LR
  subgraph DOG["绝影 X30 狗端本地 (.106 · x30-perception)"]
    ROS1["ROS 1 只读采集 (ros_ingest.py)\n/loc_body_points (优先) 或 /lidar_points\n扫描末 TF(map -> base_link) + /odom 校验"]
    SHM["同机双缓冲共享内存最新槽\n(零 pickle 拷贝, 忙时自动覆盖旧帧)"]
    INF["独立受限推理进程 (inference_worker.py)\nnice 19 + taskset 3线程 + OpenVINO INT8\n1. 自滤除 + 站趴/坡面地面系 G 归一化\n2. 裁剪双半球 PointPillars (CP对照)\n3. W=map_dog 系 CV-KF 跟踪"]
    SSD["狗端 181GB SSD 异步落盘\nmanifest.json / pedestrians.jsonl\ntracks_summary.csv (断网不中断)"]
    ROS1 --> SHM --> INF --> SSD
  end

  subgraph UAV["阿木 P450 无人机本地 (192.168.1.11 / 5.71 · Orin NX)"]
    P450["p450_perception 纯目标低带宽模式\n机载 MID-360S + FAST-LIO2 + TensorRT 检测\n关闭点云/JPEG外发 · 推理完即直发同刻 O 系目标"]
  end

  subgraph HUB["实时目标级融合与态势端 (地面站普通 CPU，无需 GPU)"]
    SYNC["双端并行收包 + 独立单调钟 ping/pong 校时"]
    SEED["无点云坐标系同步 (W = map_dog)\n1. 起飞摆位一键快锁 X0 = T_W<-O\n2. 固定锚点 Δx/Δy/Δz/Δyaw 实时微调\n3. 可选单共视行人轨迹鲁棒微校准"]
    ASSOC["事件驱动目标级关联与全局 KF (< 0.3ms)\n按真实测量时刻外推对齐 · <350ms 严格门控\n输出: DOG_ONLY / CO_OBSERVED / UAV_ONLY"]
    VIEW["60Hz 轻量 2D BEV / 3D 线框实时态势图\n+ fused_tracks.jsonl 同步落盘"]
    SYNC --> SEED --> ASSOC --> VIEW
  end

  INF ==>|"持久 SSH 紧凑 JSONL\n(~1.8–4.4 KB/s @ 10Hz)"| SYNC
  P450 ==>|"P45E STATUS(targets)\n纯目标小包 (~2–5 KB/s)"| SYNC
```

---

## 三、 核心协议与无点云坐标同步规范

### 1. 双端纯目标级实时流（单路应用层预算 `< 5 KB/s`）
- **狗端本地与无线分离**：狗端 SSD 保存完整可读的 `pedestrians.jsonl`（字段规范继承 `v1.1` 三系 `B/G/W` 与 `flu_center_dx_yaw_v1` 几何中心框契约）与 `tracks_summary.csv`；对外仅通过持久无 PTY SSH `stdout` 发送最新紧凑单行 JSON（`targets_v1`，毫米/毫弧度整型量化压缩，**实测 1 人 `180 B/帧`、5 人 `440 B/帧`，10 Hz 仅 `4.4 KB/s`，有线 SSH 往返 RTT 中位 `0.67 ms`**）。
- **无人机 P450 最小兼容增补**：保持原 `P45E v2.1` 默认模式不变，新增可选纯目标启动标志：首包前关闭 `POINTS/RGB/CAMERA_INFO` 大包序列化与外发；在 `lidar_frame` 推理产生 `proposals` 后立即查同扫描末 `FAST-LIO2` 位姿（`T_{O\leftarrow I}` 与 `T_{I\leftarrow U}`），通过 `STATUS` 通道 `key='targets'` 即刻发出本帧原始测量（含首帧 `tentative` 标记，省去原跟踪器二次命中确认带来的 `100 ms` 延迟）。

### 2. 无点云配准的室外实时坐标系同步（`X = T_{W \leftarrow O}`）
定义 `W = map_dog`（狗端地图系），`B = base_link`，`G(t)` 为狗端调平脚下地面系；`O = uav_lio_world`（飞机 FAST-LIO2 `camera_init`），`I = uav_body`，`U(t) = uav_ground_frame`（飞机调平地面系，线上 `T_{O\leftarrow U}(t) = T_{O\leftarrow I}(t) \cdot T_{I\leftarrow U}(t)`）。
1. **起飞基准摆位一键快锁（Takeoff Pose Seed，核心第一步手段）**：
   - 起飞前两机静置，将无人机置于相对机器狗已知摆位（例如狗正前方水平距离 `d` 米、同向水平放置，令地面系间相对变换 $S = T_{G_0 \leftarrow U_0} = [R_z(\psi_0), (d, y_0, \Delta h)]$），静态采样 `1–2 s` 求鲁棒均值，直接锁死两套世界系间的固定刚体变换：
     $$X_0 = T_{W \leftarrow O} = T_{W \leftarrow B}(t_0) \cdot T_{G \leftarrow B}(t_0)^{-1} \cdot S \cdot T_{O \leftarrow U}(t_0)^{-1}$$
   - *(注：必须用地面系链条 $G_0 \leftrightarrow U_0$，实算若误把飞机机身系 $I_0$ 当 $U_0$ 代入会直接产生 `0.556 m` 高程偏差)*。
   - **锁后双端完全自由机动**：$X_0$ 与此后狗和飞机的运动无关！任意时刻狗端目标 $p_{W,dog}(t) = T_{W \leftarrow G}(t) p_G(t)$，无人机目标 $p_{W,uav}(t) = X_0 \cdot T_{O \leftarrow U}(t) p_U(t)$，实时落入同一 `map_dog` 坐标系。
2. **固定锚点实时手动微调与单行人共视微校准**：
   - 支持围绕起飞锚点 $a$ 的 $\Delta x, \Delta y, \Delta z, \Delta \text{yaw}$ 实时滑杆微调（从 $X_0$ 绝对重算，不累乘漂移）；
   - 当单一无歧义共视行人走过带转向/变速轨迹时，后台可用加权 Huber 平面刚体拟合计算小幅残差修正 $D_{\text{auto}}(\Delta x, \Delta y, \theta)$（经留出点残差检验显著改善后方可应用，并支持一键回滚至 $X_0$）。

### 3. 低延迟目标级关联融合（地面站单次融合实测中位 `0.17 ms`）
- **双端独立单调钟映射**：狗端单调钟（`~3150 s`）与飞机时钟分别通过低 RTT `ping/pong` 线性映射至地面站 `host_mono_ns`，时钟不确定度计入时空门限。
- **事件驱动按测量时刻更新**：任一端目标小包到达即刻唤醒融合线程（消除旧 UI `80 ms` 轮询等待）；将早到观测按可靠世界系速度外推至共同测量时刻，在 `|Δt| + ε_dog + ε_uav < 350 ms` 及 XY/Z/马氏距离门限内做匈牙利最优关联与 `W` 系卡尔曼更新（5×5 目标实测耗时中位 **`0.166 ms`**）。
- **严格状态语义**：仅按当帧新鲜实测来源标注 `DOG_ONLY`、`UAV_ONLY`、`CO_OBSERVED`（封堵旧代码 `450 ms` 跨期假共视与无飞机观测时的假 `UAV_BLIND_SPOT`）。

---

## 四、 精简工程目录与三阶段实施计划（Antigravity × Codex）

```text
/home/mrjq311/AirGround/dog_with_amov_Demo/
├── DEVELOPMENT_PLAN.md          # v2.0 联合定稿方案
├── CODEX_ONBOARD_EVAL.md        # 狗端机载实测与目标级融合评估记录
├── contracts/                   # targets_v1.md, frames.md, schema.json
├── configs/                     # dog_onboard.yaml, fusion_hub.yaml
├── onboard/                     # 【部署至狗端 .106 运行】
│   ├── ros_ingest.py            # 系统 Python 3.8 + ROS 1 只读采集 -> 共享内存最新槽
│   ├── inference_worker.py      # 独立环境: 3线程 OpenVINO INT8 PP双半球 / CP对照 + 温控节拍
│   ├── geometry_and_track.py    # 自滤除、站趴地面 G 系状态机、W 系 CV-KF 跟踪
│   ├── local_recorder.py        # 狗端 SSD 异步落盘 (pedestrians.jsonl / tracks_summary.csv)
│   └── target_stream.py         # SSH stdout 紧凑单行 JSON 实时目标发送器
├── uav_patch/                   # P450 无人机可选纯目标直发模式轻量兼容补丁
├── fusion/                      # 【实时目标级空地融合中心】
│   ├── clock_sync.py            # 双端独立单调钟映射与纪元监测
│   ├── takeoff_seed.py          # 起飞摆位一键快锁 X0 + 固定锚点微调 + 共视轨迹微校准
│   ├── association.py           # 事件驱动时间对齐、匈牙利关联与全局 W 系 KF
│   └── joint_runner.py          # 双端 SSH 目标流接入、融合主循环与 fused_tracks.jsonl 记录
├── viewer/
│   └── bev_viewer.py            # 60Hz 轻量实时 2D BEV（可选 3D 线框）空地同图态势界面
├── scripts/                     # deploy_x30.sh, split_quant_pp.py, preflight.py, replay_eval.py
└── tests/                       # 坐标闭环、锚点裁剪、时钟映射、450ms/假补盲反例回归集
```

### 三阶段快速落地分工

| 阶段 | Antigravity 主责 | Codex (`01a28221...`) 主责 | 阶段准出验收标准 |
| :--- | :--- | :--- | :--- |
| **Phase 1**<br>狗端机载实时行人识别与本地数据落盘 | 在 `.106` 建立独立 OpenVINO 推理环境，采集狗端真实站/趴/行走点云校准 INT8 量化集，监测 `.106` 连续运行温升、限频与导航零退化；确认飞机纯目标启动入口 | 实现 `onboard/` 全套进程（共享内存采集、PP 拆图双半球 INT8 + CP 对照、地面状态机、`W` 系跟踪、本地落盘与 `targets_v1` 流）及 P450 纯目标可选补丁 | 狗端本地独立运行实时检出 360° 行人并实时写出 `pedestrians.jsonl` 与 `tracks_summary.csv`（断网可用）；飞机纯目标模式通道 1/2/3 零点云图像字节外发 |
| **Phase 2**<br>起飞一键快锁与双端目标实时同图融合 | 实测起飞摆位距离 `d`、安装偏航与地面控制点，依次组织“双静 → 狗动机静 → 狗静机动”实机联调 | 实现 `fusion/`（双端收包对时、`TakeoffSeed` 快锁与锚点微调、事件驱动 `AssociationPolicy`、`joint_runner.py`）与 `viewer/bev_viewer.py` 60Hz 实时同图界面 | 双端各自检测到行人后，在地面站同一 `map_dog` 坐标系实时同图融合显示（`DOG_ONLY` / `CO_OBSERVED` / `UAV_ONLY`），单方移动时静止行人世界坐标不漂移，通过全部误判反例 |
| **Phase 3**<br>室外双动联调、在线微校准与延迟剖析 | 组织室外双端同时移动、交叉行人与遮挡实测，完成 30 min 热稳态与端到端分段延迟报告 | 实现单共视行人鲁棒平面微校准与回滚、弱网字节预算限流轮转及全链路 `scan_end -> displayed` 分段计时报表 | 室外双动实时目标融合稳定运行；独立控制点 XY p95 ≤ 0.30 m，静止目标伪速度 p95 ≤ 0.20 m/s，完整交付狗端行人数据集与空地融合轨迹数据 |
