# 绝影 X30 × AMOV P450 联合开发技术评审

2026-12-17 · 评审对象 [DEVELOPMENT_PLAN.md](DEVELOPMENT_PLAN.md)（SHA-256 前 12 位 `e0ef812f82d9`） · 供 Antigravity 与 Codex 分工及验收使用

**评审结论为有条件通过。建议先启动 Phase 1 的实机采样与回放。** 保留狗端轻量采集、地面站推理、以 `map_dog` 融合的分层。初版还不能作为冻结版接口契约。以下 P0 必须在各自阶段启用前解决。文中的测量值只覆盖注明的样本，给出的门限是建议起点。

| 优先级 | 对应方案行 | 直接影响和决策 |
|---|---|---|
| P0 · Phase 1 | 12–16、65–67、79、132 | 实机 `/registered_pose` 连续抽查 6 帧时间戳全为 0。选扫描末时刻的 `map → base_link` TF，校验后用同刻 `/odom` 备份。狗端存在不同时间域。先解决时钟映射，再谈双端 350 ms 关联。 |
| P0 · Phase 1 | 59、65–67、171 | X30E 复用 P45E 分帧规则，独立魔数、载荷与能力协商。无线候选话题的 12 帧样本折合约 **2.72 MB/s**，需限制在途帧并按帧龄降档。 |
| P0 · Phase 2 | 74–87、98–116 | 分开真实机身系与归一化地面系。按示例地高，原地图框高了 **0.472 m**。CenterPoint 的本地 yaw 解码与上游 ROS 约定有差异，需版本化纠正。 |
| P0 · Phase 2 | 82–87、172 | CenterPoint 优先做 FP32 基线。PointPillars 原图有 `keepdims` 属性错误和 `PPScatterPlugin` 依赖。已在内存中试通拆图路线。 |
| P0 · Phase 4 | 124–136、174 | 区分固定世界、移动观察者、首帧 UAV 规范系。旧融合器可把 450 ms 时差判为共视，还会在 UAV 从未观测时输出“补盲”。先用回放阻断这两类误判。 |

**核查边界。** 下文 `P/` 指 `/home/mrjq311/AMOV/p450_perception/`，`A/` 指 `/home/mrjq311/AirGround/calibration_system/air_ground/`，`PP/` 指 `P/build_tools/CUDA-PointPillars/`。行号针对本次快照。只读检查源码、模型、旧日志及本机设备，另经 `ssh x30-perception` 查询 ROS master、短时只读接收 TCPROS 消息，在内存中统计。未发布话题、改参数、部署进程或保存实机点云，未连接另外两台 X30 主机或飞机。CPU 验证见第 2–4 节。尚无 RTX 实际推理、室外带宽、导航负载或双机动态精度实测。

## 1. 数据桥、时钟与无线弱网

### 1.1 影响实现的实机测量结果

两路云各取连续 12 帧，按消息字段抽取小端 FLOAT32 XYZI，紧排为每点 16 字节，对 `uint8[N,16].T` 的连续字节做 `lz4.frame.compress` 默认压缩。下表为单独点数据，未含逐点时间、位姿、SSH、重传及 UAV 流量。MB 按十进制计。

| 话题 | 本次字段和帧率 | 点数中位 | 原始 data 约 MB/s | XYZI 压缩字节/帧，中位（范围） | 按 10 Hz 估算 |
|---|---|---:|---:|---:|---:|
| `/lidar_points` | `lidar_link`，step 26，XYZI 偏移 0/4/8/12，tag/line 为 U8@16/17，timestamp 为 F64@18，9.999 Hz | 79,968 | 20.79 | 567,310（558,180–576,648） | 5.67 MB/s，45.4 Mbit/s |
| `/loc_body_points` | `base_link`，step **48**，XYZ 偏移 0/4/8，intensity 为 F32@**32**，另有 normal/curvature，10.0 Hz | 26,656 | 12.79 | 271,802（269,855–273,980） | 2.72 MB/s，21.7 Mbit/s |

- 与紧排 XYZI 相比，压缩节省约 56% 和 36%。把字段删减与无损压缩分开报告。按本样本若链路只给狗端 1.1 MB/s，`loc` 也仅约 4 帧/s，尚未留余量。L65–67 的 1.1 MB/s、75%、CPU <3%、推理 <8 ms 等应改为待测目标。L65 对现有进程 CPU 占比的解读也需注明分母。
- 两路均为小端样本。实现用 `fields/name/datatype/count/offset`、`point_step/row_step/height/width/is_bigendian` 构造带 strides 的 NumPy 视图，验证长度、跳过行填充、过滤非有限点并同步筛选点时。禁止整体 reshape 成四列。原云的 F64 时间未按 8 字节对齐。实际点数比约 3∶1，无法单凭比例认定 `loc` 的采样算法、强度分布或是否已去畸变。记录两路同场景样本比较近身与远距召回。
- `/use_sim_time=false`。一次读到 `/tf` 的 `world → vio_imu` 时间约 1,797,480,846 s，而 `map → base_link`、`/odom`、`/imu/data`、点云约 3,153 s，后者接近狗端 monotonic。即便在同一 ROS master 下也不能共用一个墙钟偏移。抽查 `/registered_pose` 为 `nav_msgs/Odometry`，父系 `map`、child 为空、6/6 时间为 0。**剔除零戳，不以收包时刻补戳。** `/odom` 的父系同为 `map`、child 也为空，不能仅凭话题名把它定义为连续里程计系。
- 原云逐点 `timestamp / 1000` 与秒制 header 对齐，最早时刻等于原云 header，扫描跨度 100.20–100.62 ms。6 组逐帧比对中，末点时刻与 `loc.header`、`odom.header`、定位节点 TF 时间戳均对齐至 ns 取整精度，后两者位姿数值相同。例如原云 3170.905817427 s，末点与三者均为 3171.006379891 s。原云 / loc 的狗端完整接收单调时刻减各自 header 的中位约 108 / 21 ms，二者参考时刻不同。**每次启动复查单位、起末定义和时钟连续性**，保留原 header 和扫描起止。100 ms 误配在 30°/s 转弯、10 m 处仅旋转就可错约 0.52 m。
- `/imu/data` 有样本，frame 为 `imu_link`，需校验外参与方向有效性。ROS 类型表含 `/GPS`，当次发布列表未见它。对 `/fibo_fusion_enu` 和 `/valid_rtk_enu` 的短读各等待约 2 s 均未取到消息。RTK 可选且独立标注来源、龄期、解状态、协方差、ENU 原点及坐标定义，缺测置空，不能阻塞主链。

### 1.2 协议决策与最小线格式

**保留 P450 原样。X30E v1 与 P45E 共用帧结构和解析测试，各自解码载荷。** `P/protocol.py:10–53,70–90` 和 `A/uav_client.py:23–65` 的头是网络序 `!4sBI`，共 9 字节，仅 magic、channel、payload 长度，最大 16 MiB。版本来自 `STATUS/session.connected`（`P/server.py:418–421`），未放在帧头。P45E POINTS 是 `!I + body + JSON`，body 含布局标志和 LZ4 压缩的 ROS 2 CDR1 PointCloud2。布局 1 只对点数据做按字节位置转置。现有发送端依赖 `rclpy`，接收端写死 P45E、CDR1 和 FLOAT32 XYZI（`A/cdr_light.py:38–51,76–84,125–159`）。ROS 1 序列化字节改个 magic 仍解不出来。

| 项目 | 建议冻结为 X30E v1 |
|---|---|
| 分帧 | 头 `!4sBI`，magic `X30E`。0 空心跳、1 POINTS、4 STATUS，保留 2/3。首 STATUS 声明 `version=1, protocol_minor=0, source=dog, session_id, clock_id, capabilities, profiles`。拒绝未知主版本，已协商的可选通道按长度跳过。 |
| POINTS | `!I(body_len) + body + UTF-8 JSON`，body_len 包含 1 字节 layout 和一个完整 LZ4 Frame。layout 0 为紧排，1 为按字节位置转置。v1 基础格式 `xyzi_f32le`，解压恰为 `16*N` 字节。有逐点时间时另协商 `xyzi_dt32le`，每点追加有符号 int32 `point_ns−scan_end_ns`，步长 20。缺少逐点时间时使用基础格式，未知扫描起点填 null。 |
| 随帧元数据 | `session_id, seq, source_topic, frame_id, profile, N, stride, raw_len, header_ns, scan_start_ns, scan_end_ns, clock_id, clock_epoch, recv_dog_mono_ns, map_epoch`，带同刻 `T_map_from_base` 或插值两端带戳 pose、质量和误差。明示 `deskew=unknown/none/done`。独立姿态流可选，缺配对时禁止沿用上帧位姿。 |
| 控制和边界 | 反向使用有长度上限的逐行 JSON，限定 `ping/credit/set_profile/disconnect`，Phase 3 才启用结果回传。stdout 独占二进制，stderr 单独排空。校验长度、字段、有限值、点数、解压上限（例 64 MiB）、EOF 及尾随数据。损坏或半帧超时直接重建会话。 |

建议写纯 Python 3.8 兼容的无 ROS 分帧模块，狗端只带此模块和 ROS 1 采集器。若硬性要求旧客户端直读，则实现真正的 P45E 2.1 CDR1 编码和原通道语义，用 `PacketReader → split_payload → decode_cloud → xyzi` 验证逐字节往返，再加可选元数据。仍要分开狗/机数据源。勿在旧 POINTS 下无协商地换载荷。另注意 `A/uav_client.py:124–145,249–258` 用 `ssh -F /dev/null`、机载专用密钥及调用方式。狗端应保留已配置的 `x30-perception` 别名，显式启动桥接入口，使用非交互、无 PTY、校验主机密钥、关闭重复压缩，避免直接复制飞机启动参数。

### 1.3 弱网下把帧龄管到接收端

`P/server.py:37–67,75–94` 已有按键覆盖待发消息、工作线程单槽，但写入 pipe/SSH/TCP 的旧字节仍会先到。`A/uav_client.py:197–241,274–308` 在读取循环中同步解压和解 JPEG，更新快照后仍在同一线程调用 packet sink，10 s 无字节超时无法发现持续到达的积压。旧 `P/logs/codec-final-retest.jsonl:2` 曾记载 9.35 Hz 同时估计 LiDAR 延迟 p95 达 1240.6 ms，时钟探测也有抖动。该历史记录只说明有必要同时测帧率与帧龄。[TCP 的有序字节流语义](https://www.rfc-editor.org/rfc/rfc9293.html#section-2.2)决定应用层不能越过缺失字节读取下一帧。

1. ROS 回调 `queue_size=1`，`buff_size` 按最大消息留足（可从 4–8 MiB 试），只交换最新引用。每次接收分配 seq，单列 ROS 源序号。位姿用独立有界环形缓冲区。编码线程在有发送额度时取最新，压缩前后检查年龄，慢盘、UI、推理各用独立有界队列。记录被替换的 seq。不要在回调中等 TF、压缩或写 SSH。
2. 从 **1 个在途完整云 + 1 个可覆盖候选** 起步。接收端读完完整包、检查元数据后即 ACK/归还额度，包括主动丢弃的旧包。不要等推理。用覆盖式累计 ACK，按 `session_id+seq` 去重。若 RTT 加发送时间超过 100 ms，评估 2 个额度或降频。处理短写，已写过部分的帧只能写完或关闭整条数据连接。不可在半帧中间换新帧。
3. 接收线程始终排空 stdout/stderr、增量分帧、更新控制消息。完整压缩云只留最新，解压前、推理前、出结果前分别检查同步质量、序号及截止时刻。例如以扫描末为起点，>200 ms 不入实时检测，>300 ms 不发实时结果。离线保留原时序并标记原因。无可靠对时时只许本地预览、记录，不能用接收时间伪装新鲜。
4. 优先保位姿、时钟和状态。按 1–2 s 窗口评估 ACK 吞吐、帧龄 p95、丢弃率、写阻塞与双端合计流量。建议负载低于可用吞吐的 60–70%，持续超限就从 raw 转 loc，再限 ROI/体素、10→5→更低 Hz，稳定约 10 s 后逐档恢复。源/参数变化打标、清叠帧并复核阈值。长时间无完整新帧（如 1 s）停止发布、超时关闭数据进程、指数退避重连。新会话清空残包和额度，禁止追发缓存。
5. 若控制往返也受影响，分离小消息和大云到**两条独立 TCP 连接**，禁用 SSH ControlMaster 复用，仍需限制共享无线链路总负荷。若实测尾延迟仍超标，再考虑 [QUIC DATAGRAM](https://www.rfc-editor.org/rfc/rfc9221.html) 分块，含帧号、块号、总块数、校验、MTU 预算、限速与到期整帧丢弃。先评估整帧成功率和狗端新增依赖。

### 1.4 对时协议

- 逐源保留传感器原时间、狗端/机端接收单调时间、地面站接收单调时间及映射后的采集时间。X30 用地面站发/收 `t0,t3` 和狗端单调收/发 `t1,t2`，估算 `RTT=(t3−t0)−(t2−t1)`，拟合低 RTT 样本的 `host_mono ≈ a·dog_mono+b`，初值 `b=((t0−t1)+(t3−t2))/2`。单独核验传感器到狗端单调钟的关系，不能把扫描或发布延迟当时钟偏差。时钟不确定度计入关联门限。
- P450 `P/server.py:371–373` 返回 `time.time_ns()`。`A/uav_client.py:68–108,189–195` 用最小 RTT 样本映射，失败会回退到到达时间且同步标志为假。不能照搬给狗端约 3,000 s 的时间戳。分别映射至同一地面站单调时间线。时钟回拨、重启、残差越界时更换 epoch 并清缓存。同步失效、姿态失效、地面失效分别记原因。

## 2. 点云预处理与 RTX 5060 Ti 推理路线

### 2.1 先用单帧验证坐标变换

`P/pointcloud_prep.py:38–69,80–144` 的 `GroundCloud` 在 0.5–6 m、Z 为 −12 至 0.1 m 的区域取最低显著 5 cm 峰，有历史后每次最多更新 5.6 cm。缺测仍沿用旧值，`floor_valid` 只描述 1 s 内有无更新。历史帧只补 yaw、各减旧地高，默认裁掉高于 2.15 m 的点。直接复用会把沟底当脚下地面、在起趴时滞后，行走时还会留下重影。

| 环节 | 建议实现 | 退化处理 |
|---|---|---|
| 自滤与调平 | 先按 TF 把每路点放入真实 `base_link`。固定躯干用保守硬掩膜，腿按站/趴、关节或分区软掩膜处理，保存剔除量。L75 大盒可能抹掉贴身人的腿。用同刻姿态提取重力方向，保留机头水平朝向。 | 姿态超时、外参未知、四元数异常或高动态加速度时，禁用不可信 IMU 校正。验证 map 的竖直轴，不能把机身姿态与地面法向混用。 |
| 地面候选 | 在 0.7–5 m 内分扇区和距离格取低分位，排除机身、已知动态和孤立低点，按物理高度先验拟合 `z=ax+by+c`，用 RANSAC 加鲁棒重估。记录支持格数、方向覆盖、内点率、MAD、坡度与创新量。 | 草尖/台阶/沟沿出现多层时优先跨扇区连续且接近支撑面的解。只有单侧或单簇支持时降级。站趴高度作先验，勿硬编码唯一峰。 |
| 站趴转换 | 建议首版 `VALID → HOLD → INVALID`。稳定时按真实 dt 平滑。连续 2–3 帧高支持新高度并有姿态/几何佐证时快速重置，清叠帧。 | 低置信短持如 0.2 s，增大不确定度、退单帧，超时只预览原云，停止依赖地高的检测、独立几何补检及融合。地高、姿态、全局定位分别判定，单独缺 map 位姿仍可输出合格局部框。 |
| 坡面与草地 | 调平后只减原点地高 `c`，维持直立框刚性。另存局部地高函数或高度栅格，脚底门限改为 `zc−dz/2−ground_local(x,y)`，两项须同系。 | 10° 坡上 5 m 高差约 0.88 m。关闭室内限高，改局部离地高筛选。禁止把整坡拉平成水平后又用一个 SE(3) 还原。对超出网络 Z 范围的区域记录覆盖不足。 |

`P/fusion_tracker.py:115–156,208–220` 的几何补检实际在 0.35–5 m、Z 0.15–2.05 m，严格聚类还判低点高度，网络框有脚底 −0.38 至 0.58 m 限制。L89 改至 0.6–4.5 m 属新参数。建议邻近人、腿影、草丛、细杆按来源分开评测，聚类标弱观测，不给无证据的朝向。

**运动补偿。** 用 `T_A_from_B` 表示把 B 坐标变到 A。先对 raw 按点时或小时间片做扫描内去畸变，再对扫描间做 SE(3) 补偿。已去畸变的 loc 只做帧间补偿，状态未核实时先单帧，通过转弯时墙面厚度/双边重影比较确认。对同一连续局部系 D，旧点到当前机身的变换为

```text
p_Bref = inv(T_D_from_B(t_ref)) · T_D_from_B(t_i) · T_B_from_sensor · p_sensor
p_Gref = T_Gref_from_Bref · p_Bref
```

全窗只用当前调平与地高一次。用时间包围的平移线性插值和四元数 SLERP，设最大间隔、等待截止和 reset 检查。可借鉴 `P/lio_bridge.py:156–174`。当前 `/odom` 只有验证连续的片段可充当 D。不得跨重定位、时钟跳变、过长间隔、源切换拼帧。比较 1/2/3 帧与约 0.2 s 最大跨度，动目标区优先当前点，旧帧数量由时长限制。扫描内的有符号点时与网络的非负帧龄是两个字段。统一内部列 `[x,y,z,I_raw,age_s]`，`age_s=t_ref−t_sweep`，当前帧为 0。框内点数默认只数当前帧。

### 2.2 环境与执行顺序

- 本机 `nvidia-smi` 确认为 x86_64 上的 RTX 5060 Ti，计算能力 12.0、显存 8151 MiB、驱动 595.112.07。当前 `/usr/bin/python3` 的包元数据未见 torch、ORT 或 TRT，`P/export_env` 是 torch 2.5.1+cpu。方案中的 2.9.1+cu128 应明确**实际解释器路径**。在目标环境记录 `sys.executable`、torch/CUDA/cuDNN 版本、设备能力、编译架构列表，做实际 CUDA 张量、卷积和模型预热。检查 [PyTorch 2.9.1 cu128 发行组合](https://pytorch.org/get-started/previous-versions/#v291) 和 [NVIDIA 设备能力表](https://developer.nvidia.com/cuda-gpus)。
- `P/centerpoint.py:62–97`、`P/models.py:157–173` 绑定机载库和计划文件。当前副本的模型/构建目录没有对应 `libp450_centerpoint.so`、`libp450_pillar.so` 或模型 `.plan`。机载构建证据为 `P/build_tools/build_jetson_engines.sh:5–9,27–35` 的 aarch64 检查和 sm_87、`PP/CMakeLists.txt:22` 的 87、`P/logs/centerpoint-rpn-ln-profile.log:48–54` 的 Orin。禁止拷用旧产物或仅改文件名。重用 ONNX、参数和算法测试。
- **第一条落地路线**为 PyTorch CUDA 做体素化、scatter 和后处理，标准 ONNX 子图用 ORT CUDA EP，先 FP32 禁用 TF32 形成数值基线。优先验证 CUDA 12.8、cuDNN 9、支持目标 Python 的固定 wheel，例如 [onnxruntime-gpu 1.23.2 的 Linux x86_64 包](https://pypi.org/project/onnxruntime-gpu/1.23.2/#files)。这是候选版本，需实机验核。按 [ORT CUDA EP 兼容表](https://onnxruntime.ai/docs/execution-providers/CUDA-ExecutionProvider.html) 选 CUDA 12 构建，避免盲装默认最新版、CPU/GPU 包并存或混入系统另一套 cuDNN。
- 先导入 torch 加载依赖，再创建 CUDA EP 会话。指定 device、同一 `user_compute_stream`，用 I/O Binding 绑定连续 GPU 张量，维持缓冲区寿命。检查 session 实际 providers、逐算子 profile、拷贝和输出，允许小型形状计算落 CPU，主干卷积/归一化回落或无可用 kernel 必须报错。把 GPU 同步计时、CPU 排队、预后处理和扫描末到出框分别统计。
- **第二步只优化证实的瓶颈**。在本机按 [TensorRT 支持矩阵](https://docs.nvidia.com/deeplearning/tensorrt/latest/getting-started/support-matrix.html) 选支持 sm_120 的组合，从校验过的子图重建 FP16 引擎，固定 head，encoder 用 N 的 min/opt/max profile（1/实测典型值/64000）。缓存键包括 ONNX SHA、图变换、精度、profile、GPU、TRT/CUDA 版本。先串行同批回放，记录工作区、峰值显存与 OOM 降级，再决定是否双模型并发。8 GB 显存下不要一开始常驻四组会话。

### 2.3 CenterPoint 主线

1. `P/models/centerpoint_short_range/ml_package.param.yaml:4–19,30`、`P/centerpoint.py:143–169` 和 `P/build_tools/centerpoint_kernels.cu:9–61,85–91` 是输入契约。取列 **0,1,2,4** 即 XYZT，原实现最多 250,000 点。半开范围 `[-51.2,51.2)² × [-3,5)`，体素 `[.16,.16,8]`，最多 64,000 柱。每柱先留最多 32 点，再算有效点均值。10 维为 `[XYZ,age_s,XYZ−mean,XYZ−voxel_center]`，体素中心 Z=1，padding 十维全零。确定截断顺序，记录溢出率，避免旧帧占满近场。空柱集直接返回空检测。
2. 本次静态检查 encoder（SHA 前缀 `2226334c931a`，opset 13）输入 `input_features[N,32,10]`，输出 `pillar_features[N,1,32]`，仅 `squeeze(1)`。清零后按 `y*640+x` 散射到 `spatial_features[1,32,640,640]`。两版 head 按 640×640 输入推断得到输出 `heatmap/reg/height/dim/rot/vel`，通道 5/2/1/3/2/2，空间 **160×160**，不可按复用的符号 H/W 预分配成 640×640。三张 ONNX 图通过 full_check。
3. 先用清单指定的原头 `pts_backbone_neck_head.onnx`（`c41d509c6523`，opset 13）作对照。候选 `_ln.onnx`（`899c96a3b3ff`，opset 17）融合 17 处 LayerNormalization，见 `P/build_tools/optimize_centerpoint_onnx.py:11–49`。旧 `P/logs/upgrade-offline-models.json:1–45` 存在计数一致、最近中心相差 0.142 m 的样例，不能以计数代替逐框回归。
4. `P/centerpoint.py:28–58` 按五类 argmax 和 logit 阈值取行人索引 4，最多 512 候选，XY 步长 0.64 m 加回下界，score 用 sigmoid，Circle-NMS 半径 0.5 m、至多 128 框。类别名为 `BICYCLE`，接入层再映成 `cyclist`。`has_twist=false`，不可把 vel 当世界速度。清单 0.35、`P/settings.py:15` 的 0.28 与 `P/server.py:326–337` 的候选门槛 `min(0.18,conf)` 分开记录。角度修正见第 3 节。

### 2.4 PointPillars 对比线

**原图不能直接交给普通 ORT。** 正确资产 `P/models/pointpillar.onnx`（19,342,067 字节，SHA 前缀 `b48eada79419`，opset 11），`PP/model/pointpillar.onnx` 当前只是 Git LFS 指针。用 ONNX 1.17.0 实际检查，首错为 `ReduceMax_166.keepdims` 应为 INT，实际 INTS[0]。修复后报告 `PPScatter_0` 的 `PPScatterPlugin` 未注册。来源见 `PP/tool/modify_onnx.py:130–138`、`PP/src/pointpillar/pointpillar-scatter.cpp:37,72–90,313`。

| 操作顺序 | 具体约束 |
|---|---|
| 在派生副本修图 | 将 keepdims 改为标量 0，将张量 `333` 陈旧的 `[10000,1,64]` 元信息同步为 `[10000,64]`。按哈希和拓扑找插件前后边界，勿跨版本硬编码节点号。 |
| 拆图并外置 scatter | 用 `onnx.utils.Extractor` 取 `voxels[10000,32,10] → 333`，再取 `391[1,64,496,432] → cls_preds/box_preds/dir_cls_preds`。两段在内存中均通过 full_check。中间用 PyTorch 按 INT32 `voxel_idxs=[batch,z,y,x]`，仅把前 `voxel_num[0]` 个有效柱写到清零 NCHW BEV。跳过补齐项，保护 (0,0) 真柱。输出均为 NHWC `[1,248,216,18/42/12]`。 |
| 点与柱 | `P/models.py:192–216` 对 s=±1 分别取 `s*x≥−.4`，输入 `(s*x+.4,s*y,z−1.73,sqrt(clip(I_raw,0,255)/255)*.55)`。强度只转换一次。范围 `[0,69.12)×[−39.68,39.68)×[−3,1)`，体素 `[.16,.16,4]`，432×496，每柱 32 点，最多 10,000 柱，十维同上但第 4 维换强度。见 `PP/p450_pillar.cpp:28–42`、`PP/src/pointpillar/lidar-voxelization.cu:98–116,186–245`。 |
| 后处理 | 按 `PP/src/pointpillar/lidar-postprocess.cu:70–129,464–481` 仅取行人锚 2/3、类别 1，复刻端点式锚网格、方向 bin、旋转 BEV NMS（默认 0.20）。还原 `x=s*(x'−.4), y=s*y', z=z'+1.73`，后向 yaw 加 π 再 wrap。跨半球按分数去重，XY <0.35 m 且高度中心差 <0.45 m 视作重复。 |

<details>
<summary>复现 PointPillars 内存拆图与静态检查（在 P/ 下使用 export_env 的 Python 和 ONNX 1.17.0）</summary>

```python
import hashlib
from pathlib import Path
import onnx

raw = Path("models/pointpillar.onnx").read_bytes()
assert hashlib.sha256(raw).hexdigest() == "b48eada794191301b1255a327542b772152fd9a9364b2c7c184e11e58bcbf517"
model = onnx.load_from_string(raw)
nodes = {node.name: node for node in model.graph.node}
reduce_max = nodes["ReduceMax_166"]
attr = next(a for a in reduce_max.attribute if a.name == "keepdims")
attr.CopyFrom(onnx.helper.make_attribute("keepdims", 0))
scatter = nodes["PPScatter_0"]
assert scatter.op_type == "PPScatterPlugin"
before, after = scatter.input[0], scatter.output[0]
v = next(v for v in model.graph.value_info if v.name == before)
v.CopyFrom(onnx.helper.make_tensor_value_info(before, onnx.TensorProto.FLOAT, [10000, 64]))
extractor = onnx.utils.Extractor(model)
encoder = extractor.extract_model(["voxels"], [before])
head = extractor.extract_model([after], [o.name for o in model.graph.output])
for graph in (encoder, head):
    onnx.checker.check_model(graph, full_check=True)
```

</details>

**已做 CPU 复验。** 用仓内 OpenCV DNN 5.1.0 在内存执行拆出的两段，NumPy 完成散射，按 `P/build_tools/verify_upgrade_models.py:20–29,74–79` 处理 `PP/data/000000.bin`。3,397 有效柱，前向 NMS 前最高分行人中心约 `(8.7232,−1.8470,1.0623)`，分数 0.740，与旧日志 L78–88 的首框中心差约 2.8 mm。旋转 180° 后走后半球，中心 XY 变号且 Z 保持。该样本支持拆图可行性，尚未验证完整 NMS、全场景精度或 RTX 延迟。若以后保留原图插件，需另行适配本机 TRT 插件 API、CUDA 架构和加载顺序。

## 3. 统一 3D 框契约

### 3.1 各处实际语义

**统一输出为几何中心 `[cx,cy,cz,dx,dy,dz,yaw]`。** 位置和尺寸单位 m，尺寸是框局部 XYZ 三轴**全长**，不按大小排序。右手系，水平局部坐标 X 前、Y 左、Z 上，地图轴服从 map 定义。yaw 是框局部 +X（dx 轴）从所在系 +X 朝 +Y 绕 +Z 的弧度，序列化到 `[−π,π)`。直立框底 `cz−dz/2`。仅对明确声明底面中心的外部输入加一次半高。score、类别、来源和速度单独存。两端平滑按模 π 的轴差进行（`P/fusion_tracker.py:281–283`、`A/object_fusion.py:352–354`），不能用框朝向代替行走方向。

| 链路 | 源码证据与适配 |
|---|---|
| CenterPoint | `P/centerpoint.py:41–50` 直接以 height 作中心 Z，`(dx,dy,dz)=exp(dim)[1,0,2]`。本地直接返回 `raw=atan2(rot[0],rot[1])`，存在下述方向问题。 |
| PointPillars | `PP/src/pointpillar/lidar-postprocess.hpp:34–68`、同名 `.cu:91–129,481` 先算 `za=anchor_bottom+dza/2`，再算 `zc=tz*dza+za`。行人尺寸 `exp(tdim)×[.8,.6,1.73]`。结构体名 `w,l,h` 实际顺序就是 dx,dy,dz，`PP/p450_pillar.cpp:57–64` 原序透传。不要再交换、再加半高或套用 CenterPoint 的角度修正。 |
| P450 跟踪与传输 | `P/fusion_tracker.py:22–23,54–55,150–155,217–219,290–297` 按中心绘角点、算脚底，`l,w,h` 对应 dx,dy,dz，`track.box` 为七元加 score。几何聚类 yaw=0 是占位，建议标 `yaw_valid=false`。 |
| AirGround | `A/object_fusion.py:22,96–104,290–309` 对 P45E 取前七元，分数取 `track.score`，类别行人用 `person`。`A/registration.py:47–61` 的静态掩膜和 `A/gl_map_view.py:95–105` 的角点、顶面及 dx 箭头一致。`yaw_transform(yaw_deg=...)` 参数单独用度，须在调用边界转换。 |

### 3.2 CenterPoint 的 yaw 需在解码处纠正

[Autoware 后处理核](https://github.com/autowarefoundation/autoware_universe/blob/main/perception/autoware_lidar_centerpoint/lib/postprocess/postprocess_kernel.cu#L113-L135)先取网络角，[ROS 消息转换](https://github.com/autowarefoundation/autoware_universe/blob/main/perception/autoware_lidar_centerpoint/lib/ros_utils.cpp#L49-L57)另做 `yaw_ros=wrap(−raw−π/2)`。本地直接把网络角交给绘图和跟踪。上游 main 未必与权重发布版本相同，因此额外做了转向验证。

用仓内 torch 2.5.1 CPU 按 ONNX 节点逐算子复算 encoder 与两个 head，FP32、单帧、`z+=1.73, age=0`。选 `PP/data/000008.bin` 的 CAR 通道非方形目标以区分长短轴（现有行人接口本身未开放 CAR）。原中心 XY 约 (14.84,−1.10)，尺寸约 (3.963,1.631,1.460)。输入绕 +Z 旋转 +30° 后重新体素化，逆旋中心约 (14.78,−1.10)。两个头在下述精度下结果一致。

| 读法 | 原角 → 旋转后角 | 角度变化 | 同一预测中心和尺寸下的框内点数，原帧 / 旋转帧 |
|---|---|---:|---:|
| 本地 raw | −71.8° → −103.5° | −31.7° | 191 / 164 |
| ROS 转换后 | −18.2° → +13.5° | +31.7° | 706 / 707 |

建议狗端在 **CP 原始 head 解码后、跟踪前** 转一次，和 PP 一起进入 `box_convention=flu_center_dx_yaw_v1`。保留 `decoder_version`、原角与朝向可信度。该实验支持长轴与转向符号，未验证相差 π 的前后朝向。P450 旧 `tracks_3d` 可能已混合几何框、跟踪平滑和自运动旋转，只凭 `source=lidar` 无法逆推原模型。不能在地面站对所有旧轨迹统一取负或加 π。过渡期保留中心，标朝向未知，避免用方向作匹配拒绝依据，优先取可靠来源的形状。后续在机载解码端同步修正并公告版本，回放按来源版本处理，禁止二次修正。

### 3.3 真实机身 B、归一化地面 G 与地图 W

定义 B=`base_link`，G=`dog_ground`（重力调平，沿机头水平投影，原点在机身原点正下方估计地面），W=`map_dog`（本会话狗端 ROS `map` 的别名，不额外发布同名 TF）。令 `c=z_floor_level` 为调平后原点处地面 Z，通常为负。

```text
T_G_from_B = [R_level_from_B, (0,0,−c)]
T_W_from_G(t) = T_W_from_B(t) · inv(T_G_from_B(t))
center_W = R_W_from_G · center_G + t_W_from_G
u_W = R_W_from_G · [cos(yaw_G), sin(yaw_G), 0]
yaw_W = wrap(atan2(u_W.y, u_W.x))
```

先验证 G 和 W 重力一致。仅剩偏航时可保持尺寸与直立七元框。`transformed_box` 只投影旋转后的方向向量，无法精确保留倾斜框。真正的 `box_base` 如有需要，存 `center_xyz + size_xyz + quat_xyzw` 或变换后的八角点。合成测试中，方案尺寸的框绕 X 倾斜 18°，仅保留 yaw 重建角点，与直接变换角点的最大差约 0.30 m。

**修正 L98–116。** 以示例 yaw=0.241 rad 为准，横滚俯仰取零，机身地图平移 (3.42,−1.18,0.02)。`c=−.472` 时，地面框中心 .86 m 对应机身 Z=.388 m、地图 Z=.408 m。若 .86 m 真是机身 Z，则脚底悬在估计地面上方 .462 m。示例四元数只保留两位，落盘应保留足够精度且以单位四元数为准。以下为**合成示例**，多行仅为易读，实际每帧一行。

```json
{
  "schema_version": 1, "session_id": "demo", "seq": 142, "map_epoch": 1,
  "clock_id": "dog_sensor", "clock_epoch": 1, "scan_end_ns": 3171006379891,
  "capture_host_mono_ns": 8421332000000, "receive_host_mono_ns": 8421411000000,
  "sync_valid": true, "pose_valid": true, "floor_state": "VALID",
  "world_frame": "map_dog", "local_frame": "dog_ground", "z_floor_level_m": -0.472,
  "T_map_from_base": {"xyz_m": [3.42,-1.18,0.02], "quat_xyzw": [0,0,0.120208597,0.992748656]},
  "T_ground_from_base": {"xyz_m": [0,0,0.472], "quat_xyzw": [0,0,0,1]},
  "box_convention": "flu_center_dx_yaw_v1", "decoder_version": "cp_ros_v1",
  "pedestrians": [{
    "track_id": 7, "category": "person", "source": "lidar", "score": 0.84,
    "observation_host_mono_ns": 8421332000000, "predicted": false, "yaw_valid": true,
    "box_ground": [6.25,1.40,0.86,0.68,0.66,1.74,-1.32],
    "box_map": [9.15523,1.67125,0.408,0.68,0.66,1.74,-1.079],
    "velocity_map_xy": [1.12,-0.15], "speed_mps": 1.13,
    "dog_range_m": 6.405, "dog_bearing_deg": 12.626
  }]
}
```

保留初版的模型、RTK、点数和耗时信息，另存 `profile`、数据源、同步误差、pose/floor 龄期及质量、观测与滤波状态的时刻、模型 SHA 和参数版本。无效可空字段用 `null`，严格 JSON 禁止 NaN。缺姿态不输出伪地图框或伪零速。明确区分原始检测、狗端跟踪、全局融合 ID，融合结果另写 `fused_tracks.jsonl`。空检测也写一行，丢帧另记 seq 区间和原因。

**几何回归。** 本次用 `height=.87, dim=log([.6,1.2,1.74]), rot=[1,0]` 调用本地解码得到 Z=.87、尺寸 (1.2,.6,1.74)、raw yaw=π/2。对同一已给角度，P450 与 AirGround 角点误差 <1e−12 m，掩膜长短轴和上下边界一致。这验证了消费端契约，网络角转换由上面的旋转实验单独验证。PP 假推理前向 yaw=.3、后向约 −2.842，Z 均还原。加入 ±π 边界、非对称框、地面到底面中心转换、倾斜八角点以及 G→W→G 往返测试。

## 4. 从静止车辆改到双端移动

**最小改法是把三件事拆开。** 固定地图参考由 `MapReference` 提供，随时刻变化的狗姿态由 `DogPoseBuffer` 提供，地图框转狗相对距离和方位放入展示/回传适配层。首版在 Demo 的 `joint_runner` 组合现有组件，保持车端入口、默认行为和旧录制兼容。仅把 `VehicleStaticReference` 改名、改为每帧刷新，或打开 `stationary` 都无法解决时空问题。

### 4.1 保留配准引擎，明确锁的是什么

定义 O 为机载 `uav_lio_world`，U(t) 为当前 `uav_ground_frame`，C 为首个满足条件的 U(t₀)。`A/registration.py:181–194,197–228,485–503,556–559` 的实际链条是

```text
T_O_from_U(t) = T_O_from_body(t) · T_body_from_U(t)
B0 = canonical_from_odom = inv(T_O_from_U(t₀)) = T_C_from_O
A0 = alignment.matrix = T_W_from_C
T_W_from_O = A0 · B0
T_W_from_U(t) = A0 · B0 · T_O_from_U(t)     # add_uav 的有效返回值
```

- `P/lio_bridge.py:189–216`、`P/server.py:259–293` 已把旧检测中心和方向表达在**当前云 U(t)**，并保留 `observation_stamp_s`。直接以当帧 `add_uav` 返回值送 `uav_observations`。不要再次套 FAST-LIO、用旧位姿再变一次或把 A0 直接保存成 `T_W_from_O`。空间表达时刻与原始观测时刻应分存。`A/object_fusion.py:295–308` 已用 `capture_monotonic + observation_stamp_s − cloud_stamp_s` 恢复观测时刻。
- `registration_cloud=true`、`odom.valid`、未退化、同 reset、有效时间映射及首帧 `floor_valid` 是启动条件。实装 `P/lio_bridge.py:122–130,176–187` 对 frame 后缀、父子系和云/里程计同戳有要求。记录拒收原因，不能因有云就假定具备配准数据。移动模式禁用无里程计单位阵回退。
- 若外部给定 `T_W_from_O_seed`，送引擎的初值是 `T_W_from_O_seed · inv(B0)`。若实测“狗前同向”给的是当刻相对位姿，先构成 `T_W_from_U(t)=T_W_from_B(t) · T_B_from_U(t)`，再右乘 `inv(B0 · T_O_from_U(t))` 得 A0 初值。两端必须同时刻。手调转角应绕所选锚点，不能绕遥远地图原点。
- 现有 P45E 元数据没有 UAV GPS/航向（`P/server.py:284–293,406–421`）。RTK 路径需补两端共同 ENU 原点、高程基准、天线杆臂、航向零轴与正向、时间映射、质量及 `T_W_from_ENU`。一个位置点无法确定 yaw，需可靠航向或足够基线的配对轨迹。几何稀疏、重复立面、风动树冠应允许拒锁。

### 4.2 按文件拆改

| 文件与行号（相对 A/） | 现有依赖 | Demo 首版落点 |
|---|---|---|
| `registration.py:64–178` | `VehicleStaticReference` 累积默认 6 帧未做自运动补偿的云，拟合一次地平面并固定 `world_from_lidar`，裁 Z 至 [−.08,3.6]。射线起点固定，`potentially_visible` 使用前向楔形，ready 后停止更新。 | `MapReference` 取版本化 `/cloud_map` 局部快照或把每帧静态点按各自 pose 变到 W 再累积。提供 `ready,target,tree,normals,potentially_visible`。以实际地图覆盖与多视点观测评估可见性。狗端当刻遮挡另算。大地图单独分块/离线缓存，避开实时云连接。 |
| `registration.py:244–250,253–321,343–369,422–437` | 现有为重力约束 yaw 扫描、XY FFT/BBS 和 point-to-plane ICP。没有现成 GICP/FPFH。默认搜索 X [−15,20]、Y [−15,15]，依赖绝对 Z>.18 和 ≤3.6 的筛选，grid 各轴限 350 格，ICP 评估也依赖绝对高度与可见域。 | 注入 `matcher`。围绕可信初值将目标和源变到公共水平局部系，按相对地高过滤、裁重叠 ROI，求解后还原到 W。0.10 m 细层目标每轴留在 35 m 以内并检查格数。提供 initial 会跳过全局 BBS，初值不够准时先做有界多假设搜索。地形变化大时连 ICP 的 non_floor 评分一起改。 |
| `registration.py:455–562` | 可注入 reference、matcher。后台单任务，正常锁定后仍会复核及平滑，失配重定位，失去有效位姿约 .65 s 后退化。`forced` 会跳过再次匹配。 | 参考快照只读，按 map 版本、UAV reset 和 generation 拒绝过期结果。保留残差、内点率、最小特征值和多解检查，另报独立控制点误差、对齐龄期及修正量。强锁只用于明确标记的诊断显示。 |
| `object_fusion.py:13–22,52–104,224–229` | `GlobalTarget.distance_m`、`bearing_deg` 直接按世界原点算。角色、徽标、相机投影含车辆语义。 | 轨迹始终留在 W。增加 `relative_metrics(target_W, dog_pose_at_eval)`，在 Demo 展示对象里提供狗相对量和新角色。原车辆属性保持原意。 |
| `object_fusion.py:114–132,269–317,404–500` | 无观测速度字段，输入时效、跨端时差、Z 门限各自写死，先配对后外推。 | 新设可配置关联策略和观测时间对齐层。可复用 `assignments`、`transformed_box`、`uav_observations`。保持原始观测时间、来源与协方差，详见下节。 |
| `runtime.py:53–78,96–153,186–197,226–265` | 注入 registration 后，回放仍重建静态参考和 fuser。切 runtime 重建车端采集器，录制未存动态位姿及弱观测，进度读 `frames/pending`。coarse 写死 x=1，adjust 在世界系左乘。 | Demo 单独创建 live/replay 共用的组件工厂与 `DogSample`，替代 `vehicle_inputs.py:24–51,231–303` 的 AT128/QT128 和车端相机依赖。以地图覆盖、有效位姿和时钟质量报告就绪。若之后合回主工程，再引入工厂和策略参数，默认沿用旧车端。 |
| `runtime.py:362–425,431–454` | 只在 ready 前加车云，刚就绪时一次入图。强弱框、前景同用固定 `reference.world_from_lidar`。锁仍在而新帧无有效变换或失同步时，`_last_uav` 可能残留。 | 云、强弱观测及图像各按自身时间查姿态。已有 `box_map` 直接进 W，原始云用 `T_W_from_B(t_cloud)·T_B_from_lidar`。相机用 `T_cam_from_lidar·inv(T_W_from_lidar(t_img))` 并对齐目标时刻，缺标定关闭。新帧无效立即清相应缓存，未到新帧只允许有时限的预测。 |
| `voxel_map.py:166–172,200–245,267–276`、`gl_map_view.py:50–63,92–106`、`page.py:669–675` | vehicle 位被保护并优先保留，显示固定车体、扇区、原点距离圈，表格直接读旧属性。 | 区分固定底图、滚动静态层和瞬时前景。禁止逐帧把移动狗云全部写作永久 vehicle 点。显示狗位姿、两端轨迹、局部地高和随狗移动的距离圈。同步改角色颜色、过滤和表格。 |

狗相对距离定义为重力水平面距离。在同一评估时刻，`d_xy=Rz(−yaw_dog)·(p_target,W−p_dog,W)_xy`（取旋转的 XY 子块），`dog_range_m=norm(d_xy)`，`dog_bearing_deg=degrees(atan2(dy,dx))`，左正。缺姿态置空，原点重合时方位为空。用例为狗在 (10,5)、朝 +Y，目标 (10,7)，期望 2 m、0°。世界速度由带原观测时刻的 W 位置估计，禁止直接旋转相对速度当世界速度。

### 4.3 关联与三态的两处实际误判

以下在 CPU 内存直接调用现有类，输入框相同、类别 person、置信度 .95。

| 最小复现 | 现状 | 修后断言 |
|---|---|---|
| 新 fuser，狗 t=1.00、机 t=1.45、now=1.45 | 返回 `CO_OBSERVED` | 原始时差已超过方案限制，不得判共视 |
| 新 fuser，t=1.00 只有地面 lidar，t=1.60 两端空 | 返回 `UAV_BLIND_SPOT`，两条来源均为 None，predicted=true | 只能无来源预测或隐藏，UAV 观测数始终为 0 |
| `VehicleStaticReference().potentially_visible([[-2,0,1]])`（NumPy 输入） | False | 依据地图覆盖与观测位置判断，不能按地图 X 正负拒绝 |
| `grid([[0,0,1],[35.1,0,1]],.10)`（NumPy 输入） | 抛出“配准点云超出室内体素搜索范围” | 大图入口分块或选 ROI，越界时显式降级，不使主循环退出 |

1. **先判时间，再对齐，再关联。** `observation_pairs` 默认 .35 s，实际 `update` 强强、强弱传 .55 s，弱弱 .45 s，入口允许年龄 −.05 至 .65 s。行人强匹配 XY ≤1.2 m、Z <1.15 m。把所有路径统一配置，按方案采用严格 `|Δt| + 双端时间误差预算 < .35 s` 上限，另限各自帧龄。仅有可靠 W 速度时把较早观测外推至较晚观测时刻，再建匈牙利代价矩阵。无速度先用更小时间窗（如 100 ms）。纳入位姿、地面、配准与速度误差，超限拒配。调宽至 1.5 m 前先测密集交叉时的 ID 误关联率。
2. **保留原观测证据。** `group` 现仅对中心做逆方差加权，形状优先取 modality 含 lidar 的地面框。仅已有轨迹匹配后、偏差 >.02 s 才使用轨速二次分组。新策略须关闭这次重复外推。若仅包一层旧 `update`，内部仍会用 .55 s 重新配对。建议在 Demo 把配对和轨迹更新拆开，或向上游提取可选 `association_policy`，不要只改函数默认值。融合速度先交由全局 KF 从 W 位置估计。两路有独立、可信的速度及协方差后再融合速度。
3. **不要重复计量。** `P/fusion_tracker.py:290–315` 的局部速度主要补 yaw，`move_tracks` 更新中心/朝向却沿用原 vx/vy。按 `source, epoch, track_id, observation_stamp` 去重，过滤上游 predicted。狗端优先给融合器未平滑观测和可选 local_id，避免把 KF 预测当独立实测。`A/object_fusion.py:344–401,483` 的 .55 s 来源保持、.35 s 预测标志与 .7 s 轨迹寿命相互独立。分列 `measured_sources, held_sources, predicted, last_observed_at`。当前有两端实测才算共视，单端输出 DOG_ONLY/UAV_ONLY。UAV_ONLY 进一步满足狗链路正常、视域/遮挡或覆盖证据时才标 `UAV_BLIND_SPOT`。无新来源禁止补盲告警。
4. **会话与失锁。** `P/settings.py:10–20` 默认检测、map_stream 均关闭。`P/aircraft.sh:5`、`P/server.py:317–324,353–385,399–421`、`A/runtime.py:365–370`、`A/page.py:394–401` 表明 runtime 只尝试开地图流，GUI 另发 start。独立 runner 核验 session、lio/registration_cloud 能力、按运行配置启用检测和地图流，等 config.applied、模型 running 和有效帧。断链、UAV reset 或失锁使旧机端变换、来源与轨迹贡献失效，狗端可独立工作。狗地图 epoch 改变、重定位跳变或时钟重置时，作废跨域缓存、旧对齐任务和不再同系的轨迹，分段记录后重新配准。仅临时缺狗观测时，健康的独立机端仍可显示，禁止宣称确认补盲。

## 5. Phase 1–4 分工、目录与验收

把**可回放数据包**提前到 Phase 1，把双机位姿链和误判测试提前到 Phase 2 并行做。Phase 3 的 GUI 和可选回传不阻塞 Phase 4 离线联调。以下数字是本轮建议的试验起点，按首次基线和实测误差冻结。

| 阶段 | Antigravity 主责 | Codex 主责 | 交付与通过条件 |
|---|---|---|---|
| 1 · 采集与时钟 | 按站/趴、起立、转弯、草地、坡道和人员远近采集。实机比较无桥、开桥、双流并发，给出实际 GPU 解释器与依赖清单。 | 冻结 wire/clock/pose/box schema、编解码、只读采集、客户端、preflight、记录器和确定性回放。 | 有线和无线分档各测 ≥10 min，报告输入/有效帧率、带宽、延迟 p50/p95/p99、TF 匹配率、定位间隔及丢帧原因。正常档目标 10 Hz，弱网允许降频，禁止超龄帧进入实时结果。明确 CPU <3% 的分母，另报桥加 sshd 的单核等效占用和整机增量，核查导航基线有无退化。 |
| 2 · 先 CP，后 PP | 锁 x86 GPU 环境，标注同一批真实样本，在独立验证集调阈值。准备独立的配准检查点。 | 单帧 CP FP32 跑通并验角度，再接运动补偿、地面状态、狗端 KF、PP 拆图、统一输出。并行写双机合成回放。 | 用相同 seq 对比单/多帧、raw/loc、两模型。按姿态、距离与方位报告召回、精确率、误报/分钟、中心/脚底误差、ID 切换及失效率。预热后 ≥1,000 帧报分段耗时、峰值显存、有效出框率。L65/172 的 8/15 ms 分别作为纯网络/本机检测全链 p95 挑战目标，10 Hz 与端到端帧龄独立验收。 |
| 3 · 先本地显示，后按需回传 | 验收操作流程、ROS 1 消息类型、RViz frame 与过期清除，组织实机对照。 | 负责唯一一套查看器与回传协议，显示 pose、框、方向、来源、同步质量、帧龄和降级原因。 | 默认关闭回传。显式启用时可先用已有 `visualization_msgs/MarkerArray`，按实际 ROS frame `map` 及同域 stamp 发布，设置 namespace、稳定 ID、短 lifetime 和删除事件。验证起趴、断流不留幽灵框。自定义 boxes 需另核 ROS 1 消息依赖，不接入导航控制。 |
| 4 · 先回放，后双端运动 | 组织同场地共视、独立测量、交叉行人、遮挡和两端重定位试验，核对真实补盲标签。 | `DogAdapter`、`MapReference`、时间对齐与关联策略、`joint_runner`，产出分段融合日志和评测。 | 依次测双静、狗动机静、狗静机动、双动。先用独立检查点评估平移、偏航和远端误差，再评共视差、静止目标假速度、ID 切换、误补盲率与切换延迟。第 4.3 节反例须全部通过，失锁/错时/跨 epoch 不允许继续共视。 |

**建议用误差预算决定能否开融合。** 在 20 m 处 2° 偏航约产生 0.70 m 横差，1.5 m/s 行人错时 350 ms 又可差 0.525 m。同向叠加已超过 1.2 m，尚未计入定位和检测噪声。初测可把独立检查点 XY p95 ≤0.30 m、有效时间映射误差 ≤30 ms、静止目标速度 p95 ≤0.20 m/s 作为调试目标。无独立时间真值时只报告估计误差范围与验证方法。超预算先查对时、对齐和姿态，禁止仅靠加大门限消除漏配。

### 5.1 建议目录

```text
dog_with_amov_Demo/
├── DEVELOPMENT_PLAN.md
├── CODEX_PLAN_REVIEW.md
├── contracts/                   # wire_v1.md, frames.md, frame.schema.json, golden/
├── configs/                     # default.yaml, wired.yaml, radio.yaml, models.yaml
├── remote/                      # x30_bridge_server.py，ROS 1、Python 3.8
├── dog_perception/
│   ├── wire/                    # protocol.py, profiles.py，纯 Python，随桥打包
│   ├── ingest/                  # x30_client.py, clock.py, pose_buffer.py
│   ├── geometry/                # frames.py, boxes.py, cloud_prep.py, ground.py
│   ├── detectors/               # centerpoint.py, pointpillars.py, geometry.py, ort_backend.py
│   ├── tracker.py
│   └── io/                      # recorder.py, replay.py, schema.py
├── fusion/                      # dog_adapter.py, map_reference.py, association.py, joint_runner.py
├── viewer/                      # 本地视图和 ROS 1 回传适配
├── scripts/                     # preflight_x30.py, inspect_models.py, split_pp.py, run_*.py, evaluate.py
├── tests/                       # wire, clocks, geometry, models, fusion, replay, legacy
├── pyproject.toml               # 地面站依赖及锁文件，GPU 后端可选
└── data/                        # sessions/ 与派生模型缓存，均不提交
```

- 保持单一 wire 实现，避免心跳、长度或枚举在狗端与地面站分叉。狗端不依赖 GPU、ROS 2 或 PyQt。地面站按包导入 `calibration_system.air_ground`，避免把多个工程顶层目录塞入 `sys.path` 后误导入同名 `models/protocol/settings`。原始 ONNX 只读，派生图、引擎和生成清单放入独立缓存。
- 会话名建议包含毫秒和短 ID。`manifest.json` 固定版本、模型、配置、外参、地图标识、设备/时钟映射及降档事件。统一用 `tracks_summary.csv`，消除 L51 与 L120 的命名分歧。可选 `frames/*.npz` 保存**预处理前** XYZI、可用点时、位姿窗口、质量位及所需变换。只存归一化云无法重新验证去畸变与地面算法。
- `A/recorder.py:17–54,83–141` 的有界异步队列和采集偏移可借鉴。保留 AGREC v1 的 vehicle=255 和 TIMED 位语义，新增狗流用独立文件及公共索引，或明确升级录制格式。回放按原始测量时间推进 KF，倍速只改变播放调度。慢盘先丢可选点云并告警，记录缺口、队列上限及磁盘错误，不能默称全量。

### 5.2 第一批必须进入 CI 或固定回放的用例

| 组别 | 验收断言 |
|---|---|
| 协议与弱网 | 拆到单字节、粘包、错 magic、截断、超限、破损 LZ4、行填充/异端、零点云、断在半帧。回放限速、延迟、丢包及短时断网，验证内存有界、过期零发布、恢复后首个有效 seq 为新会话新鲜帧。P45E 旧包保持可读。 |
| 时钟与姿态 | 零戳、扫描首末差 100 ms、两种 TF 时钟、缺前后姿态、四元数跨 ±π、时钟跳变。已知静态墙在移动机身上补偿后仍重合，缺有效位姿不得写入 W。 |
| 检测和框 | 无点、单柱、柱溢出、(0,0) 真柱、单峰解码、原头与 LN、非方框 +30° 旋转、后半球接缝、近人腿影、起趴及草坡。分别检查张量、框、ID 和姿态失效标志。 |
| 双机与兼容 | 人在 W 静止、狗绕行、机转弯，距离随狗变化而世界速度接近零。重复上报同一机端旧检测不得增加命中。覆盖 LIO reset、地图切换、强锁、弱观测越时、旧配准任务晚到、无来源预测。原静止车回放结果单独回归。 |

**首个合并点**建议只含协议与坐标契约、双路真实样本的脱敏统计、可回放小样本和上述 P0 反例。通过后，Antigravity 可独立推进无线与 GPU 基线，Codex 可在无实机条件下持续做检测和融合回归。
