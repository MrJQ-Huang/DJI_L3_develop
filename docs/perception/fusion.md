# 标定与点云融合 API

GUI worker 接口已固定，无 Qt/ROS 顶层依赖。依赖 NumPy 和 OpenCV；加载工作台视觉网络时还用 SciPy 核验几何及重放优化。

```python
from calibration_system.perception.calibration import load_session
from calibration_system.perception.fusion import FusionEngine, load_nearest_cloud

calibration = load_session(session_directory)  # 明确选择当前会话；不会猜测最新目录
engine = FusionEngine(calibration, max_time_delta_s=0.10, min_points=6)
cloud = load_nearest_cloud(runtime_directory / "clouds", "AT128",
    timestamp=request["received_monotonic"], clock_domain=request["clock_domain"],
    max_time_delta_s=engine.max_time_delta_s)
result["detections"] = engine.fuse(request, result["detections"], [cloud] if cloud is not None else [])
```

`fuse(request: dict, detections: list[dict], clouds: Iterable[CloudFrame]=()) -> list[dict]`
不修改输入。每个检测始终有 `distance_m`、`distance_quality`、`position_m`、`lidar_id`。
无点云、标定失效、身份/尺寸/frame/方向不符、跨 clock 域、超时、背景/地面/遮挡或歧义均输出 null。
`distance_quality.reason` 为机器可读原因，`sources` 可列出各传感器拒绝原因。
成功位置是相机 optical frame 下可见目标表面点的坐标中位数，距离是该位置距相机光心的欧氏距离，单位米；不是物体中心、车辆坐标或全局 track。
accepted 的 `distance_quality` 另包含目标高亮显示数据：`preview_points_camera_m` 为最多 256 行的 `[x,y,z]`（米，坐标系由同级 `position_frame` 指定，camera optical：x 向右、y 向下、z 向前）；`preview_pixels` 为同长度且逐项对应的原图畸变像素 `[u,v]`。按完整最终目标簇的深度排序索引等间隔取点，少于 256 点时全部返回，不混入背景/地面或其他雷达。detail dialog 可将这组点画为红色，其余上下文点用其他颜色。**这些数组仅供显示：关联、距离、中位位置、质量统计和 support_points 均使用完整目标簇，不使用显示抽样点重新测距。** 拒测结果不携带目标显示点（包括多雷达冲突的 sources），UI 应清除旧高亮并显示 `reason`。无需改变 `fuse` 参数。
调用应在 GUI worker 中完成。主进程继续负责 request_id/generation/frame_id 等防过期匹配。

请求沿用 interface-contract V1。`frame_id` 是图像帧编号；可选 `optical_frame` 才是物理坐标系，必须匹配 `camN_optical_frame`。
原始 BGR 图默认 `orientation="raw"`；旋转/镜像/矫正图会被拒绝，可通过 `orientation`, `rotation_deg`, `flip_x`, `flip_y`, `rectified` 显式传递。
尺寸必须与标定原图完全相等，不隐式缩放 K。

```python
CloudFrame(
    xyz, lidar_id, serial, frame_id, timestamp, clock_domain,
    full_resolution=False, unit="m", up_vector=None, ground_plane=None,
    timestamp_uncertainty_s=0.0, source="unspecified",
    ros_header_timestamp=None, received_unix=None,
)
```

`xyz` 是完整单帧 Nx3 数组，输入适配必须显式声明 `full_resolution=True`，不接受预览抽样。NaN/Inf 在投影时剔除，其余全部投影。
`up_vector` 是点云 frame 内已核实的单位重力反方向；或者提供单位法向的 `ground_plane=(a,b,c,d)`，平面为 `ax+by+cz+d=0`。缺少两者时拒绝测距，不猜测轴方向。Hesai 原始 frame 的典型配置为 `(0,0,1)`，调用者应核实安装/驱动坐标约定。

实时只比较 `clock_domain="host_monotonic"` 下的 `request.received_monotonic` 与点云接收时刻，最近单帧的 `abs(dt)+timestamp_uncertainty_s <= max_time_delta_s`。不混用 Unix、设备 ROS stamp 和 monotonic。
接收时间匹配不证明硬件曝光同步，也不执行运动补偿；扫描跨度/时间误差已知时用 `timestamp_uncertainty_s` 计入门槛。离线同源时钟需显式 `request.timestamp` 和具名 `clock_domain`。

## 标定核查

`load_session(path) -> CalibrationSession` 只读注册清单；校验 SHA256、相机和雷达身份、内参/双目依赖、图像尺寸、刚体矩阵、单位与正逆方向、视觉树复合、内参/双目独立留出及激光固定变换留出报告。结构错误抛 `CalibrationError`；单设备 QA 错误记录在 `audit()` 和 `measurement_errors(camera,lidar)`。
`transform(camera,lidar)` 返回可推导矩阵，**它的存在不代表允许测距**。
中间相机/实测边的验证失败会阻止依赖该路径的测距。每次融合核查 session.json 摘要；会话改变后返回 `calibration_session_changed`，worker 必须重新加载标定并使用新 generation。
加载时还读取 `.dataset_revisions.json` 和 `.dataset_result_versions.json`：内参/双目训练结果必须对应当前训练 revision，验证报告必须对应当前 validation revision。已加载快照会监测这些独立文件、已验证标定文件及校正文件的设备/inode/大小/mtime/ctime，改变后立即拒绝，不能靠未变化的 session.json 继续使用旧结果。读取和核验不写回参数。

`laser_active` 优先于 legacy `laser`；当前诊断激活、过期数据或失败 QA 都拒测，不能回退到旧的通过版本。雷达完整 profile 与已标定 snapshot 核对，角度 correction 和 firetime 文件在加载时校验内容 SHA256；主机仅支持明确 `/workspace` 仓库挂载别名，不按文件名猜测设备文件。

留出检查依据逐条记录，而不只信 `accepted` 摘要：内参至少 4 个不同视图且平均 RMS ≤0.5 px；双目至少 2 个不同配对、无 skipped、平均 RMS ≤1 px；报告统计必须与逐项记录一致，并保留最大 RMS ≤2 px 的保守门槛。雷达至少 2 个不同 held-out 扫描，指标索引完整且不重复，无 failed_extraction，每个 RMS ≤20 mm 且 ≤3 px，验证矩阵与当前外参相同。

历史 AT128 训练 revision=2 的兼容不依赖白名单：核对固定结果实际使用的六个场景仍存在、未排除、ROI 未变化，审批记录绑定的 source/raw manifest/内参/板几何指纹一致。大型原始点云负载不在该启动检查中重新全量哈希（与工作台 verify_raw=False 检查范围一致），不把它宣称为完整原始数据审计；新增记录在 provenance 中注明 `raw_payload_rehashed=False`。
所有变换满足列向量 `p_camera = T_camera_from_lidar @ p_lidar`；视觉 poses 是 root-from-camera，必须先求逆，双目毫米平移显式转换为米。

视觉网络兼容工作台 `geometry.fit_ring` 的 `measured_tree_composition` 与 `robust_ring_fit`：树逐边复合，完整环的优化位姿允许偏离 raw stereo，不能要求 `inv(poses[b]) @ poses[a]` 等于每条原始实测边。加载器核对全体 poses/raw_poses 刚体性、根锚点、实测边完整性/唯一性、拓扑及独立环数；从注册双目输入重建 raw 树（完整环使用 cam1 起的前九边），重算 `inv(T_raw_ab) @ inv(poses[b]) @ poses[a]` 的平移毫米/旋转角调整量和原始闭环。对完整环还校验有限正拟合尺度，从 raw 初值按工作台的旋转向量/平移残差、`soft_l1`、最多 300 次评估重放优化，核对位姿（绝对数值容差 1e-6）与 cost；不靠 `method` 字符串或 adjustments 摘要放行。此过程只读，不导入会迁移会话的工作台模块。无 method 的历史精确复合格式继续使用原来的严格逐边核验。

**代码兼容通过不等于标定准确性通过。** 树仍提示没有独立闭环；完整环 raw 闭环超过工作台冻结门槛 50 mm / 0.5° 时，记录 `visual_raw_closure_rejected`，依据 `workbench/vision.py:224–225`。工作台格式还须有当前输入/revision 的 `graph_validation` 逐条留出报告，并保持 frozen，依据同文件 `233–236`：每条实测边都用优化位姿进行独立验证，通过后才写 frozen。graph 的质量门槛严格沿用 `validate_stereo` 的 `158` 行：至少两对、无 skipped、平均 RMS ≤1 px；核对逐条记录和统计一致性，但不额外添加 max RMS ≤2 px。原 loader 的内参/raw stereo 留出门槛及有效路径判定不变，不新增“任一 raw stereo 留出失败就拒绝整个环”的要求。重放只能证明结果与注册输入及当前算法一致，不能证明原始采集的物理准确性；graph 报告本身没有记录所验位姿/visual 摘要，仍依赖工作台冻结流程的版本关联，并非额外的独立准确性认证。跨 SciPy 版本若优化重放超出容差会保守拒绝，不自动放宽。

2026-11-01 本机只读核查当前 `rig10_dual_lidar_20261029_094139_071969`：十相机九条实测边连通，共可推导二十个相机/雷达变换；缺少 cam6_cam7 独立闭环，质量字段保留此限制。AT128 固定变换留出通过；QT128 注册的 `validation_accepted=false` 且留出 RMS 超限，因此拒绝 QT128 测距，仍可检查其变换。

2026-11-02 补齐 cam6_cam7 后的只读复核：当前 `results/visual/20261102_081737_176005/visual.json` 是十边 `robust_ring_fit`；重放位姿最大元素差约 2.3e-9。修复后 `load_session` 正常返回十相机、双雷达，不再抛 `visual_direction_or_composition_mismatch:cam1_cam2`。当前主要阻断是 visual 的 `frozen=False` 和两雷达外参仍引用旧 visual（`extrinsic_dependencies_stale`）；原 loader 的这些已有检查本已足够拒测，因此本次实际导出变换数为 0。附加冻结诊断为当前图留出证据不足、raw 闭环 197.3267 mm / 4.9985° 超出工作台已有门槛。QT128 原有未通过质量状态没有被改写或绕过；不能靠本次代码兼容宣称测距已准确。未修改任何会话/标定文件或重启进程。

## 完整点云采集子进程

在有 ROS2 的独立 Python 环境启动（父进程可用 subprocess.Popen/QProcess）：

```bash
python -m calibration_system.perception.fusion.bridge \
  --session /path/to/current/session --lidar AT128 \
  --serial AT37CB509C33CD54 --up-vector 0 0 1 \
  --output /path/to/data/perception/runtime/AT128.npz
```

桥接从会话的完整 PointCloud2 topic 订阅，核对 frame，使用传感器 QoS，将同一个完整消息的 XYZ 与身份/时间一起原子替换 NPZ。`--output` 在同目录发布有界完整帧 history，同时保留指定的 latest NPZ；`--stdout` 则由主机 lifecycle 发布 history。父进程按下节 `load_nearest_cloud` 读取；文件不存在/损坏应按无点云处理。`--serial` 必须来自设备身份查询，PointCloud2 本身没有序列号，topic 名不能证明设备身份。桥接不启动或改变雷达驱动。
桥接 QoS 队列深度为 1，允许丢弃整帧以限制积压，不删减帧内点。已知扫描/接收时序误差可用 `--timestamp-uncertainty 秒` 传入；默认为仅约束接收时间差。

`pointcloud2_xyz(message)` 支持 organized cloud、row padding、float32/float64 和大/小端。
`save_cloud(path, cloud)` / `load_cloud(path)` 不使用 pickle，元数据和数组作为同一原子文件交换。

### 真实硬件进程管理与 worker 路径

主机入口 `scripts/perception/lidar.sh`，支持 `probe / sample / start / stop / status`。
`--container agps-perception-ui` 是默认值，可用 `PERCEPTION_LIDAR_CONTAINER` 覆盖，`--session`（或 `PERCEPTION_SESSION`）必须显式指定。
不带 `--start-driver` 时只订阅已有 topic；带此选项才启动容器内原有编译好的驱动。
不修改网卡、PTP、设备配置、容器配置、Python 安装或标定资料。

```bash
scripts/perception/lidar.sh probe --lidar AT128 --session /host/path/to/session
scripts/perception/lidar.sh sample --lidar AT128 --session /host/path/to/session --start-driver --duration 15
scripts/perception/lidar.sh start --lidar AT128 --session /host/path/to/session --start-driver
scripts/perception/lidar.sh status --lidar AT128
scripts/perception/lidar.sh stop --lidar AT128
```

将 AT128 换为 QT128 即可采集第二雷达，但 QT128 的当前外参 QA 失败依旧禁止产生距离。
默认 runtime 是仓库的 `data/perception/runtime`，可用 `--runtime-dir` / `PERCEPTION_RUNTIME` 覆盖。
**worker 的实时输入为 `<runtime>/clouds/<lidar>.history.json`，对应最多 8 个 `<lidar>.slot0.npz` 至 `.slot7.npz` 完整帧。** `<lidar>.npz` 仅保留为兼容/诊断 latest 副本。worker 必须按图像接收时刻读取 history，不能只读 latest；详见下一节。不要把 NPZ 的 `ros_header_timestamp` 替换成匹配时间。

原子 `<lidar>.status.json` 包含 stream 状态、运行 token、已接收完整帧数、最新点数/序列号/frame/时间；新增诊断字段 `CloudFrame.ros_header_timestamp`、`received_unix` 均可空，不改变核心 API。
实时 `CloudFrame.timestamp` 仍为容器 Python 在 ROS 回调入口取得的 `time.monotonic()`；probe 验证主机/容器 time namespace offsets 相同。原驱动的 ROS header 是 `node->now()` 主机发布时刻，既不是扫描硬件时间，也不是相机曝光时间。

当前本机条件：现有容器 ROS2 Humble、domain 0、host 网络；AT128 `192.168.1.202 → 192.168.1.88:2369`，源端口 10000，topic `/calibration/at128/points`，frame `at128_lidar`；QT128 `192.168.1.201 → UDP 2368`（驱动监听 0.0.0.0），源端口 10000，topic `/calibration/qt128/points`，frame `qt128_lidar`。采集前只读 PTC 0x07 核对序列号，并对角度/firetime 文件核对会话登记 SHA256。

管理器检测源码挂载：新容器直接加载 `/workspace` 模块并核对与主机源码的 SHA256；只有显式选择无本仓库挂载的容器才回退为 `/tmp` 临时模块包。完整 NPZ 经受控 stdout 管道回主机，不依赖 GUI 预览。原驱动直接调用已有二进制，保持其 UDP 独占锁，SDK 日志写临时目录；结束删除临时目录。主机 PID birth-time 与 token 校验防止误杀；容器心跳中断或 stdin EOF 时关闭自己启动的 bridge/driver 进程组。`stop` 不使用 pkill、不会停止容器/PTP/其他 ROS 进程。停止后最新 NPZ 留作诊断，旧时间戳不能参与新图像融合。

容器之间的 `/tmp` 锁并不共享，因此不能只靠 flock 防冲突。`--start-driver` 先检查 host 网络命名空间的 `/proc/net/udp` 和 `udp6`，任何地址已占用目标端口均拒绝；remote 在启动前再次检查，已有驱动二进制自身也会先做不带 reuse 的 bind 检查。已有 ROS topic 同样阻止第二个驱动启动。只挂桥接（无 `--start-driver`）可订阅已有 topic，但不会取得或停止原驱动。

新容器接入用仓库内复制会话：

```bash
scripts/perception/lidar.sh probe --lidar AT128 \
  --session data/calibration_integrated/sessions/rig10_dual_lidar_20261029_094139_071969
scripts/perception/lidar.sh sample --lidar AT128 --start-driver --duration 12 \
  --session data/calibration_integrated/sessions/rig10_dual_lidar_20261029_094139_071969
```

`agps-perception-ui` 已将新源码挂到 `/workspace`、旧数据挂为只读 `/calibration-data`，SDK 以原绝对路径只读挂载。新驱动在 `/workspace/calibration_system/integrated_calibration/drivers/hesai_at128/build` 独立构建；桥接不会触发自动编译、改网络或写原 SDK/会话。`--session` 仍明确选择，避免自动采用目录中其他会话。

新容器切换已实测：独立编译成功，两台雷达均以 `source_mode=mounted` 取得完整点云并正常关闭自有进程。采样期间对已占用 2369 端口再次执行启动前检查，被明确拒绝；没有启动第二个驱动。另有 IPv4 实际占用、IPv6 表解析回归测试，当前融合测试共 60 项通过。切换证据见 `runtime/fusion_audit/new_container_migration.json`、`new_container_*_sample.json`、`occupied_port_rejection.json`；原 `agps` 未启动任何新采集进程。

## 延迟推理的完整帧 history：vision worker 接口

公开签名：

```python
load_nearest_cloud(directory, lidar_id, *, timestamp,
                   clock_domain="host_monotonic", max_time_delta_s=0.10,
                   now=None) -> CloudFrame | None
history_manifest_path(directory, lidar_id) -> Path
```

`directory` 是 `<runtime>/clouds`，不是 runtime 根目录；`timestamp` 必须是该图像的 `request["received_monotonic"]`，不能用模型完成时间。`now` 仅供注入测试时钟，生产调用省略；不能用图像时间覆盖它，否则会绕过陈旧判断。每雷达只返回一帧，无跨帧点云拼接。筛选保持 `abs(cloud.timestamp-image.timestamp)+timestamp_uncertainty_s <= engine.max_time_delta_s`，默认 0.10 秒。8 帧在约 10 Hz 下可覆盖约 0.7 秒，适应 100–500 ms 排队/PNG/推理；超过保存窗口则拒测，不扩大门槛。

当前视觉模块文件名是 `runtime/fusion_adapter.py`。vision agent 可将注册雷达读取循环替换为：

```python
from calibration_system.perception.fusion import (
    load_nearest_cloud, history_manifest_path, load_cloud, CloudHistoryError,
)
clouds, errors = [], []
for lidar in engine.calibration.lidars:
    try:
        if history_manifest_path(cloud_root, lidar).exists():
            cloud = load_nearest_cloud(cloud_root, lidar,
                timestamp=request["received_monotonic"],
                clock_domain=request["clock_domain"],
                max_time_delta_s=engine.max_time_delta_s)
            # None = 无匹配/等待/停止/陈旧；此分支绝不能回退 latest。
        else:
            # 可选：仅兼容从未发布 history 的旧采集端。
            path = cloud_root / f"{lidar}.npz"
            cloud = load_cloud(path) if path.exists() else None
        if cloud is not None:
            if cloud.lidar_id != lidar:
                raise ValueError("cloud_lidar_identity_mismatch")
            clouds.append(cloud)
    except (CloudHistoryError, OSError, ValueError) as exc:
        errors.append(f"{lidar}: {exc}")
result = engine.fuse(request, detections, clouds)
# 保留现有 source_errors 报告；错误不丢弃视觉框，不产生伪距离。
```

manifest 示例（摘要缩写仅供说明，实际为完整 64 位 SHA256）：

```json
{
  "version": 1, "schema": "perception-cloud-history", "lidar_id": "AT128",
  "generation": "writer-uuid", "boot_id": "linux-boot-id", "state": "running",
  "capacity": 8, "max_age_s": 1.0, "updated_monotonic": 123.5, "sequence": 9,
  "frames": [{
    "sequence": 9, "slot": 0, "path": "AT128.slot0.npz", "sha256": "64-hex-digits",
    "timestamp": 123.5, "timestamp_uncertainty_s": 0.0, "point_count": 160572,
    "lidar_id": "AT128", "serial": "AT37CB509C33CD54", "frame_id": "at128_lidar",
    "clock_domain": "host_monotonic", "unit": "m", "full_resolution": true
  }]
}
```

每次先原子替换完整 slot，再原子发布 manifest。读者持有同一份 NPZ 字节，核对 SHA256、时间戳、单位、完整帧标记、设备/frame、点数，随后复查 writer generation/停止状态；slot 覆盖竞态只允许刷新 manifest 重试一次，绝不把新 slot 当旧时间。manifest 为 `waiting/stopped`、跨系统启动 boot_id、超过 1 秒未更新或选中帧超过 1 秒时返回 None。生命周期结束先发布 stopped，再等待自己启动的 ROS 子进程退出；异常退出无清理时最多 1 秒后过期。发布者使用独占锁，启动时新 generation 清空历史引用。磁盘上固定至多 8 个历史槽位加一个兼容 latest 副本；每帧 XYZ 原样保存，无显示抽样、无跨帧累积。`status.json` 新增 `history_manifest/history_capacity/history_max_age_s`。

本次 history 回归命令 `/usr/bin/python3 -m pytest -q tests/test_perception_fusion.py tests/test_perception_review.py`：103 项通过（融合 86、reviewer 17）。新增覆盖 500 ms 推理延迟、8 槽轮转与 1 秒清理、时钟域与不确定度门槛、覆盖竞态、损坏/不一致 NPZ、停止/重启/boot 变化，以及模拟 ROS 管道转发 160,801 点完整单帧并关闭 history。该测试不启动硬件，不等同于真实人员测距或 GUI 端到端验收；vision worker 接入由视觉分支负责。

## 离线配对回放

```bash
python -m calibration_system.perception.fusion.replay \
  --session /path/to/current/session --pairs paired.jsonl --max-time-delta 0.10
```

每行 JSON 是 `{"request": {...}, "detections": [...], "clouds": ["AT128.npz"]}`。
也可提供 `bags` 数组，每项包含 `path, topic, lidar_id, serial, clock_domain, timestamp_source, up_vector`，例如 `timestamp_source="header"`、`clock_domain="recording_001_ros_header"`；请求需使用同一 clock_domain 和 timestamp。相对路径按 JSONL 所在目录解析。结果 JSONL 写 stdout。
回放消费已有 detections，不运行模型，因此 `inference_ms=0`；另提供 `fusion_ms`（含点云读取/配对）与 `completed_monotonic`。

`read_rosbag(path, *, topic, lidar_id, serial, clock_domain, timestamp_source="header", up_vector=None, ground_plane=None)` 是可复用生成器。直接只读解析本机现有 ROS2 sqlite `.db3` CDR1 PointCloud2；支持目录内多个分卷，不需要 ROS。topic/type/编码严格匹配，无“唯一 topic 自动代用”。header stamp 与 bag record time 由 `timestamp_source` 显式选择，禁止伪称 host_monotonic。MCAP/CDR2 暂不支持。回放每个配对记录流式查找最近单帧，不累积扫描；大规模批量建议先将必要完整帧导出 NPZ。

## 保守关联的边界

先去地面，再按深度分簇，以框中心支撑和空间覆盖筛选；延续到框外的同深度面视为背景/墙，多个合理簇、前景遮挡、检测重叠或双雷达位置冲突均拒绝。不选“框内最近点”充当距离。输出的质量是几何证据，不是概率。仅凭框和点云无法保证语义归属；几何不可区分的目标/墙面应进一步用分割/时序验证，当前策略宁可拒绝。

## 真实硬件与配对样本验证记录

本次对 `agps` 的两台实机执行只读 PTC 序列号查询、校正文件摘要检查和短时原驱动采样。
AT128 15 秒管理周期收到 125 个完整 ROS 消息，最后一帧 160,654 点；QT128 收到 127 帧，最后一帧 172,586 点。这里是完整 ROS PointCloud2 消息，不是 GUI 预览点，也不声称每个启动瞬间消息都覆盖一整圈扫描。
另实测 AT128 `start → topic info → stop`，topic 为 PointCloud2，发布端 BEST_EFFORT/KEEP_LAST(2)，订阅端 BEST_EFFORT/KEEP_LAST(1)。该次转发观测约 9.82 Hz，最大完整帧转发延迟 34.7 ms。两次采样及 start/stop 的容器 supervisor 均正常退出，原驱动/bridge 均关闭。

真实离线输入来自当前会话 `laser/cam1_AT128/validation` 的两个未 excluded 场景：

| 场景 | 完整点数 | 图像/点云主机记录时间差 | 静态标定板融合输出 | 墙面区域 |
| --- | ---: | ---: | ---: | --- |
| scene_20261030_031410_351843 | 160,024 | 5.362 ms | 4.867577 m | background_or_wall，null |
| scene_20261030_031455_337418 | 162,142 | 28.080 ms | 5.009122 m | background_or_wall，null |

标定板框来自查看原图后的人工标注，label 为 `calibration_board`，不是模型检测，更不是 person。两张已检查原图均没有人；**尚未验证真实人员测距，也没有独立测距真值，不能据此声称绝对误差或人员测距验收通过**。配对采用 `image.json.capture_unix_ns` 和 rosbag 主机 record time（采集代码均为 time.time_ns），使用显式 `host_unix:<session-id>` 域；这只是静态场景主机采集时间关联，不证明曝光/扫描硬同步。

运行证据位于仓库 `data/perception/runtime/fusion_audit/`：

- `AT128_sample15s.json`、`QT128_sample15s.json`：完整采样状态快照。
- `AT128_start_stop.json`：手动停止过程及统计。
- `real_static_pairs.jsonl`：带真实图像路径、人工框和只读 rosbag 输入的可复用清单。
- `real_static_results.jsonl`、`replayed_cli_results.jsonl`：API/CLI 实际融合结果。
- `live_cloud_rejection_checks.json`：真实点云配人工构造请求的失效门槛检查，明确不是实时图像配对。
- `calibration_review_fix.json`：review 修复后的原会话/复制会话只读复核、参数前后摘要、静态配对复查与 QT 实测记录；融合 69 项 + reviewer 17 项，共 86 项通过。

回放复现：

```bash
python -m calibration_system.perception.fusion.replay \
  --session /home/agpc/Desktop/agps-docker/workspace/data/calibration_integrated/sessions/rig10_dual_lidar_20261029_094139_071969 \
  --pairs data/perception/runtime/fusion_audit/real_static_pairs.jsonl
```


## 2026-11-12 YOLO在线测距恢复

在线MVS图像的交换`frame_id`使用`mvs:<原始SDK帧号>`，保留原计数且明确为不透明身份。SDK计数可能在采集重启或回绕时变小；跟踪依靠原图接收单调时间，不再把它误认为严格递增跟踪索引。外部生产者显式数字frame_id的校验仍保留。相机SDK持有线程在必要几何字段缺失时最多每秒重读一次；读数未知仍禁止距离。

当前会话只有cam1–AT128直接标定通过授权；其他相机的环网及QT128仍有校验未通过，不能因修复通信/跟踪而放行。旧真人录包12帧中10帧有距离，2帧因遮挡/多深度簇拒测；现场无目标复测只证明链路恢复。证据：`data/perception/verification/yolo-ranging-20261111/REPORT.txt`。
