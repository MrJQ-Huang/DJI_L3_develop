# 现场采样录制与离线回放

`scripts/perception/field_record.py` 只读取**已经运行**的 latest-frame exchange
和完整云文件；不打开 SDK 相机、不创建 ROS 订阅、不启动或重启 worker、不运行模型。
`field_replay.py` 校验并回放保存的样本，不发布任何 exchange 请求，不使用 GPU。
实机录制时机由主代理统一安排；以下为待执行命令，本次开发只运行临时目录内的合成测试。

## 录制命令

在 `/home/agpc/Desktop/agps-perception-v1` 下执行。`--exchange` 必须指向主代理确认的
现有 exchange；示例默认路径并不证明该路径当前正在生产数据。无需启动第二个相机进程。

```bash
python scripts/perception/field_record.py \
  --exchange /home/agpc/Desktop/agps-perception-v1/data/perception/runtime \
  --output /home/agpc/Desktop/agps-perception-v1/data/perception/field-sessions \
  --scenario standing --presence unknown --label take01 \
  --duration 60 --sample-hz 2 --queue-frames 8 --queue-mib 256
```

默认仍是即时采样：首次观察时没有匹配结果就保存 `result=null`，不再补录该帧。
需要检查检测效果时启用 `--wait-for-result`。下面是主代理确认 exchange、人员已就位后
使用的站立、多人站立、多人坐姿三次独立采集命令（本次开发未执行实机采集）：

```bash
record=(.venv-perception/bin/python scripts/perception/field_record.py
  --exchange /home/agpc/Desktop/agps-perception-v1/data/perception/runtime
  --output /home/agpc/Desktop/agps-perception-v1/data/perception/field-sessions
  --wait-for-result --result-timeout-s 2
  --duration 60 --sample-hz 10 --queue-frames 8 --queue-mib 256)

"${record[@]}" --scenario standing --presence present --label one-standing
"${record[@]}" --scenario standing --presence present --label multi-standing
"${record[@]}" --scenario seated --presence present --label multi-seated
```

人数只通过现场安排和 label 注释表达，不自动推定或验证。未确认有人时改用
`--presence unknown`。`--cameras cam1 cam2` 可追加以缩小范围；默认仍是十路。
`--sample-hz 10` 是轮询上限，实际采样率可能更低。结果文件也是 latest-only，
若结果在两次轮询之间被覆盖或 worker 没处理缓存帧，录制器无法恢复该结果；
提高轮询频率不保证录到每次推理。采集后检查 manifest 的等待、超时和过载计数。

默认轮询 `cam1` 至 `cam10`，每秒至多 2 轮；以实际完成时间为准。
`--cameras cam1 cam2` 可限制相机。默认每个源文件最多 64 MiB，
`--max-file-mib` 可调整；超限会明确拒绝，不截断图像或点云。
`--lidars` 不带值可关闭点云采样；默认 `AT128 QT128`。
`--cloud-root /已有云目录` 可覆盖现有 worker 配置中的 `lidar_runtime_dir`，
否则读取 exchange 的 `clouds/`。相机最大允许帧龄默认 5 秒，点云与图像的
时间差加时间不确定度默认不超过 0.1 秒，可用 `--max-age-s`、`--cloud-delta-s` 调整。

会话名形如 `standing__unknown__take01__UTC时间__随机ID`，每次创建新目录，不覆盖既有会话。
`--scenario` 支持 `standing`（站立）、`seated`（坐姿）、`walking`（行走）、
`occlusion`（遮挡）、`empty`（空场）、`unknown`；各场景单独录制。
`--presence unknown|present|absent` 是操作者注释，默认未知。
仅在现场确认后填写 `present`；空场使用 `empty --presence absent`，
`empty --presence present` 会被拒绝。场景名并不证明画面有人，
所有样本与 manifest 都保持 `presence_verified=false`，不合成人、目标框、距离或点云。
检测结果为空也不自动解释为现场无人。

模型和标定优先从现有 `.host-worker.json` 的 effective config 读取；
未知或缺失会明确记录，绝不猜测。主代理可指定对应文件：

```bash
python scripts/perception/field_record.py \
  --exchange /已有/exchange --output /独立/field-sessions \
  --scenario seated --presence unknown --duration 60 \
  --config /实际/worker-config.json \
  --model /实际/model.pt \
  --calibration-session /实际/calibration-session
```

配置中的相对路径沿用 worker 的工作目录解释方式，应在仓库根运行，或提供绝对路径。
manifest 保存有效配置、worker 声明、模型文件 SHA256、标定 session.json 的 SHA256、
原始标定 manifest 和现有标定加载器的 audit（包含可校验的依赖版本或错误）。
这些是磁盘观测和服务声明，不冒充模型内存版本证明。
开始与结束均记录版本；`provenance_changed` 标识期间是否发生变化。
逐帧还保存 `worker_identity_sha256`、运行时 settings 和结果中的配置版本（若原结果提供）。
结束版本读取失败也会落盘记录错误并正常收尾。模型权重与完整标定数据集不复制，
若将来离线重新推理，应另外保留 manifest 对应的原始版本。

## 数据与并发契约

- `manifest.json`：schema/version、场景与人员注释、采样说明、来源、版本、限制和最终计数。
- `frames.jsonl`：按实际采样顺序提交的索引，引用逐帧 metadata 并保存其 SHA256。
- `frames/序号-camN.json`：完整原始 request、采样 monotonic/unix 时间、匹配 result 或
  明确的缺结果状态、云引用/缺失原因、采样当时的 settings 和身份信息。
  等待模式还保存 `result_wait`：开始/截止/结束 monotonic 时间、实际等待秒数及
  `available_at_sample`，原始采样时间不改成结果到达时间。
- `frames/序号-camN.npy|png|jpg`：源编码字节，不重新缩放、压缩、复制补帧或修改原时间戳。
- `clouds/SHA256.npz`：源完整 XYZ 和所有 metadata 的原始字节，保留所有点及 NaN；
  多个图像可引用同一个云文件。来源若没有 intensity 等字段，此工具也不会补造。

图像沿用 exchange 的不可变文件协议：先读 request，再只读打开对应文件；POSIX 文件描述符
使已经打开的 inode 在生产者删除旧名字后仍可读。若文件在打开前被删除、hash 不符、尺寸
不符或已过期，就记为拒绝。工具不调用会创建目录/加锁的 `LatestFrameExchange` 实例方法，
不加生产者锁，不 publish、清理、改写或替换活跃 exchange 文件。
录制输出目录位于 exchange 或云目录之内时直接拒绝。生产者原有读取/推理流程无需修改。

按每路 `(serial, generation, frame_id)` 和严格递增的 `received_monotonic` 去重；
重复轮询同一帧不会生成新样本，新的 request UUID 也不能把同一源帧变成新样本。
实际新源帧即使像素恰好相同仍可保留。重启后的 generation 可复用 frame_id；
同一录制会话假定处于同一次主机启动的 monotonic 时间域。
仅保存身份完全匹配、已完成且通过现有 `result_matches` 校验的 result。
默认模式下，采样时还没算完的结果标记 `unavailable_at_sample`。

启用 `--wait-for-result` 后，每个 camera 最多持有一份独立 request 快照、不可变原图字节、
采样当时配好的完整云原始字节及 metadata。后续 poll 直接读取 result 文件与缓存 request
做完整身份校验，无需旧 request 仍是 current，也不再读取旧图或重新配云。
例如 `publish A → 缓存 A → publish B → 迟到 result A` 只能保存 A 原图和 result A；
B 不会替换缓存图像。generation、request UUID、源时间戳和尺寸等身份字段不同的结果
均不会完成旧样本。缓存帧反复被轮询不会重复计入观察、缓存、入队或过载丢弃计数。

槽位占用期间，新观察到的其他源帧标记 `dropped_wait_cache_busy` 并去重，不排无限 pending，
不回头补录。合法的成功结果（包括零检测）立即结束等待；明确的后端 error 也立即结束，
原样保存 error 和空 detections，标记 `matched_error`。缺字段、格式无效或身份错误的 result
继续等待，不把它解释为成功或明确后端错误。
`--result-timeout-s` 默认 2 秒且必须为有限正数；实际截止时间是
`min(采样时间 + result_timeout_s, request.received_monotonic + max_age_s)`。
到期在下一轮 poll 释放，保存 `result=null`、`unavailable_timeout`；截止后才观察到的结果
不再接纳。poll 不 sleep、不等待推理或磁盘腾位。

异步写盘保留全局采样顺序，以兼容现有回放的索引/时间校验。其他相机更早完成的结果
暂留在各自原有单槽，等前面的样本完成或超时再入队，不另建无界 ready 缓存；
因此一个较慢样本可能暂时降低其他路的保存采样率。`sequence` 和采样时间始终对应原图。

点云优先使用现有 `perception-cloud-history`，选择时间窗内最接近的一个完整帧，校验内容
hash、完整标记、点数、身份和 generation；历史 manifest 停止、过期或异常时不会降级使用
可能过时的 latest 文件。仅在无历史 manifest 时读 `AT128.npz`/`QT128.npz`。
没有完整云、只有预览云或时钟不匹配时，保存图像并在该帧 `cloud_errors` 中记录原因。
它是“采样时可用的最近完整云”，不声称一定等于 worker 当时做融合的那一帧。

写盘在线程内进行，`--queue-frames` 限制待写队列帧数。
`--queue-mib` 是等待缓存、待写队列和正在写盘样本**共同使用**的 payload/metadata 字节预算，
不是给缓存另开一份预算；等待模式每个样本还计入 4096 字节的终态 metadata 预留。
入缓存或入队前不足就计 `dropped_byte_limit` 并拒绝该样本。迟到结果使 metadata 增大时，
先检查并计入增长量；不能容纳则保留原图和云，保存 `result=null`、
`unavailable_result_byte_limit`，计 `dropped_result_byte_limit`，不超额保留该结果。
队列满时，即时模式丢弃新观察样本，等待模式丢弃本次准备入队的已结束样本，
均计 `dropped_queue_full`，不等待写盘腾位，也不回头补录。
十路轮询顺序逐轮旋转，
减轻过载时固定低编号相机占优。读取和文件 hash 仍消耗 CPU/I/O，普通文件读取不是硬实时；
独立录制进程不会对源生产者施加锁或队列背压。
内存预算不等于总进程 RSS：除上述共同预算外，还有一个正在采样、尚未接纳的图像/云包，
每个源文件受 `max-file-mib` 限制、lidar 数量最多 16；另有 NPZ 校验临时数组、Python 对象
与 JSON 解析/序列化临时内存。单个 JSON 读取受现有 8 MiB 上限限制。
这些临时读取不跨 poll 保留；写盘完成后释放对应 payload 引用和预算。

最终 `stats` 区分 `observed_unique`、`enqueued`、`saved`、每路保存数、
`dropped_queue_full`、`dropped_byte_limit`、`dropped_invalid_or_raced`、
`dropped_write_error`、`dropped_writer_failed`、重复/缺失轮询与逐雷达缺云次数。
等待模式另报 `wait_cached`、`wait_matched`、`wait_matched_error`、
`wait_unavailable_timeout`、`wait_unavailable_shutdown`、
`wait_unavailable_result_byte_limit`、`dropped_wait_cache_busy` 和 `dropped_result_byte_limit`。
缓存接纳/完成次数不等于最终保存次数；队列或磁盘失败仍可能阻止保存。
不存在的计数键代表零。无效/缺失轮询计数是尝试次数，**不是原相机丢帧数**。
latest-only 源在轮询之间已经覆盖的帧数无法确定，因此
`unobserved_source_frames=null`，不会用采样数量冒充 30 FPS 链路的吞吐或掉帧测量。

SIGINT/SIGTERM 停止采样，manifest 的 `pending_at_shutdown` 报告仍占槽样本的 request ID、
camera、sequence、ready 状态和预留字节。等待模式最后检查一次结果；尚未到期且有合法结果
就原样配对，否则保存 `unavailable_shutdown`（已到期则为 `unavailable_timeout`），
绝不补造 result。随后把缓存样本交给写盘线程并排空队列；仅停机允许等待磁盘，
队列小于相机数也不会因此丢弃 pending。最终 manifest 同时保存等待开关、超时和共同预算范围。
写盘错误使会话 `failed`，不吞掉失败；退出码 0 表示保存过样本，1 表示写盘失败，
2 表示没有保存任何样本。不可恢复的异常也非零退出。
强制杀进程或断电可能留下 `recording` 状态与未入索引的孤立文件；回放只读已提交索引，
索引最后一行截断则明确报错，不静默把不完整会话报告成完整录制。

## 离线回放与校验

以下命令不接触活跃 exchange，也不启动相机或模型：

```bash
# 逐帧校验 metadata/image/cloud hash、尺寸与身份，输出真实样本数及观察采样率
python scripts/perception/field_replay.py --session /实际/field-sessions/会话目录

# 按记录的采样时间间隔播放；窗口持续显示 SAMPLED RECORDING - NOT 30 FPS
python scripts/perception/field_replay.py --session /实际/会话目录 --show --speed 1

# 输出经校验的逐帧 metadata JSONL；采样声明与最终摘要仍打印到 stderr
python scripts/perception/field_replay.py --session /实际/会话目录 --jsonl
```

**这是录制采样，不是原始 30 FPS 视频。** `--speed` 仅缩放原采样间隔，
不插值、不复制帧、不重新生成 30 FPS 时间戳。`--realtime` 可让 JSONL 也按采样间隔输出。
默认无 GUI、无 sleep，顺序校验所有样本。`--show` 使用已有 OpenCV GUI 支持，Escape 退出。
`observed_sample_hz` 为每路 `(保存样本数-1)/(最后采样时间-首次采样时间)`，单帧为 null；
不等同相机帧率、推理速度或同步十路视频。
离线校验保留原 host_monotonic 时间，不拿新主机/新启动的当前时间判定录制样本过期。

Python 消费者可将 `scripts/perception` 加入模块路径后使用
`field_replay.iter_samples(session_dir)`，逐个得到 `(metadata, encoded_image_bytes)`；
用 `decode_image()` 得到 BGR，云路径相对于录制会话目录。
迭代器不进行推理；需要新的吞吐实验时由主代理选择模型版本与实验方案。

## 合成验证

```bash
PYTHONDONTWRITEBYTECODE=1 python -m pytest -p no:cacheprovider tests/test_field_record_replay.py -q
```

测试仅在 pytest 临时目录构建合成 exchange/云/假模型文件，覆盖十路去重和不写源目录、
匹配结果、`publish A → 缓存 A → publish B → late result A` 的原图/完整云/settings 身份隔离、
generation 变更、跨路结果乱序后的采样顺序、等待超时及帧龄截止、后端 error、停机 pending、
完整云逐字节保留、历史停止拒绝、队列过载、缓存/活动写盘共享内存预算及结果增长超限、
写盘失败、路径越界、
损坏检测以及 CLI 离线往返；不依赖实机、服务、SDK、真实模型或 GPU。

## 离线导出可观看 MP4

录制完成后可从保存的 NPY/PNG/JPEG 与 request 时间戳导出每路两份 H.264 MP4。
编码全部在离线命令中执行；录制器与实时 worker 不调用视频编码器。
本轮已在独立环境验证 `av==16.1.0` 的 CPU `libx264` 编码和 MP4 解码，
没有修改 `.venv-perception`。本机可直接使用：

```bash
/home/agpc/.cache/agps-field-video/venv/bin/python scripts/perception/field_replay.py \
  --session /实际/field-sessions/会话目录 --export-video

# 可选：指定一个尚不存在的独立输出目录
/home/agpc/.cache/agps-field-video/venv/bin/python scripts/perception/field_replay.py \
  --session /实际/会话目录 --export-video /独立/新视频目录 --tail-seconds 0.2
```

其他机器可在独立环境安装唯一新增依赖；不必给实时推理环境安装：

```bash
python -m venv --system-site-packages ~/.cache/agps-field-video/venv
~/.cache/agps-field-video/venv/bin/python -m pip install --only-binary=:all: av==16.1.0
```

环境还需现有 NumPy/OpenCV，编码器明确选择软件 `libx264`，单编码器一个线程，不调用 GPU。
PyAV 的时间基数及 packet duration 定义参见
[时间戳接口](https://pyav.basswood.io/docs/stable/api/time.html) 和
[packet 接口](https://pyav.basswood.io/docs/stable/api/packet.html)。

当前计划按 `--sample-hz 5` 至 `--sample-hz 10` 采样真实 request；这是最大轮询频率，
实际样本率可能更低。录制写盘队列仍受 `--queue-frames` 和 `--queue-mib` 约束；
过载丢帧通过录制 manifest 的 `stats` 原样进入导出报告，不通过视频补帧掩盖。

默认输出到新建的 `会话/videos/`：

- `cam1-001-original.mp4`：原图内容保持原尺寸，上方新增 96 像素说明栏。
- `cam1-001-overlay.mp4`：在对应原图上叠加该帧已保存、身份匹配的检测框、置信度、
  track ID 和距离；距离未知就显示 unknown，结果缺失显示 RESULT UNAVAILABLE。
  空检测显示零检测，不声称无人。不会重新推理，也不借用其他帧检测。
- 其余有样本的相机生成相同文件。serial、generation 或尺寸变化会开启 `002` 等新片段，
  不缩放、拉伸或混合不同源身份。没有样本的相机列入 `cameras_without_samples`，不造空视频。
- `video_frames.jsonl`：每个视频帧对应的源 request ID、serial、generation、frame ID、
  原始时间戳、sample sequence、视频片段/帧号、PTS、duration、原图路径/hash 和结果可用状态。
- `export.json`：导出状态、编码版本、源 manifest hash、模型/标定 provenance、录制计数、
  逐路样本数、实际观察采样率、缺口与重复指标。

两份视频均持续标注 **SAMPLED RECORDING - NOT ORIGINAL 30 FPS VIDEO**。
MP4 是便于观看的有损副本；测量和像素级复核仍使用原始 NPY/images。奇数尺寸仅在右/下边缘
补黑到偶数；很窄的原图右侧补黑到 960 像素以容纳说明栏，原图区域不缩放。

**时间规则：**采用 VFR，每个真实样本只编码一次，PTS 来自
`request.received_monotonic - 当前片段首帧时间`，精度为微秒。
相邻样本的真实源时间差作为该帧 duration；中间缺口保持为显示停留，不补帧、不插值。
最后一帧没有后继观测，使用明确声明的 `--tail-seconds`（默认 0.2 秒）作显示时长，
索引标注 `terminal_hold=true`；它不参与“观察采样率”的计算。
不支持用 `--speed` 改变导出时间轴，也不提供“导出 30 FPS”选项。
播放器显示的容器平均帧率、编码器 rate hint 都不能当作相机或推理 FPS。

**指标口径：**

- `observed_source_sample_hz`：`(样本数-1)/(末帧源接收时间-首帧源接收时间)`；
  `observed_poll_sample_hz` 使用录制端采样时间计算。单帧均为 null。
- `sampling_gap_events`：相邻录制采样间隔大于 `1.5 / requested_sample_hz` 的次数；
  `estimated_missing_sample_slots` 估算目标采样节拍的缺口，**不是设备实际丢帧数**。
- `numeric_source_id_gap_sum`：同 serial/generation 内递增数字 frame ID 的跳号总量；
  可能来自主动降采样、上游覆盖或丢失，不将其自动归因为硬件掉帧。
- `source_identity_duplicates`：重复源身份使导出失败，不把重复源包装成成功的新样本。
- `consecutive_equal_pixel_frames`：不同源帧的像素恰好相同也如实统计和保留，静止场景不被误删。
- `inserted_duplicate_frames=0`：编码器没有额外插入复制帧。显示长时间停留不是新增源帧。
- `source_camera_fps`、`missing_source_frames` 保持 null；没有依据不能给出原始 30 FPS 丢帧率。

只有已结束且非零帧的会话可导出；输出目录必须全新且位于活跃 exchange/云目录之外。
先校验源 metadata、图像和云的 hash，再编码；损坏或编码失败时 `export.json` 标记 failed，
清理该次未完成 MP4，保留失败诊断，不覆盖已有视频或源录制。

完整导出测试需要使用上述独立环境运行：

```bash
PYTHONDONTWRITEBYTECODE=1 ~/.cache/agps-field-video/venv/bin/python -m pytest \
  -p no:cacheprovider tests/test_field_record_replay.py -q
```

测试实际编码并解码 VFR MP4，核对帧数、PTS、duration、双路原图/叠加、缺口统计、
重复像素、尺寸/generation 分段、空会话拒绝和损坏清理；不只是模拟编码 API。
