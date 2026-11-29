# YOLO backend 与独立 TensorRT 实验

## 调用协议（供 worker 批处理调度接入）

`load_backend(config)` 仍然只要求 `predict(image_bgr, camera, generation) -> list[dict]`。
新可选能力：

```python
backend.set_frame_context(request_cam1)  # 沿用现有可选 hook
backend.set_frame_context(request_cam2)
outputs = backend.predict_batch(
    [image_cam1, image_cam2],
    cameras=["cam1", "cam2"],
    generations=[generation_cam1, generation_cam2],
)
# outputs[i] 对应输入 i；其中每个 dict 完全沿用 predict 的 detection schema。
```

- `images/cameras/generations` 接收 list 或 tuple，长度必须一致。一个 batch 内 camera
  必须唯一，因为现有 `set_frame_context` 每个 camera 只保存一个上下文。空 batch 返回
  `[]`，不加载模型；非空 batch 恰好调用一次 Ultralytics `predict`。
- 每张图为非空 HWC uint8 BGR ndarray；允许不同原图尺寸，由 Ultralytics 做 letterbox。
  结果严格保留输入顺序；校验结果数量以及可用的 `orig_shape`，不能通过 zip 静默丢帧。
  每张图单独裁剪原图像素坐标，无检测对应 `[]`。
- 跟踪开启时 camera 仍为 `cam1..cam10`，generation 必须非空；跟踪关闭时允许其他
  非空 camera 名。重复 camera、不合法元数据/图像会在模型调用之前报 `ValueError`。
- `conf/iou/imgsz/classes` 沿用 `set_runtime_settings`，`half/device/max_det` 沿用启动
  配置；CPU 强制 `half=False`。新增可选 `rect` 透传，仅用于实验设置，不改变既有默认值。
- `predict` 仍向 Ultralytics 传单个 ndarray，`predict_batch` 传 ndarray 列表。
  两者共享结果解析、类别过滤选项、坐标裁剪和跟踪上下文处理。
- 批量推理/解析/跟踪任一阶段出错，整批抛异常；批量跟踪暂存，成功后才提交并消费上下文。
  失败保留全部跟踪状态与上下文，调用者重试前可以覆盖上下文或按 camera `reset`。
  不隐藏重试、不吞 OOM、不自动拆分 batch；这些属于 worker 调度策略。
- worker 应 feature-detect `callable(getattr(backend, "predict_batch", None))`，缺失时
  继续逐图 `predict`。settings、context、reset、推理必须在同一拥有者线程串行执行。
  本次没有修改 worker、exchange、UI 或 config。

## 当前检查结果与版本选择边界

2026-11-01，只读环境检查：Linux aarch64、NVIDIA Thor、driver 595.78；
`.venv-perception` 为 Python 3.12.3，Ultralytics **8.3.221**、torch **2.10.0+cu130**。
该 venv 未安装 TensorRT、ONNX、onnxslim。后续只读调查确认**系统 Python 可直接 import
TensorRT 10.16.2.10**；该系统绑定也可在 venv 的一次性子进程中按路径显式加载。
建议将现有系统版本作为首个隔离实验候选；这只验证了 import/API，不代表引擎构建或推理
兼容性通过。调查阶段没有运行 GPU 推理/导出或安装依赖。

后续已按用户授权在 `data/perception/environments/trt-fp16` 准备隔离环境，复制基线
site-packages 和系统 TensorRT 绑定，安装锁定 ONNX/protobuf；import 与 require_isolation
通过。pip check 有与原环境完全相同的 cuSPARSELt SBSA wheel tag 提示，已单独记录。
尚未运行 GPU 导出/benchmark，须等用户通知。详情及 freeze/依赖证据见下述环境文档。

完整路径、实际 import 结果、具体隔离安装方案、现有 `608×960` 输入形状证据见
[TensorRT 环境调查](TENSORRT_ENVIRONMENT.md)。

后续由主代理协调候选版本与 GPU 实验时段。按 NVIDIA 支持矩阵核对 aarch64、Thor、
驱动、CUDA 13，再对每个候选独立环境实测。现有 8.3.221 的 exporter 还使用
`Builder.platform_has_fast_fp16/platform_has_fast_int8`、`BuilderFlag.FP16` 和
`NetworkDefinitionCreationFlag.EXPLICIT_BATCH`；脚本检查这些 API，不假设新主版本兼容。
脚本要求精确 `--expected-trt`，固定既有 torch/Ultralytics 版本，禁止用默认“最新版本”
掩盖实验变量。官方资料：

- [Ultralytics TensorRT 导出参数与引擎可移植性](https://docs.ultralytics.com/integrations/tensorrt/)
- [NVIDIA TensorRT 支持矩阵](https://docs.nvidia.com/deeplearning/tensorrt/latest/getting-started/support-matrix.html)

API 细节优先对照本地 8.3.221 源码；上述网页会随最新版更新。TensorRT engine 与构建
硬件/runtime 相关，manifest 中成功导出不等于可跨机使用或精度验收通过。

## 工具命令

工具只有标准库顶层 import。默认 `inspect` 无 ML import / CUDA 初始化 / 推理，只读 Python
包元数据和 `nvidia-smi` 设备驱动信息，可直接在既有环境运行：

```bash
.venv-perception/bin/python scripts/perception/tensorrt_experiment.py inspect
python3 scripts/perception/tensorrt_experiment.py inspect --probe-tensorrt
.venv-perception/bin/python scripts/perception/tensorrt_experiment.py inspect \
  --probe-tensorrt --tensorrt-package /usr/lib/python3.12/dist-packages/tensorrt
python3 scripts/perception/tensorrt_experiment.py --help
```

`--probe-tensorrt` 才会在独立 `python -B` 子进程 import TensorRT，并记录模块/共享库
路径和 exporter API；不创建 Builder/Runtime/engine，不 import torch。显式包路径仅
作用于该探针，不会改变 venv 或给 export/benchmark 隐式添加系统 site-packages。
探针失败记录在 `tensorrt_import.status/error`，inspect 本身仍可成功返回完整诊断 JSON。

以下 GPU 命令仅供主代理协调后执行，本次未执行。先单独准备例如
`.venv-tensorrt-candidate`（`include-system-site-packages = false`），使用已锁定基线依赖
和候选 TensorRT/ONNX 的完整固定版本 wheel/lock。不要升级全局 CUDA/torch，
不要安装进现有 `.venv` / `.venv-perception`，不要用共享 site-packages 覆盖生产环境。
本工具不创建 venv、不提供自动依赖安装、不下载权重。`simplify=False` 避免额外引入
onnxslim / onnxruntime；缺失依赖直接报告失败。Ultralytics autoinstall 被关闭，Python
审计 hook 阻止 DNS/IP 连接；这不是对原生库网络行为的 OS 沙箱。

```bash
export PERCEPTION_TRT_PYTHON="$PWD/.venv-tensorrt-candidate/bin/python"
export TRT_VERSION='填入已准备的候选精确版本'
export YOLO_WEIGHTS='/绝对路径/yolov8m.pt'

bash scripts/perception/tensorrt.sh inspect

bash scripts/perception/tensorrt.sh export \
  --model "$YOLO_WEIGHTS" --expected-trt "$TRT_VERSION" \
  --imgsz 960 --batches 1 2 4 --device 0 --workspace 4 \
  --output data/perception/trt-candidate-export --execute

bash scripts/perception/tensorrt.sh benchmark \
  --model "$YOLO_WEIGHTS" --expected-trt "$TRT_VERSION" \
  --engine-dir data/perception/trt-candidate-export \
  --images data/perception/examples/bus.jpg data/perception/examples/zidane.jpg \
  --imgsz 960 --batches 1 2 4 --warmup 5 --runs 30 \
  --output data/perception/trt-candidate-benchmark --execute
```

输出目录必须是新目录，不覆盖已有证据。示例图片仅用于工具验证；十路效果评估应换成
真实相机代表帧。省略 `--engine-dir/--expected-trt` 可在独立环境只测 PyTorch batch 基线。
export/benchmark 没有 `--execute` 时直接拒绝 GPU 工作；仍需要主代理协调资源时段。

## 导出、测量与回退含义

- 默认每个 batch 导出独立静态 `[B,3,960,960]` 引擎，`half=True`、`dynamic=False`、
  `nms=False`、`simplify=False`、默认 ONNX opset 17；输入 `.pt` 被复制到实验子目录，
  exporter 只在该目录写 ONNX/engine。`half=True` 是构建请求，实际层精度不作保证。
  可用 `--input-shape H W` 明确矩形尺寸，例如现有相机 `--input-shape 608 960`；
  默认尺寸可由 `--imgsz` 改，但每次导出和 benchmark 的 input_shape 必须匹配。
- PyTorch 与 TensorRT 均用 `rect=False`，固定相同目标形状的 letterbox、conf/iou/classes/
  max_det，均走本次 `YoloBackend.predict_batch` 的结果转换，关闭 tracking。因此这是
  **等预处理的后端对比**；默认方形不能直接当作线上 `rect=True` 的提升率。
  当前全尺寸 `1920×1200` 相机可用显式 `608×960` 目标得到相同 resize/padding。
  `--classes 0` 可对齐当前 worker 的 person-only 设置；默认仍为六类。
- 每个 runtime/batch 使用独立进程；每个变体单独 cold call 和 warmup，定时区间前后
  CUDA synchronize。记录 batch mean/p50/p95、总 images/s、摊销 ms/image、原始采样、
  输入图片 hash/shape、检测数量和最后一批检测。batch 延迟不等于单图排队延迟。
  统计含预处理/推理/NMS/CPU 结果转换，排除文件 IO、跟踪、worker 调度及融合。
- 冷调用用一次性 preprocess hook 记录实际输入 tensor 的 shape/dtype，并校验目标尺寸；
  hook 随即恢复，正式计时不再包装 preprocess。每张图保留首个已解码结果用于离线对照，
  不额外运行推理。`tensorrt_compare.py --manifests ... --output ...` 可汇总多个 benchmark
  manifest，比较同图检测数量、同类匹配 IoU、置信度差和坐标差；这不是标注数据集精度验收。
- manifest 记录源权重 SHA256、引擎 SHA256/字节数、精确包版本、GPU/驱动、export
  参数、计时和错误；每个子任务保留 `job.json/result.json/process.log`，父 manifest
  逐项写入。记录 runtime_info 的实际**输入绑定精度**，不能据此断言所有 TensorRT 层
  都是该精度。精度一致性/标注数据评估仍需单独验收，`accuracy_validated=False`。
- benchmark 总是先测每个 batch 的 PyTorch。缺失引擎、checksum/尺寸/版本不匹配、
  TensorRT 加载/推理异常、子进程崩溃或超时，均记为失败；只有该 batch 的 PyTorch
  基线实测成功才标记 `fallback_runtime="pytorch"`。不会将回退数据标成 TensorRT 成绩。
  任一变体失败，manifest 为 `partial_failure`，退出码 1；参数/环境拒绝为 2。
- 这是**独立实验回退**，没有线上自动切换。正常 `YoloBackend._load()` 仍只接收本地
  `.pt`；工具内部显式注入 engine 模型。线上继续原 PyTorch 路径，不读取实验 manifest。
  将来接入静态 engine 必须单独设计 batch/尺寸 profile 与 runtime imgsz 变更处理，
  不能把这里的静态引擎直接替换到可动态改 imgsz 的运行配置。

## 无 GPU 验证

```bash
python3 -m pytest -q tests/test_perception_backend_batch.py tests/test_perception_backend_tensorrt.py
bash -n scripts/perception/tensorrt.sh
```

测试使用假模型/假子进程，覆盖批量结果顺序、不同尺寸、长度/形状错误、tracking 回滚、
settings/CPU half 语义、环境保护、batch 1/2/4 规划、崩溃/超时、manifest 校验与回退。
