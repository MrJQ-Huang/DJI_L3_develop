# TensorRT 环境与形状调查（2026-11-01）

初次调查仅执行包/驱动元数据读取、共享库路径读取及 TensorRT Python bindings import，
当时没有安装依赖。后续用户授权创建指定隔离环境，已按下节执行复制及安装。
两个阶段都没有创建 TensorRT Builder/Runtime/engine，没有运行 GPU benchmark/导出，
没有切换线上环境。是否可占用 GPU 仍由主代理确认；旧 health 文件不能代替该确认。

## 已准备的隔离环境

- 目录：`data/perception/environments/trt-fp16`；解释器使用其 `bin/python`。
- 通过 `python3 -m venv --without-pip` 重建 bin/python 与 pyvenv.cfg，随后
  `cp -R --preserve=mode,timestamps --reflink=auto` 复制原 site-packages；没有复制原 bin。
  检查 29,833 个对应文件，没有与原环境共用 inode，也没有外部 site-packages 符号链接。
  在新环境用已有 pip 25.3 wheel 重装 pip，入口 shebang 指向新环境。
- 已复制系统 TensorRT 10.16.2.10 绑定及 dist-info；新增锁定 onnx 1.17.0、protobuf 5.29.5。
  torch 2.10.0+cu130、torchvision 0.25.0+cu130、Ultralytics 8.3.221、numpy 2.2.6 均保持原版本。
- `require_isolation()`、精确版本检查、torch/torchvision/TensorRT/ONNX 与
  `ultralytics.utils.export.torch2onnx` import 均通过；模块实际路径全部在新 venv 内。
  import 检查设置 `CUDA_VISIBLE_DEVICES=''`，结束时 `torch.cuda.is_initialized()` 为 false。
- 原环境的 pip freeze 与选定文件 SHA256 未变；系统原生库没有改动。
- **已知例外**：pip check 在新旧两个环境都返回相同提示：
  `nvidia-cusparselt-cu13 0.8.0 is not supported on this platform`。
  原锁定 wheel 文件名为 aarch64，但内部 WHEEL Tag 为 `py3-none-manylinux2014_sbsa`，
  pip 不识别；其 `.so` 为 aarch64 ELF。未修改供应商元数据或替换基线包，也不将 pip check
  报告成完全通过。该例外不阻止上述 import，但 GPU 兼容性仍需后续受控实验。

状态为 **ready_with_inherited_platform_tag_warning**：依赖及隔离检查已完成，
可等待主代理通知后做矩形 shape 导出，当前没有 GPU 执行授权。

证据均保存在新环境的 `provisioning/`：`readiness.json`、`pip-freeze.txt`、
`copy-isolation.json`、`pip-check-comparison.json`、安装 hash lock/report/log、
`tensorrt-binding-ldd.txt`、`tensorrt-binding-readelf.txt`、`system-tensorrt-packages.txt`
及 `inspect.json`。Python 包隔离；TensorRT 的原生 `.so` 只读复用系统库，具体路径已记录。

后续可设置 `PERCEPTION_TRT_PYTHON="$PWD/data/perception/environments/trt-fp16/bin/python"`。
下面旧方案中的 `.venv-tensorrt-system-10.16.2.10` 为调查阶段示例，实际创建路径以上述
用户指定路径为准；没有额外创建该示例 venv。

## 当前 import 结论与可复用路径

| 解释器/模式 | 实际结果 |
| --- | --- |
| `/usr/bin/python3` 普通 `import tensorrt` | 成功，`10.16.2.10` |
| 仓库 `.venv-perception/bin/python` 普通 import | 失败，`ModuleNotFoundError` |
| 同一 venv，一次性子进程用 spec 加载系统 tensorrt 包 | 成功，`10.16.2.10`，未 import torch |

系统 TensorRT 并非缺失，只是原 venv 隔离了系统 site-packages。实际路径：

- Python 包：`/usr/lib/python3.12/dist-packages/tensorrt/`。
- Python 扩展：`/usr/lib/python3.12/dist-packages/tensorrt/tensorrt.so`。
- 绑定元数据：`/usr/lib/python3.12/dist-packages/tensorrt-10.16.2.10.dist-info/`。
- 普通 import 实际加载：`/usr/lib/aarch64-linux-gnu/libnvinfer.so.10.16.2`、
  `libnvinfer_plugin.so.10.16.2`、`libnvonnxparser.so.10.16.2`。
  ldconfig 入口位于 `/lib/aarch64-linux-gnu/*.so.10`，在此主机解析到上述版本文件。
- 驱动库：`/opt/nvidia/l4t-gpu-libs/openrm/libcuda.so.1.1` 也随绑定加载；这不等于
  执行推理。本次没有调用 GPU 初始化 API 或构造 Builder/Runtime。
- 已存在 `/usr/bin/trtexec`、`/usr/src/tensorrt/bin/trtexec`；本次没有执行它们。
- 已有基线 wheelhouse：`data/perception/wheels/`；对应锁文件
  `requirements/perception-bootstrap.txt` 和 `requirements/perception-cu130.lock.txt`。
- 当前本地权重：`data/perception/models/yolov8m.pt`，52,136,884 bytes。

dpkg 的 `python3-libnvinfer`、`libnvinfer10` 等版本为 **10.16.2.10-1+cuda13.2**。
主机 JetPack 元包为 7.2.1-b49 / L4T 39.2.1；系统 CUDA Toolkit 13.2.2、
cuDNN 9.20.0，驱动 595.78。该组合与
[NVIDIA JetPack 7.2.1 发布说明](https://developer.nvidia.com/embedded/jetpack/downloads)
列出的 CUDA 13.2.2、TensorRT 10.16.2 一致。

原 venv 另有 torch **2.10.0+cu130**、torchvision **0.25.0+cu130**、
Ultralytics **8.3.221**、numpy **2.2.6**。系统 Toolkit 版本与 torch wheel 的构建
版本不是同一字段，不应为了数字一致而升级 torch。当前 shell 的 `LD_LIBRARY_PATH`
还含 MVS 路径和 `/usr/local/cuda-13.2/lib64`；实验必须记录它，不能将 import 成功
解释为 torch cu130 与系统 TensorRT/cu132 的联合 GPU 执行已验证。

只读 probe 已检查以下 API 均存在：

```text
Builder.platform_has_fast_fp16
Builder.platform_has_fast_int8
BuilderFlag.FP16
NetworkDefinitionCreationFlag.EXPLICIT_BATCH
```

它们是本地 8.3.221 exporter 使用的 API。**10.16.2.10 是优先候选，不是已通过
YOLO engine 实测的最终版本**。导出、加载、准确性及 batch1/2/4 吞吐仍待协调。

可重复的只读查询：

```bash
python3 -B scripts/perception/tensorrt_experiment.py inspect --probe-tensorrt
.venv-perception/bin/python -B scripts/perception/tensorrt_experiment.py inspect --probe-tensorrt
.venv-perception/bin/python -B scripts/perception/tensorrt_experiment.py inspect \
  --probe-tensorrt --tensorrt-package /usr/lib/python3.12/dist-packages/tensorrt
```

## 必要的隔离准备方案（命令未执行）

优先复用现有系统 TensorRT，不再安装另一套 TensorRT/cu13 wheels。新建独立 venv，
在其中恢复完全相同的 torch/Ultralytics 基线，**只复制 TensorRT 包及其 dist-info**。
原生库仍只读复用系统版本；这隔离 Python 依赖和写入范围，不隔离 GPU 或主机原生库。
不要把整个 `/usr/lib/python3.12/dist-packages` 加入 PYTHONPATH，也不要启用
`--system-site-packages`。不修改原 `.venv-perception`。

以下全部命令供主代理批准安装阶段后执行，不属于本次已执行动作。从仓库根目录开始：

```bash
export TRT_ENV="$PWD/.venv-tensorrt-system-10.16.2.10"
test ! -e "$TRT_ENV"
python3 -m venv "$TRT_ENV"
export PERCEPTION_TRT_PYTHON="$TRT_ENV/bin/python"
```

生成指向已有 wheelhouse 的离线带哈希锁，不直接使用含 HTTPS URL 的原锁冒充离线安装：

```bash
python3 - <<'PY'
import os, sys
from pathlib import Path
sys.path.insert(0, 'scripts/perception')
from environment_manifest import entries, sha256
target = Path(os.environ['TRT_ENV'])
wheelhouse = Path('data/perception/wheels').resolve()
lines = ['--no-index']
for item in entries():
    wheel = wheelhouse / item['filename']
    if not wheel.is_file() or sha256(wheel) != item['sha256']:
        raise SystemExit(f'Missing/corrupt locked wheel: {wheel}')
    lines.append(f"{item['name']} @ {wheel.as_uri()} --hash=sha256:{item['sha256']}")
(target / 'baseline-local.lock.txt').write_text('\n'.join(lines) + '\n')
PY

"$PERCEPTION_TRT_PYTHON" -m pip install --no-index --no-deps --require-hashes \
  -r "$TRT_ENV/baseline-local.lock.txt"
```

只把已验证可 import 的 bindings 复制到实验 venv；没有全局安装、没有覆盖原文件：

```bash
"$PERCEPTION_TRT_PYTHON" - <<'PY'
import shutil, sysconfig
from pathlib import Path
source = Path('/usr/lib/python3.12/dist-packages')
target = Path(sysconfig.get_paths()['purelib'])
for name in ('tensorrt', 'tensorrt-10.16.2.10.dist-info'):
    shutil.copytree(source / name, target / name)  # 已有目标时报错，不覆盖
PY
```

缺失的导出依赖建议固定 **onnx 1.17.0 + protobuf 5.29.5** 作为首轮候选；
onnx 的依赖为 numpy>=1.20、protobuf>=3.20.2，原 numpy 2.2.6 保持不动。
已经只读查询官方 PyPI 元数据：
[onnx 1.17.0](https://pypi.org/project/onnx/1.17.0/) 有 cp312 aarch64 wheel，
[protobuf 5.29.5](https://pypi.org/project/protobuf/5.29.5/) 有 cp38-abi3 aarch64 wheel，
适用于此 Python 3.12。下面 hash 来自该元数据；本次没有下载或安装这些 wheel，
也没有声称此组合导出已通过。

```bash
cat > "$TRT_ENV/export-extra.lock.txt" <<'LOCK'
onnx @ https://files.pythonhosted.org/packages/f0/6c/f040652277f514ecd81b7251841f96caa5538365af7df07f86c6018cda2b/onnx-1.17.0-cp312-cp312-manylinux_2_17_aarch64.manylinux2014_aarch64.whl --hash=sha256:3d955ba2939878a520a97614bcf2e79c1df71b29203e8ced478fa78c9a9c63c2
protobuf @ https://files.pythonhosted.org/packages/6c/04/98f6f8cf5b07ab1294c13f34b4e69b3722bb609c5b701d6c169828f9f8aa/protobuf-5.29.5-cp38-abi3-manylinux2014_aarch64.whl --hash=sha256:fa18533a299d7ab6c55a238bf8629311439995f2e7eca5caaff08663606e9015
LOCK

"$PERCEPTION_TRT_PYTHON" -m pip install --no-deps --require-hashes \
  -r "$TRT_ENV/export-extra.lock.txt"
"$PERCEPTION_TRT_PYTHON" -m pip check
"$PERCEPTION_TRT_PYTHON" -B scripts/perception/tensorrt_experiment.py inspect --probe-tensorrt
```

`--no-deps` 避免更改基线依赖；pip check 必须通过。若主代理要求完全离线，先在获准的
下载阶段准备并校验上面两个 wheel，再将锁内 URL 改成对应本地 `file://` URI，保留 hash。
`simplify=False` 且本地 Ultralytics 使用 `torch.onnx.export(..., dynamo=False)`，
首轮不需要 onnxslim、onnxruntime、onnxscript 或 torch-tensorrt。
不要运行现有 `reproduce_environment.py` 代替这些步骤：它后半段会主动执行 GPU 推理。

完成安装后先读版本/import/pip check，再等待主代理开放 GPU 时段；不要在验证 import
时构造 TensorRT Builder/Runtime。后续联合运行若出现 CUDA/库冲突，应保留失败 manifest
并由主代理选择另一独立候选，不在原环境临时升级 CUDA/torch。改变 `LD_LIBRARY_PATH`
也仅能作用于实验子进程，不能修改全局 shell/服务配置。

## 当前 YOLOv8m 的 rect 输入形状

证据均是读取既有文件，没有新运行模型：

- `data/perception/runtime/.host-worker.json` 指向 `yolov8m.pt`；health 显示当前
  FP16、imgsz 960、conf .30、iou .70、classes `[0]`、settings revision 6。
- `data/perception/verification/detection-quality/manifest.json` 的 cam1..cam10
  留存帧均为 HWC `[1200,1920,3]`。
- `data/perception/verification/motion-20261101/model-bench/results.json` 中既有
  GPU FP16/FP32 实测 rows 的 `input_tensor_shape` 均为 **`[1,3,608,960]`**；
  权重 SHA256 为 `5d4a90cdc7a21786cc59cd19778e9eafff836df9e2da32524737c7ee6efe4fe5`；
  本次只读计算当前 `.pt` 的 SHA256，确认与该记录一致。
- 本地 Ultralytics 8.3.221 的 `engine/model.py` 中 predict 方法默认 `rect=True`，
  即使 `cfg/default.yaml` 的训练默认 `rect=False`，也不能据后者判断 predict。
  `engine/predictor.py:pre_transform` 仅在整批原始 shape 相同、rect=True 且 PT
  或支持动态形状的 backend 时启用自动最小矩形 padding。

计算：原图 1200×1920，缩放比例 .5，得到 600×960；stride=32，
`(960-600) % 32 = 8`，上下各补 4，实际为 **608×960**。
因此同尺寸相机组成的 batch1/2/4，在 PT rect=True 下是 `[B,3,608,960]`。
不同原始 shape 即使长宽比相同，也会使 `same_shapes=False`，退回 960×960。
静态 engine 的 `dynamic=False` 也不会自动启用最小矩形 padding。

| 设置 | 1200×1920 原图的模型输入 |
| --- | --- |
| PT imgsz=960、rect=True、批内原图 shape 相同 | `[B,3,608,960]` |
| PT imgsz=960、rect=True、批内混合原图 shape | `[B,3,960,960]` |
| 原实验默认 rect=False、方形 export | `[B,3,960,960]` |
| 新参数 `--input-shape 608 960`、双方 rect=False | `[B,3,608,960]` |

方形输入像素量是实际矩形输入的 **960/608≈1.579 倍**，不能把它直接作为当前线上
960 rect 的吞吐基线，也不能据像素比推导实测加速比。对已知 1200×1920 相机，显式
608×960、rect=False 得到与旧 rect=True 完全相同的缩放/padding；其他尺寸需重新验证。

脚本现支持 export/benchmark 都传 `--imgsz 960 --input-shape 608 960`，并把
`input_shape` 写入 manifest、校验导出与测量的 H/W 匹配。benchmark 再传 `--classes 0`
即可对齐当前 person-only 过滤。默认仍是方形，旧调用不变。
benchmark 现已通过冷调用的一次性 preprocess hook 记录实际 input_tensor_shape/dtype；
正式计时前恢复原 preprocess。以下是有 GPU 授权时的命令示例：

```bash
bash scripts/perception/tensorrt.sh export \
  --model data/perception/models/yolov8m.pt --expected-trt 10.16.2.10 \
  --imgsz 960 --input-shape 608 960 --batches 1 2 4 \
  --output data/perception/trt-system-10.16.2-rect-export --execute

bash scripts/perception/tensorrt.sh benchmark \
  --model data/perception/models/yolov8m.pt --expected-trt 10.16.2.10 \
  --engine-dir data/perception/trt-system-10.16.2-rect-export \
  --imgsz 960 --input-shape 608 960 --batches 1 2 4 --classes 0 \
  --images data/perception/verification/detection-quality/cam1-00.png \
           data/perception/verification/detection-quality/cam2-00.png \
  --output data/perception/trt-system-10.16.2-rect-benchmark --execute
```

静态 batch4 不接受临时 batch1/2；调度不足 batch 时需要选择匹配引擎或 PyTorch。
runtime imgsz 发生改变、相机尺寸混合时也需 profile/引擎路由或明确回退。本工具保留
独立实验回退，不改变 worker/线上 backend 的 `.pt` 加载规则。
