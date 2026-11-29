# 官方 BEVFusion 输入对照：复现层级与可执行工具

本工具只检查现有公开 demo 的官方输入路径与本机 wrapper，不下载完整 nuScenes，
不修改原模型、配置、标定、录包或封存报告。固定 MMDetection3D v1.4.0 提交
`fe25f7a51d36e3702f961e198894580d83c4387b`，使用原公开 L/CL checkpoint。

## 当前能验证到哪一层

| 层级 | 本工具检查内容 | 限制 |
|---|---|---|
| CPU plan | 源码提交、配置/权重/资产 SHA、Compose 配置、demo 缺少真实 sweeps | 不加载模型，不比较输出 |
| CPU inputs | 实际官方 inference API → Compose → Pack/collate → Det3DDataPreprocessor，与真实 wrapper fixture 入模 tensor 比较 | 不构建模型，不比较预测 |
| GPU outputs（主控调度） | 同一 checkpoint、同一本机兼容模型上，官方输入路径与 wrapper 的原生十类预测对照，另做 wrapper 重复前向 | 不是独立官方 SpConv 后端 reference |
| 独立官方后端/数据集 AP | 当前不具备 | 没有独立官方输出 reference，也未运行 nuScenes validation/evaluator |

所有报告均明确 `ap_reproduced=false`、`independent_official_backend_reference=false`、
`accuracy_accepted=false`、`deployment_allowed=false`。输入一致、同模型输出一致或
公开 demo 能前向，都不能称为官方 AP/NDS 复现或现场精度通过。

输入变换源码从原始固定副本逐文件核对 git blob，同时检查工作副本对应文件相同。
runtime 其余兼容代码必须与既有 model-manifest 的封存 hash 一致。GPU阶段重用
`OfficialBackend` 的 strict checkpoint 加载及已审查的 KRSC→RSCK 兼容转换；双方共用
这个本机模型。可独立对照的是上游预处理路径，GPU算子/权重转换没有新增独立reference。

## 命令

默认纯 CPU 规划，标准库可执行，不导入 torch/mmengine、不加载 checkpoint 到模型：

```bash
python3 -B scripts/bevfusion/compare_official_pipeline.py
```

默认比较 L 和 CL；`--mode L` 或 `--mode CL` 可限定。
固定版本输入所需的 MMDetection3D/MMCV/torch 环境已在现有独立容器中，
CPU 输入对照用以下命令（不启动 GPU、不构建模型）：

```bash
docker exec -e CUDA_VISIBLE_DEVICES= -e PYTHONDONTWRITEBYTECODE=1 agps-bevfusion \
  python -B scripts/bevfusion/compare_official_pipeline.py --stage inputs
```

CPU阶段对进程隐藏 CUDA，预处理器和探针 tensor 均在 CPU，结束检查
`torch.cuda.is_initialized()==false`。wrapper 使用不构建模型的输入捕获探针，
执行的仍是实际 `predict_fixture()`、`_predict_multiview_fixture()` / `predict()` 路径。
探针返回空占位结果只为让 wrapper 完成返回，**不保存或声称任何预测输出**。

GPU输出对照仅由主控在统一调度下运行，本轮工具实现者未执行：

```bash
docker exec -e PYTHONDONTWRITEBYTECODE=1 agps-bevfusion \
  python -B scripts/bevfusion/compare_official_pipeline.py --stage gpu --mode both
```

每个模式顺序执行原生 demo、单扫描受控、wrapper、wrapper_repeat，共4次前向；
逐个加载/释放L、CL，避免同时保留两套模型。模型保持 eval、冻结参数，捕获方法在
finally 恢复；比较前后参数/buffer版本及磁盘输入hash，结束释放后端。
离线 CL 使用 `qualification_only=True`，只绕过现场启用资格检查，不绕过权重/源hash
严格加载，不写活动配置，不激活 CL，不把 CAM01 复制成6路。

默认新建独立目录，例如
`data/bevfusion/runtime/optimization-20261110/official-plan-001`、
`official-inputs-001`、`official-gpu-001`。也可明确指定新输出：

```bash
python3 -B scripts/bevfusion/compare_official_pipeline.py --stage plan \
  --output data/bevfusion/runtime/optimization-20261110/official-my-plan-001
```

输出必须是 `data/bevfusion/runtime/optimization-20261110` 下**尚不存在**的run目录，
已存在即拒绝覆盖。输入路径可用 `--source`、`--official-source`、`--model-manifest`，
GPU另有 `--config`、`--device`；源码 pin 和实际checkpoint hash仍必须通过。
容差为 `--atol 1e-5 --rtol 1e-5`，metadata 同时记录 dtype、精确相等与数值容差相等，
不能把容差通过说成逐字节一致。所有类别 label 比较要求精确相等。

每个run包含 `manifest.json` 和 `report.json`，输入hash绑定运行环境中的实际绝对路径。
查看 completed/state，再看各模式比较的 all_close、shape、dtype、SHA、max_abs_error。
`completed=true` 表示比较执行完毕，**不表示每个比较都相同**；原生补帧路径的点云
差异会明确呈现。异常也写失败报告，不会悄悄换 reference 或跳过变换后宣告通过。

## 单扫描 demo、补帧和真实9 sweeps

固定公开 demo 仅有一个 `.pcd.bin`、一个 info pkl、六张真实 nuScenes 相机 JPEG。
pkl 不含 `lidar_sweeps`，没有可用历史 sweep 文件。官方 test pipeline 仍配置：

```text
LoadPointsFromFile(load_dim=5, use_dim=5)
LoadPointsFromMultiSweeps(sweeps_num=9, pad_empty_sweeps=True, remove_close=True)
PointsRangeFilter([-54,-54,-5,54,54,3])
Pack3DDetInputs
```

CL 在这个路径中额外执行真实六图 loader 及官方 ImageAug3D。
官方 inference API 没有给这个 demo 添加 `lidar_sweeps`，因此变换将关键帧保留一次，
再补9份去掉原点附近点的关键帧副本。关键帧第5列原ring被置0，复制的这些点也没有
真实时间差。**缺少 sweeps key 与显式空 sweeps list 的分支行为不同**；本工具直接
调用官方 API 保留原分支，不能暗中塞入空列表规避补帧。

真实 nuScenes 数据集多 sweep 则会读历史文件、变换各 sweep 到当前坐标并填写时间差，
与重复关键帧不同。官方 key scan＋9 sweeps 的训练/验证范围尚未在本工具重现。
当前现场 wrapper 明确是单完整扫描、time_lag=0；不能据 demo 执行成功宣称与多 sweep
训练输入等价。

工具分别保存两种比较：

- `native_demo_vs_wrapper`：未改官方 Compose 配置和 inference API 的真实 demo路径。
- `single_scan_control_vs_wrapper`：只在内存配置副本中设置 sweeps_num=0、
  pad_empty_sweeps=False，其余官方 loader、范围过滤、图像增强、打包、归一化仍实际执行。
  这是明确标注的单扫描受控检查，不叫未改动官方 reference。

现有 `predict_fixture()` / 六图 fixture 只送一份关键帧，因此与**未改动官方 demo**
输入不一致，旧 fixture 成功报告不能当作 Compose 等价证据。现场单扫描试用范围已经
有明确声明；本工具不因此修改 backend 或强制为现场复制9份点云。

另有明确的范围边界差异：官方 `BasePoints.in_range_3d` 使用 xyz 严格下界 `>` 与
严格上界 `<`，当前 wrapper fixture 是下界 `>=`、上界 `<`。受控CPU边界测试证明
恰好落在 x=-54、y=-54 或 z=-5 的点可能保留不同。公开demo中受此影响的点数为0，
所以本例受控对照仍完全相同；这不证明任意输入的范围边界等价。本工具只报告该差异，
不修改 `backend.py` 或扩大为已经验证的现场精度影响。

## 当前 CPU 输入结果和图像范围

已执行的 CPU 对照（最终报告
`data/bevfusion/runtime/optimization-20261110/official-inputs-003/report.json`，
同目录 `manifest.json` 保留源/权重/资产绑定）：
未改官方 demo 为 **248,834 点**，wrapper 为 **32,330 点**；
单扫描受控路径同为32,330点，L/CL点值完全一致。CL归一化图像
`[1,6,3,256,704]` 完全一致，RGB顺序、Pillow BICUBIC裁剪和一次归一化通过真实路径比较。
cam2img/img_aug_matrix 一致；cam2lidar最大差约5.96e-8，lidar2img约1.22e-4，
属于记录下来的计算精度差异，在上述绝对＋相对容差内，不能称所有metadata字节相同。

本比较只使用六张真实公开demo图及其原标定。CL fixture 强制 `official_bottom`，
不代表现场 `width_bottom` / `center_fill` 裁剪已获官方等价证明，也不代表单CAM01、
10路相机布局、去畸变真实标定或任何姿态/人员泛化已经验收。现场图像路径须保持
自身几何/准入约束，本工具不改 `image_input.py`。

GPU报告会保存原生十类boxes/scores/labels（含原速度维度），先于桥接映射及显示门槛，
按原输出顺序比较，不用只比较Pedestrian/Car来掩盖差异。若 wrapper_repeatability
未在容差内通过，单次reference输出差不能直接归因于包装；先查看重复性及实际输入。

## 测试

```bash
docker exec -e CUDA_VISIBLE_DEVICES= -e PYTHONDONTWRITEBYTECODE=1 \
  -e PYTHONPATH=/workspace/data/bevfusion/artifacts/testdeps agps-bevfusion \
  python -B -m pytest -q -p no:cacheprovider tests/test_bevfusion_official_pipeline.py
```

覆盖纯CPU默认入口、源hash失败前置、点数/非有限值/dtype差异、相机次序、必需矩阵缺失、
单扫描控制覆盖边界、真实wrapper单扫描代码、捕获恢复、类别身份及新输出拒绝覆盖。
测试不构建模型、不运行GPU，也不安装任何依赖。
初版20项CPU测试通过；加入metadata因果探针后共23项CPU测试全部通过，包含精确
metadata替换、保留非相机metadata、反例不误判，以及成功/异常恢复检查。
本工具实现者只运行CPU验证；真实GPU001及GPU002由主控统一调度完成。

## 主控GPU001原始差异与GPU002因果验证

主控已执行的 `official-gpu-001/report.json` 保持原样：单扫描受控对照中，L的boxes、
scores、labels数值差全为0；CL的有序200个labels相同，最大中心坐标差9.55mm，
最大分数差约1.09e-4，0.30以上候选数39→39。CL不是大范围框错位，原生补帧路径
另有更大差异，不能混作单扫描对照的误差。

该报告的 `input_match=true` 是容差比较，不是位级相同：CL点云、图像、cam2img、
img_aug_matrix精确一致，cam2lidar差5.96e-8、lidar2img差1.22e-4。上游loader先将
K/E转float32再相乘，并以R转置和float32平移乘法构造camera2lidar；wrapper先以
float64乘法/求逆，最后转float32。GPU002已确认相机metadata替换足以消除本例输出差异。
微小矩阵差可能经DepthLSS整数像素和BEV栅格化传播，具体内部放大环节尚未单独定位。
wrapper JSON往返带来的输出float64 dtype本身不改变原float32数值，
不能用这个dtype变化解释CL非零误差。

主控已执行的GPU002命令如下（仅CL，保留原比较，额外2次直接predict）。
该输出已封存，重复检查应使用新输出目录或省略 `--output` 自动编号：

```bash
docker exec -e PYTHONDONTWRITEBYTECODE=1 agps-bevfusion \
  python -B scripts/bevfusion/compare_official_pipeline.py --stage gpu --mode CL \
  --metadata-causal-probe \
  --output data/bevfusion/runtime/optimization-20261110/official-gpu-002
```

`metadata_causal_probe` 在原4次前向后增加：

1. `native_tensors_native_metadata`：重用实际捕获的native-controlled GPU tensor对象，
   以原metadata直接predict，核对是否精确重现原native输出，排查test_step调用路径差异。
2. `native_tensors_wrapper_camera_metadata`：仍用完全相同的native tensor对象/stride，
   仅将五项相机/增强矩阵替换成捕获的wrapper metadata，其他native metadata（包括
   box_type_3d）保留，再与wrapper输出比较。

记录入模TF32、autocast、inference/grad状态、tensor layout与box类型；不改全局精度
设置，不放宽容差。只有第一步精确重现native、第二步与wrapper **所有数值精确相等**，
才将 `metadata_substitution_eliminates_output_difference` 标为true。dtype/字节精确与
数值精确单列，原 `single_scan_control_vs_wrapper` 差异不会被覆盖或隐藏。

实际结果见
`data/bevfusion/runtime/optimization-20261110/official-gpu-002/report.json` 的
`results.CL.metadata_causal_probe`：

| 实际重放 | 对照目标 | boxes最大绝对差 | scores最大绝对差 | labels差 |
|---|---|---:|---:|---:|
| native tensor＋原native metadata | 原single_scan_control输出 | 0 | 0 | 0 |
| 同一native tensor＋wrapper相机metadata | 原wrapper输出 | 0 | 0 | 0 |

两项 `exact_numeric_output_*` 均为true，
`metadata_substitution_eliminates_output_difference=true`。原始
`single_scan_control_output_match=false` 和约9.55mm／1.09e-4差异继续保留，
没有放宽容差，也没有覆盖GPU001。GPU001报告SHA256仍为
`d031f87c52b415c91e7bc198e84e3da1b652e98416e48d76eeca9694aeb259d1`。

原native与wrapper入口的TF32均关闭、autocast关闭、inference开启、grad关闭，
box类型均为LiDARInstance3DBoxes，points/images的dtype、连续性和stride一致。
原metadata直接重放精确复现native，也排除了本例因test_step调用路径本身导致的
未解释输出偏移。结论是**公开fixture的两种矩阵数值构造路径造成可解释差异**；
本例不支持将其认定为现场图像输入、归一化或物理标定错误。

因果证据限于这个公开六图demo、同一checkpoint和同一本机兼容后端。探针同时替换
五项相机/增强metadata，没有分别消融cam2lidar与lidar2img；也没有单独测定像素取整、
BEV取整或后续算子的误差贡献。因此不声称已经证明某一个内部量化步骤是唯一原因。
真实9-sweep处理、独立官方后端reference、nuScenes validation AP/NDS、现场N=1及
人员泛化均未由此验证，原始差异不会被重新归类成AP或精度复现成功。

本次因果探针及文档更新不改 `image_input.py`、`backend.py`、现场CL准入或48帧性能
资格。GPU002绑定的两份源码hash与当前文件一致。需要公开fixture严格一致时，可在
独立fixture适配中使用原生loader的矩阵构造；本次没有实施现场路径修复。
主控另行启用的runtime fast profile及独立容器重启属于其现场性能/部署流程，
本probe不重新授予或替代那套资格。GPU脚本保持冻结，未新增推理或复核动作。
