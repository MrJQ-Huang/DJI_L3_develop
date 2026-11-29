# BEVFusion 原生 GPU 训练入口

`train_native.py` 现在提供受完整数据门槛约束的真实 native fit：原始
`BEVFusion.loss()` → `TransFusionHead.loss()`。当前只有一帧 person-positive
审核，依然不允许 fit。CPU 测试不是 GPU/native loss/backward 的资格证明。

## 环境与互斥

Main 已创建独立 training-role 容器 `agps-bevfusion-train`，复用同一不可变
`agps-bevfusion:runtime-20261110` 镜像；net=none、root/workspace 只读、runtime 可写。
不安装宿主依赖；缺失训练依赖只能在独立训练镜像补齐。GPU 示例使用 Main 创建
的 `agps-bevfusion-train` 容器。代码和正式 artifacts 只读，仅新 runtime 可写。
CLI 不启动容器、停止服务、写控制或改变在线选择。

独立 MMDetection3D v1.4.0 commit
`fe25f7a51d36e3702f961e198894580d83c4387b`；依赖锁见
`deploy/bevfusion/requirements.lock.txt`：Torch 2.10.0+cu130、MMCV 2.0.1、
MMEngine 0.8.4、MMDetection 3.1.0，目标 Thor/sm110。
官方 Hungarian assigner 还需镜像中的 SciPy；工具不下载／安装依赖。

所有 GPU 命令先非阻塞取得 `data/bevfusion/runtime/.offline-gpu.lock`，并要求
BEV 和 BEVFusion 都有新鲜 disabled 回执、`models_loaded=[]`。
锁被占用或 CPU fit gate 失败时，不导入 Torch，不初始化 CUDA。

## 命令

在仓库根目录运行，输出必须是 `data/bevfusion/runtime/native-training/` 下全新目录。

```bash
python scripts/bevfusion/train_native.py plan \
  --config deploy/bevfusion/training/native-full-head.json \
  --session data/annotation3d/sessions/lab_cam1_at128_20261110_01 \
  --output data/bevfusion/runtime/native-training/full-plan-01
```

当前 person-positive session 得到 `formal_fit_supported=true`、`ready_for_fit=false`。
能力实现和数据可训练是不同字段。`fit --session ...` 返回 `blocked_data`、退出码 2；
未批准对象、椅子、未审核区域不会变成背景。

先运行 sparse 算子前向／反向对照，不依赖 fast_voxel：

```bash
docker exec -w /workspace agps-bevfusion-train /opt/bev/bin/python -u \
  scripts/bevfusion/train_native.py backward-smoke \
  --output /workspace/data/bevfusion/runtime/native-training/backward-smoke-01
```

默认 `native-smoke.json`：3×3 SubMConv3d 和 stride SparseConv3d 与 dense conv
对照坐标集合、前向、输入梯度和权重梯度（atol 1e-5、rtol 1e-3），再做三步合成
sparse 网络优化。FP32 sparse island、AMP readout、GradScaler、梯度裁剪，
readout bias 冻结。静态 wheel 的 backward 路径不代表 GPU 验证；已完成的实测见下节。
这不是末行 CPU 训练，也不是完整 sparse FP16 的资格证明。

再测真正官方 head loss/backward：

```bash
docker exec -w /workspace agps-bevfusion-train /opt/bev/bin/python -u \
  scripts/bevfusion/train_native.py native-loss-smoke \
  --output /workspace/data/bevfusion/runtime/native-training/native-loss-smoke-01
```

默认 `native-full-head.json`：严格加载原始 pretrained L，用明确标记的合成 BEV
features 和两个测试框调用原始 `bbox_head.loss()`，做一步 GPU 更新。验证 dense
heatmap、分类和回归的有限非零梯度、冻结状态不变、head 权重实际变化。
测试框仅存在诊断内存／artifact，绝不写真实 session。这一步不执行 sensor
backbone 前向，不是完整模型训练的证明。

官方配套点云与公开 3D 标注可验证完整 sensor → model.loss 路径：

```bash
python scripts/bevfusion/train_native.py native-demo-smoke --plan-only \
  --output data/bevfusion/runtime/native-training/demo-plan-001

docker exec -w /workspace agps-bevfusion-train /opt/bev/bin/python -u \
  scripts/bevfusion/train_native.py native-demo-smoke \
  --output /workspace/data/bevfusion/runtime/native-training/native-demo-smoke-001
```

这条命令严格只更新 1 step：读取固定 SHA 的官方 demo pkl/data_list[0] 和配套
bin，使用真实 NuScenesDataset.prepare_data/LoadAnnotations3D，不使用 cam_instances
替代 LiDAR GT，不与本机 session 混合。dataset 按类名将原 Pedestrian=7 映射到
模型=8；parse_ann_info 原生将重心 origin 转为底中心，ObjectRangeFilter 做 BEV
范围过滤和 yaw 标准化。沿用官方训练 use_valid_flag=true，LoadPointsFromMultiSweeps
使用 0 sweeps、无 padding，只将原始 ring 列设为当前帧 time_lag=0。
不进行 DB sampling、随机增强或重复补 sweep。

训练容器的真实 CPU parser 已验证：34,688 原始点 → 32,330 点，69 原始
instance → 66 valid → 52 范围内训练框（其中 Pedestrian 20）。CPU 调用没有
初始化 CUDA。原始 velocity 有两项非有限；本次全部速度监督关闭且分支冻结，
避免把 native parser 的 NaN→0 当真实速度。记录 demo-source.json：原始来源 SHA、
原生 mapping、pipeline 参数、所有保留底中心框/labels 及其 tensor SHA。

该 smoke 实际执行 pretrained L 的 model.loss(sensor points) → head.loss/backward
并校验 head 更新、BN/backbone 不变；Main 已完成本次 GPU 实测，结果见下节。
artifact 为 official-demo-smoke.pt，scope=official_nuscenes_demo_loss_smoke，
public_data_optimizer_step_performed=true（仅成功后），formal_training_performed=false，
local_adaptation_performed=false，accepted/deployable=false。它证明公开真实数据训练
路径，不证明本机适配、独立 QA、泛化改善或 AP；不会放宽本机 fit gate。

未来有完整人工标注后：

```bash
python scripts/bevfusion/train_native.py plan \
  --config deploy/bevfusion/training/native-full-head.json \
  --data-manifest /path/to/sealed-complete/manifest.json \
  --output data/bevfusion/runtime/native-training/complete-plan-01

docker exec -w /workspace agps-bevfusion-train /opt/bev/bin/python -u \
  scripts/bevfusion/train_native.py fit \
  --data-manifest /workspace/path/to/sealed-complete/manifest.json \
  --output /workspace/data/bevfusion/runtime/native-training/native-fit-01
```

fit 默认 full-head 配置：100 steps、AdamW lr 1e-4、weight_decay .01、clip 5、
AMP float16、GradScaler initial_scale 128，每 50 steps 保存中间 checkpoint。
固定 seed，每轮重排训练帧；不增强／重写点云，不依验证 loss 选择 step。
至少 8 training、4 historical_validation_seen 帧，全部完整人工标注。
历史验证只在固定训练结束后计算 native loss，不反传、不调参、不宣称独立 QA/3D AP。

## 2026-11-10 实际 GPU 验证

Main 在隔离训练容器、NVIDIA Thor/sm110、Torch 2.10.0+cu130、CUDA 13.0、
MMCV 2.0.1 环境串行完成以下两次运行。原始结果与 checkpoint 保持只读；
下列结论来自 result.json，checkpoint 文件 SHA 也已重新核对一致。

| Artifact | 实测结果 |
| --- | --- |
| [backward-smoke-001/result.json](../../data/bevfusion/runtime/native-training/backward-smoke-001/result.json) | passed=true；SubM/stride 两种 sparse 的坐标集合、前向、输入/权重梯度均通过 dense 对照。最大前向绝对误差 1.118e-8、输入梯度 2.911e-11、权重梯度 5.821e-11；三步 AMP readout 优化实际更新全部选中参数，冻结 bias 完全不变。 |
| [native-demo-smoke-001/result.json](../../data/bevfusion/runtime/native-training/native-demo-smoke-001/result.json) | passed=true；32,330 个真实 sensor 点、52 个官方 GT（Ped 20），执行真实 model.loss → head.loss/backward 和一次优化。heatmap/cls/regression 梯度组均有限非零，parameters_without_gradient=[]；head 状态哈希变化、冻结状态保留。 |

公开 demo 的该步更新前 loss=1.2860658169：heatmap=0.5408687592、
classification=0.0907050744、bbox=0.6544919014。GradScaler 保持 128，
无 overflow/skip。仅记录一次更新前 loss，不能据此声称 loss 下降或精度改善。
记录的 elapsed_ms=1424.7046 包含首次运行／warmup 开销，不是正式训练速度基线，
不能用于估算多帧训练吞吐。微型 sparse 各步计时也不是整模型速度。

两份结果均 source_preservation_verified=true，formal_training_performed=false，
未创建本机标签、未部署。demo 的 public_data_optimizer_step_performed=true、
sensor_model_loss_performed=true、local_adaptation_performed=false、accepted=false。
checkpoint 均 deployable=false。

结果文件 SHA256（原始文件不重写）：

- backward result：`f2adf4696cfc4f5dee80cf3bb574836c366e0f1ae9c8e8b0db50bdff0ff77195`
- demo result：`9c4979c194272f083845ea0892dd87b157eff5830e466d6c777e1fe8a4dae14e`
- sparse checkpoint：`d548912e98db794e4bbfb26adf459cedd65e08e659a717ad85a6a360e0d7e150`
- demo checkpoint：`fd472d24db03735e403941186f02f94869df2c63a2ca91614522eb036c926fef`

[current-person-plan-001](../../data/bevfusion/runtime/native-training/current-person-plan-001/result.json)
仍 ready_for_fit=false：partial person-positive 不授权完整十类背景，且不足
8 train/4 historical validation。两次 smoke 没有放宽此门槛。

本次结果无需最小代码修复，执行代码继续冻结：train_native.py SHA256 为
`c277577add72552ef39f521c809b69fd615028320dec450112fe88f2e01ad25e`。
已证明两个小型 FP32 sparse 算子的 backward，以及冻结 backbone 下真实公开数据的
head 更新路径。尚不包含完整 backbone 端到端反传、sparse FP16、多帧正式 fit、
历史 validation 训练流程或空 GT 分支的 GPU 验证，也不是本机适配／AP 证据。

## Native loss、BN 与速度

fit 每帧实际执行 `model.loss(dict(points=[points]), [Det3DDataSample])`，sample
使用官方 InstanceData 和 LiDARInstance3DBoxes。head 原始 train_cfg 已有
HungarianAssigner3D、PseudoSampler、Gaussian dense heatmap、Focal 分类和 L1 bbox
loss，不替换成自写分类器。backbone/neck/voxelizer eval、FP32、no_grad，原始
voxelizer 使用 eval 容量，不使用 fast_voxel。model 顶层 training，整个 head train；
全部 BN 单独 eval，affine 冻结。head 包括 shared conv、dense heatmap、decoder、
分类和 box 回归，冻结 backbone/BN/velocity 状态训练前后逐字节 hash 核对。

7D 框没有速度真值。官方 10D coder 的两个速度槽只填有限占位零，显式将对应
code_weights 设零并冻结 vel 分支；不是把人标为静止。底中心／重心转换沿用官方
coder。原始模型源文件、配置和 base checkpoint 不改。

上游 HungarianAssigner3D 在空 GT 时返回 max_overlaps=None，head 随后 clamp
会失败。仅当前模型实例包裹 assigner：真实完整空帧保留原全背景 assignment，
将 None overlap 改成等长零向量；非空 assignment 原样返回，所有 loss 仍官方。
不制造 box，不将 partial 空列表升级为完整空帧。

## 完整数据 v2

CPU API 为 `training.data.load_complete_dataset(path, config)`。manifest 结构：

```json
{
  "schema": "bevfusion-native-complete-data-v2",
  "scope": "full_frame", "complete": true,
  "coordinate_frame": "model_reference",
  "classes": ["car", "truck", "construction_vehicle", "bus", "trailer", "barrier", "motorcycle", "bicycle", "pedestrian", "traffic_cone"],
  "box_format": "x,y,z_bottom,dx,dy,dz,yaw",
  "point_features": ["x", "y", "z", "measured_intensity", "time_lag_s"],
  "supervised_point_cloud_range": [-54, -54, -5, 54, 54, 3],
  "frames": [{
    "scene": "TRAIN_SCENE", "frame_id": "FRAME_ID", "role": "training",
    "points": {"path": "points.npy", "sha256": "ACTUAL_SHA"},
    "labels": {"path": "labels.json", "sha256": "ACTUAL_SHA"},
    "geometry_profile": {"path": "geometry.json", "sha256": "ACTUAL_SHA"},
    "review": {"path": "review.json", "sha256": "ACTUAL_SHA"}
  }]
}
```

以上只是 schema 示意，不能作为审核。引用必须在 manifest 目录内，SHA 严格绑定。
points 是有限 float32 Nx5 .npy，已变换到封存 profile 的 model reference，保留
实测 intensity/time_lag；不猜测或自动变换。profile 必须标识 bevfusion_nuscenes、
x_forward_y_left_z_up、米制。框为正尺寸、有限 7D bottom-center，重心在模型范围。
不要求 score，不造 3D 分数。

labels 为 `bevfusion-native-full-frame-labels-v1`，重复 manifest 的 scene/frame_id/
scope/complete/classes/coordinate_frame/supervised_point_cloud_range/box_format，
并绑定 points_sha256、geometry_profile_sha256。objects 每项包含
`{id, class_name, box, review_status:"confirmed"}`；class_name 为原生小写类。
空列表仅在人工确认覆盖整个模型范围且全部十类完整标注时授权真实背景。

review 为 `agps-bevfusion-complete-3d-review-v2`，重复相同 scene/frame_id/scope/
complete/classes/coordinate_frame/supervised_point_cloud_range，绑定 points、labels、
geometry_profile 的 SHA，另须 action=explicit_complete_3d_review、human_verified=true
和非空 reviewer。工具没有批准或自动生成真实回执的入口。

role 仅 training/historical_validation_seen。拒绝重复点云计数、重复 scene/frame、
同 scene 跨 role。已有 person receipt、前方局部 scope、complete_roi 和旧 v1 仅声明
数据都不能进入 fit。完整 ROI 的 query/dense loss ignore 尚未集成；不能用裁点或
只屏蔽分类 loss 冒充支持。

## Artifact 与当前边界

plan/result 绑定代码、配置、数据、官方 pretrained base 和 native 源码；来源变化
则失败。GPU 结果记录实际 Torch/CUDA/MMCV 和 sparse/voxel extension 哈希。
fit checkpoint 包含整个 head state、optimizer、scaler、RNG、配置、数据身份、base
SHA 与冻结策略。只保存 head；重建须严格加载相同 base，目前不提供 resume。

所有 checkpoint deployable=false，结果 accepted=false，绝不自动上线；旧 Ped-row
adapter loader 不能直接加载此 full-head checkpoint。smoke 恒
formal_training_performed=false；fit 只有成功 optimizer step 后才为 true，失败时也
通过 progress.jsonl 保留实际执行情况。未来精度／部署需要另外评估。
