# BF-L 困难负样本分类适配：人工复核准备

本轮仅建设离线 BF-L 困难负样本分类训练管线。当前 session
`data/annotation3d/sessions/lab_cam1_at128_20261110_01` 有 **1 帧真实人工确认**，
即 historical_adjustment 的 `walking_cam1_AT128_000002`；其他自动框不因导出或保存
而成为已确认标签。单帧真实 GPU 梯度诊断已完成，正式 fit 和部署的条件仍不足。

## 用户命令和运行状态

在仓库根目录生成纯 CPU 数据计划：

```bash
bash scripts/bevfusion/adapt.sh plan
```

使用独立 `.venv-annotation3d`，只读原标注、源绑定与复核数据，不导入 GPU 重依赖或
加载模型。独立计划写入
`data/bevfusion/verification/adaptation-20261110/plan-<数据身份前12位>.json`；
相同身份已有计划时保留原文件。终端输出 counts、readiness 和计划路径。

完成足够人工复核后执行正式离线 fit：

```bash
bash scripts/bevfusion/adapt.sh fit
```

fit 使用现有隔离 `agps-bevfusion` 容器，不启动或重启原 GUI、设备或在线系统。
必须至少有 **8 个 training 可用监督帧＋4 个 historical_validation_seen 可用监督帧**，
且两个集合各自都具备经人工确认、源绑定验证的正例和可靠排除负例。只计算能够提供
有效监督的帧，不是原始候选帧数或单纯点击确认次数。标签不足时，在导入 torch 等重依赖
之前退出 `needs_reviewed_labels`（退出码 2），不加载模型、不做 GPU 训练。

当前实际 fit-readiness 检查为 **training 1 / historical_validation_seen 0**，
`ready_for_fit=false`，已按预期拒绝。证据见
`data/bevfusion/runtime/adaptation-runs/fit_readiness_check_20261110_02/summary.json`。
这个最低数量门槛只是训练资格的必要条件，不是精度或部署验收。

不传 `--run` 时，fit 自动分配未使用的 `hard_negative_fit_001`、`002` 等独立序号；
内部 diagnostic 同样按 action 分配序号。也可以明确命名，例如：

```bash
bash scripts/bevfusion/adapt.sh fit --run reviewed_fit_001
```

run 目录已存在即拒绝覆盖；重跑使用新的名字或省略 `--run`。已有离线适配任务运行时，
互斥锁使另一个 diagnostic/fit 退出（退出码 3），不会并行加载另一个训练模型。
所有训练/拒绝状态写入：

```text
data/bevfusion/runtime/adaptation-runs/<run>/
  dataset.json
  summary.json
```

首先看 `summary.json` 的 state、counts、readiness、training_performed、
deployment_allowed 和错误信息。训练过程的产物还包括 loss-trace、特征缓存、
`candidate-pedestrian-row.npz`、`candidate.json` 和真实 source/candidate 前向记录；
是否完成以 summary 状态为准。
`diagnostic_complete` 仅表示诊断结束；fit 完成仍为
`offline_candidate_needs_independent_evaluation`，两者均不自动部署、均保留原始权重。
不要把 diagnostic 的候选权重接入在线配置或用来替换正式权重。

## 下一批复核任务

```bash
.venv-annotation3d/bin/python -I scripts/annotation3d/prepare_training_review.py --check-links
```

只写该 session 的 `qa/training-review-task-list.json` 和同名 `.html`，可反复运行，
不修改原候选、edited 标签、reviews.json 或模型。打开 HTML 中的链接直接进入现有
localhost:8765 复核页面；脚本不启动 server、不操作原 GUI/设备、不跑 GPU。
复用现有 `collect_reviewed()` 的只读校验，使用独立 annotation3d 环境内的 CPU numpy，
不安装依赖，不接触 YOLO 环境。`--check-links` 仅 GET 场景 metadata，核对所有链接帧存在。

固定复核预算如下，均须属于当前 eligible plan，原始分区不变：

| role | sourcepartition | 优先 sequence |
|---|---|---|
| training | historical_adjustment | 2、57、115、171、228、283、338、397 |
| historical_validation | historical_holdout | 531、571、652、693 |

另列每个目标前后 ±3 sequence 内最近的 eligible 同分区普通邻帧，仅用于参考/补充复核，
不计入 8+4、不自动继承任何确认，也不保证其内容正常或统计独立。
脚本验证 train/validation 的 frame、图像 SHA、点云 SHA 不混用，不纳入 embargo 或
Nov9 `camera_absence_review_review_only`。后者的 recording 名字和历史图像空场检查
不能成为负 GT；本任务不引用它作为监督负例。

每项都有 role、purpose、review_url、source_image_sha、confirmed、sourcepartition，
保留 queue 的风险 flags、源 metadata 及导出资产封存校验。source_image_sha 是原始图像
SHA，viewer_image_sha256 单独表示同 K 去畸变 PNG 的 SHA。confirmed 是生成时的
源绑定校验快照；确认后或标签修改后需重新运行脚本。没有确认记录、hash 变动或源绑定
失败，均显示待复核；清单不代替 reviewed 数据包的最终导入校验。

## 人工操作和困难负例

每个集合都需要真实人员正例以及椅子/背景误框删除负例。人员图中可以同时有背景负例，
不要求整帧为空。核对前视人员/车是否穷尽，修正人体框位置、尺寸、朝向，删除实际落在
椅子或背景上的误框；不能判断或框不准未修好就跳过，不要点击“本帧已复核”。
普通保存只算编辑。点击显式确认前必须核对当前 CAM01 图像、点云和框。

228/338 含 `image_guided_single_scan_geometry` 建议，分数为 null；不是模型已恢复检出，
也不是可直接监督的三维真值。已知粗 2D ROI 只帮助找人，不证明三维位置、尺寸或朝向。
数据代理负责将人工结果与冻结 source proposal 对应，区分真人正例和被排除的背景候选。
仅凭 auto/edited 的对象 ID 删除差异不能自动断言它属于椅子；清单只报告删除事实。
不要把误删的人体框或换 ID 当作可靠负例，也不要因图像缺少检测就将 proposal 标负。

复核记录 scope 为 `cam1_front_person_car`，标签 SHA、源文件 SHA、封存 export、metadata
身份和人工 reviewer/time 均需通过严格校验。确认的空框仅证明这个 scope 内无目标，
不等于全场景 `gt_boxes_3d=[]`。原始 `viewer/data/.../label` 和 `annotations/auto`
保持只读，人工编辑只写 `annotations/edited`，有效确认在 `session/reviews.json`。

## 训练边界和当前可做的诊断

本轮只调整官方 BF-L 分类头中 Pedestrian 对应的参数行/通道。必须按官方实际 class/task
映射检查，不能套用自有 BEV 历史的行索引。其他类别、backbone/neck、归一化统计和所有
框几何/速度回归分支冻结；优化器、梯度掩码及参数 diff 应证明这个范围。当前实现只改变
原生末层 Conv1d `bbox_head.prediction_heads.0.heatmap.1` 的 Pedestrian **索引 8**
权重行及对应 bias 项，其他行和其余 bias 保持；不是自有 BEV 的历史索引映射。

“几何不变”指同一 source proposal 的回归输出保持一致。分类分数变化可能改变排序、
筛选和 NMS 后的显示框集合，不能据此声称几何回归被改善。相机标定、独立几何 profile、
坐标原点、强度/单扫描预处理和在线显示阈值不因这轮训练更改。

diagnostic 仅在人工正负监督成对具备时才进入 GPU 真实梯度检查，标签不足同样在模型
加载之前拒绝。已完成的单帧 native-head 诊断证据为
`data/bevfusion/runtime/adaptation-runs/hard_negative_diagnostic_20261110_01/summary.json`
及同目录 `loss-trace.json`：10 步 loss 从 2.6252 降到 2.5128，仅上述 Ped8 权重行及
bias 改变。**同一训练帧**中椅子区域候选原始分数从 0.3059 到 0.2988，真人从
0.6339 到 0.6379；椅子分数仅越过 0.30 边界，不能声称已解决误报。最终版本回归状态
单独见 `hard_negative_diagnostic_20261110_02/summary.json`。

这类诊断检查 loss/梯度有限、目标参数有梯度、冻结参数及回归输出保持，检验
proposal/标签对应方向、正负监督和 source/candidate 同输入前向。它只说明训练路径
能工作，不证明跨帧椅子误报减少、人员召回提升或泛化，更不构成部署资格。

正式 fit 前仍需补齐两集合中经源绑定验证的人员正例、可靠背景排除及足够可判定框，
核实 proposal-target 匹配和分类监督覆盖；不能仅按确认帧数开闸。8 个训练帧和 4 个历史
对照帧只是复核预算，达到数量不保证精度，也不自动授予 fit/部署资格。

## 历史对照与部署边界

historical_holdout 已被多次查看，是 **seen historical** 对照，不是新独立 holdout。
同一行走片段、同一人员及邻帧存在强相关；保留历史 adjustment/embargo/holdout 划分，
不将邻帧跨集合，不将历史对照重新命名为独立验收。选择任务在 candidate fit 前固定，
不按 candidate 分数挑帧；如因无法人工判断而跳过，必须记录原因和补充选择依据。

部署前主控还需固定源/候选权重 hash、输入身份和预处理，验证分类行范围、几何冻结、
源模型完整保留、人员不被一起压低、已确认背景负例减少，并报告固定历史对照和时延、
失败案例及局限。独立证据和明确验收决定不可由本清单替代；不反复调同一历史集直到
通过，不以原始分数上升或单帧 loss 下降代替精度证据。

GPU 特征提取/训练由主控在隔离环境完成，reviewed 数据包由数据代理准备。本脚本只
安排人工复核。原公开 checkpoint、在线配置、原 UI、YOLO 环境和原 BEV 保留；候选权重
写独立目录，离线完成证据复核后再决定是否部署。当前没有从此清单执行训练或部署。
