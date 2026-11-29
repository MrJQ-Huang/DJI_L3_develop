# BF-L 真人优先：对象级正例复核

本轮按用户新授权优先核对真人，不要求处理椅子。未选中的椅子、背景和其他未知对象
保持 **ignore**，既不作为 positive，也不作为 negative。这不是困难负样本清单的自动
转换，不会将删除框变成负例，也不把旧frame checkbox直接当作新的真人对象点击。
原清单、标签和源数据保留。

## 打开新的复核清单

```bash
.venv-annotation3d/bin/python -I scripts/annotation3d/prepare_person_review.py --check-links
```

仅生成当前 session 的 `qa/person-first-review.json` 和 `qa/person-first-review.html`。
脚本只调用原 `prepare_training_review.prepare()` 读取固定任务、源绑定和原分区，
不调用其写清单入口。保持 8 个训练帧、4 个已看过的历史对照帧及 23 个可选邻帧；
邻帧不计入8+4，也不继承确认。原 `training-review-task-list.{json,html}` 不改写。

| role | 原始 sourcepartition | sequence |
|---|---|---|
| training | historical_adjustment | 2、57、115、171、228、283、338、397 |
| historical_validation | historical_holdout | 531、571、652、693 |

每项提供 localhost:8765 的具体 viewer URL、CAM01 图像缩略预览、原图 SHA、原分区和
对象级确认状态。预览使用现有 `/data/<scene>/camera/CAM01/<frame>.png`，无框叠加；
仅供找人，必须进入 viewer 核对点云和人体框。图像来自 localhost，不另建图像文件，
不启动 server、不跑 GPU、不改原 UI、标定、标签或在线配置。

## 只确认选中的真人

1. 打开具体帧，在 viewer **只选中一个确定为真人的框**。
2. 核对人体框位置、尺寸、朝向；必要时修框。无法判断或框不准未修好就跳过该对象。
3. 点击独立的 **“确认选中真人”** 按钮（`annotation-confirm-person`），显式确认这个对象。

按钮要求当前三维框已经被选中（viewer 的 `selected_box`），类别为 Pedestrian，
且属于当前帧。按钮先保存当前标签，再将选中对象ID及标签快照送到
`POST /review_person_objects`。此清单脚本不调用该写接口。
主控已重载现有服务，按钮和对象确认接口已接入。不要点击旧“本帧已复核”代替。
没有要求删除未知椅子，也不能将保留的椅子一起纳入完整 frame 确认。
选框、打开页面和普通保存都不等于真人对象确认。各种姿态、遮挡或局部支撑只记录为
“风险/需人工判定”，清单不推断站立、坐姿或人体真实性。

228/338 的图像/点云几何建议没有模型3D置信度，不表示原模型已经检出；粗2D ROI
也不能替代三维框核对。没有被明确核对的候选继续忽略，不作为训练正例或负例。

## 独立确认记录

对象级确认写入独立 `session/person_reviews.json`，由主控只读 API
`calibration_system.annotation3d.person_review.collect_person_reviews(session)` 返回
`plan, valid, invalid`，核对真实来源及对象绑定。新清单的 confirmed 只来自该 API 的
有效真人对象，不能只读取 frame checkbox。API 可保留严格校验过的历史整帧真人正例，
以 `legacy_frame_review` 单列来源；这不是新的对象级点击，不会写入或迁移新ledger。

当前1帧历史真人正例可由该 API 校验保留，新的对象按钮确认计数另列。后续只核对真人
必须使用新按钮，不得为了保留椅子而点击完整frame确认。其他帧没有有效记录时不自动
confirmed。编辑/复核后重新生成清单；若标签或
ledger 在生成过程中改变，脚本拒绝不一致快照。

当前服务的 `GET /review_state` 返回 `person_approved_object_ids`，可只读查看具体帧：

```bash
curl --fail --silent --show-error \
  'http://127.0.0.1:8765/review_state?scene=walking_historical_adjustment&frame=walking_cam1_AT128_000002'
```

需要撤销时使用页面的真人确认撤销按钮，对应 `POST /unreview_person_objects`。
撤销记录仅写独立 person ledger，并阻止该帧的 legacy 真人正例被再次自动导入；
旧完整确认和原标签不改写。重新确认仍需用户明确选中真人并主动点击确认。

确认记录使用 `agps-annotation3d-person-reviews-v1`，scope 为
`cam1_front_person_objects`，帧记录带 `approved_object_ids`、`approved_objects_sha256`、
完整 edited 标签字节的 `label_sha256`，以及源 plan/assets/task/geometry 绑定。
`action=explicit_person_object_review_button`，`exhaustive_within_scope=false`、
`full_scene_3d_verified=false`、`negative_supervision=false`。目前任何 edited 标签字节
改变都会使该对象确认失效，包括未选对象的改动；普通保存不产生确认。同一未变标签
快照上可以逐个确认真人，API合并有效的已确认ID；标签或源绑定改变后不自动继承。
清单只消费现有API，不自行创建ledger。现有1帧有效legacy真人无需重新确认。

## 训练范围与命令状态

监督模式为 `person-positive`：正式 fit 需至少8个训练真人正例帧及4个历史对照真人
正例帧，不要求椅子负例；单帧诊断有1个有效真人正例即可。每帧至少含一个API校验有效
的真人对象（新对象确认或有明确来源的有效legacy正例），不能仅按 frame checkbox 或
自动候选数计数。训练只涉及官方 BF-L 的 Pedestrian 分类
行/通道，其他类别和几何回归冻结；原始权重保留，候选隔离，不自动部署。

在仓库根目录生成纯CPU计划：

```bash
bash scripts/bevfusion/adapt.sh plan --supervision person-positive
```

计划读取并验证真人确认，不加载模型。独立计划写入
`data/bevfusion/verification/adaptation-20261110/plan-<identity前12位>.json`；
相同身份已有计划时保留原文件。必须显式传 `--supervision person-positive`，
省略该参数仍是原 hard-negative 模式。

主控进行单帧真实GPU梯度诊断时使用：

```bash
bash scripts/bevfusion/adapt.sh diagnostic --supervision person-positive
```

有至少1个有效训练真人正例才进入诊断；不要求椅子负例。诊断只核对真实训练路径及
参数/几何冻结，不授权上线其输出权重。本清单工具不执行该命令。

完成至少8训练＋4历史对照真人正例帧的人工复核后进行离线 fit：

```bash
bash scripts/bevfusion/adapt.sh fit --supervision person-positive
```

数据不足时，在 torch/模型加载之前以 `needs_reviewed_labels` 拒绝（退出码2）。
当前1训练／0历史对照尚不满足正式fit门槛；一个帧内确认多个真人也只计一个正例帧。
diagnostic/fit 复用现有隔离 `agps-bevfusion` 容器，不自动重启GUI或设备。

不指定 `--run` 时自动分配独立 `person_positive_diagnostic_001` 或
`person_positive_fit_001` 等递增序号；需要明确命名可用：

```bash
bash scripts/bevfusion/adapt.sh fit --supervision person-positive --run person_reviewed_fit_001
```

已有run拒绝覆盖；正在运行的离线适配任务由互斥锁保护。状态及数据快照在
`data/bevfusion/runtime/adaptation-runs/<run>/summary.json` 和 `dataset.json`。
首先核对 `supervision_policy=person-positive`、counts、readiness、state 及
`deployment_allowed=false`。诊断完成为 `diagnostic_complete`，fit完成也只是
`offline_candidate_needs_independent_evaluation`，不自动激活或替换原权重。

## 本轮已完成状态

person-positive 计划当前为 **1 个训练真人正例帧／0 个历史对照正例帧／0 个负例**，
有效legacy真人继续计为1，不要求用户重新确认。`person_positive_fit_001` 实际返回
`needs_reviewed_labels`，未导入模型重依赖或加载模型，未执行正式fit。

`person_positive_diagnostic_002` 已完成10步真实GPU诊断：同一训练帧真人分数
0.63386 → 0.67114，但可见人数 **1 → 1**。143个unknown的最大报告漂移为0.0367，
未新增越过既定显示门槛的unknown；它们仍为ignore，不因诊断变成正例或负例。
这些只是单帧训练及输出变化记录，不证明检出人数增加、背景精度或泛化提升。
各run的最终状态及详细记录见上述 `summary.json`；诊断候选不部署，正式权重保留。

仅真人正例监督不能证明椅子误报减少，也不能声称精度提升。历史 holdout 已被查看，
不是新的独立holdout；同一片段/人员与邻帧仍相关。8+4是最低数据资格，不是精度或
部署保证。单帧梯度诊断只验证训练路径，诊断权重不能上线。
