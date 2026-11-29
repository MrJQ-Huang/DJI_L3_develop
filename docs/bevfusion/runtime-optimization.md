# BEVFusion 实时运行优化

沿用原界面“BEVFusion部署”和目标检测开关，不增加桌面入口或预览开关。
本轮优化运行速度，原始公开权重、标定、图像处理和类别映射保留；不是新训练权重。

## 已实施

- 用原生坐标CUDA核与GPU稳定排序替换二次复杂度的硬体素分组。
  原始点、每体素前K点、体素首次出现顺序、容量截断和零填充保持。
- 9项GPU对照（边界、重复点、容量、完整现场扫描）中，体素、坐标和点数完全一致。
- 对允许的FP32矩阵和卷积运算启用TF32；几何坐标、输入强度、时间字段和显示阈值不变。
- 将服务轮询间隔解释为最小周期，取消推理结束后额外等待完整100ms。
- 显式绑定源码、模型、裁剪策略、标定和对照证据；绑定失效时拒绝旧优化。

默认基础后端代码仍为 `backend.py`，受验证的包装器为 `optimized_backend.py`。
FP16和BN融合已作为独立实验比较；本轮启用的是 `fast-voxel-tf32`。
原CL静态几何缓存仍关闭，未启用TensorRT或INT8。

## 实测范围

24张固定历史配对帧、每帧重复两次，预热后GPU推理与预处理：

| 模式 | 原中位耗时 | 优化中位耗时 | 优化P95 | 粗二维人员匹配 |
|---|---:|---:|---:|---:|
| L | 333ms | 93ms | 97ms | 10/12保持 |
| CL单相机 | 481ms | 195ms | 218ms | 10/12保持 |

真实生产worker工厂、录包读取、配对校验、投影和IPC发布的离线服务检查，排除冷启动：
L中位431→154ms，P95约166ms；CL中位570→236ms，P95约240ms。
服务耗时每组4个稳态样本，不包含真实设备采集或GUI绘制，不等于完整交互延迟。
模型推理频率上限也不等于现场持续输出频率。

人员匹配是已查看历史画面的粗二维ROI匹配。原L额外候选3、CL额外候选1均保持；
12张历史图像空场景可见候选保持0。没有证明漏检或三维准确率提高。

## 配置与回退

原 `frontend.json` 保持原样，避免旧标注会话的来源校验失效。
独立 `data/bevfusion/runtime/runtime-optimization-selection.json` 选择受验证的准入文件。
worker读取后生成内存配置，不改变标注、标定和原始配置。
运行选择历史保存在 `data/bevfusion/runtime/optimization-config-history/`。

```bash
python3 scripts/bevfusion/runtime_optimization.py status

# 先在原界面关闭目标检测；只重启BEVFusion独立容器，不重启GUI或设备。
python3 scripts/bevfusion/runtime_optimization.py disable --restart
python3 scripts/bevfusion/runtime_optimization.py enable --restart
```

切回YOLO或原BEV仍使用原下拉框。L/CL继续保留原资格和模式选择。
模型/标定/图像策略改变后应重做对照，不手工修改证明文件绕过校验。

## 复算入口

所有输出指定新目录，拒绝覆盖旧实验。GPU任务应串行执行。

```bash
docker exec agps-bevfusion python scripts/bevfusion/verify_fast_voxel.py \
  --out data/bevfusion/runtime/optimization-new/voxel-check

docker exec agps-bevfusion python scripts/bevfusion/verify_runtime_candidate.py \
  --mode L --out data/bevfusion/runtime/optimization-new/paired-L

docker exec agps-bevfusion python scripts/bevfusion/verify_optimized_service.py \
  --out data/bevfusion/runtime/optimization-new/service
```

完整证据位于 `data/bevfusion/runtime/optimization-20261110/`，总报告位于
`data/bevfusion/verification/optimization-20261110/`。


## 2026-11-11 原GUI现场补充

活动准入为 `runtime-optimization-20261111-v6/admission.json`，原frontend保持。
BEV后台直接读取相机worker的锁保护最新完整快照；原图身份和时间戳不变，
断开、stopping和代际变化仍失效。检测结果ready仅转换CAM01，其他预览保留原timer。
未降低相机帧率、分辨率或点云精度。

十路绑定相机和双雷达运行，CAM01首次Qt绘制计数，采用每模式固定[10,50)秒、共40秒窗口：
L约2.05→2.03 FPS，中位显示延迟535→428ms、P95 704→513ms；
CL约1.60→1.50 FPS，中位619→516ms、P95 747→625ms。
这是顺序短时观测，说明延迟下降，没有证明持续吞吐提升或准确率提高。
当前只用CAM01+AT128做BEV，QT128在线不等于已融合；仍未达到流畅实时目标。

最新帧重叠交接候选出现吞吐退化，最终默认关闭。
`BEVFUSION_LATEST_SUCCESSOR=1` 仅用于显式实验；生产继续原有交接并读最新源。
收起未绑定预览时跳过隐藏缩略图转换，原始采集和展开恢复保持。
报告与不可变资产检查：`data/bevfusion/verification/live-20261111/REPORT.txt`。
