# 独立 BEVFusion 部署

2026-11-10：使用 MMDetection3D v1.4.0 的官方 BEVFusion 作为独立对照基座。
原 YOLO、自有 BEV、相机驱动、雷达驱动和标定数据继续保留。

## 原界面的使用

通过原桌面入口打开系统，总览的“检测方案”现在有三个选项：

- YOLO二维检测+测距
- BEV三维检测：原自有模型及其适配器
- BEVFusion部署：本次公开预训练模型

选择 BEVFusion部署，再使用原“目标检测”开关。默认仍为 L（纯激光），
本轮对照使用 AT128及独立安装几何；具体雷达按独立配置，前向投影使用CAM01。
CL已完成真实CAM01图像进入相机特征分支的技术适配，范围仅为单相机N=1前向诊断试用。
主控显式准入、配置启用且有效worker心跳声明支持后，可选择
**BEVFusion部署 → CL（前向试用）**；资格未下发或失效时入口保持禁用。
不会把CAM01复制成六路输入，也不表示本机十路相机已参与融合；其余相机保留原始预览。
切换方案等待旧bridge退出后再启动新bridge，分别保留原BEV和BEVFusion的模式选择。
沿用原桌面入口和窗口，不创建新桌面图标。诊断范围和准入条件见[前向CL试用说明](front-cl-trial.md)。

默认显示门槛仍为0.30。桥接界面展示行人和car，不把bicycle冒充Cyclist；
原生十类和速度输出保留在结果provenance.native_prediction中。

## 独立目录和环境

| 用途 | 位置 |
|---|---|
| 代码 | `calibration_system/bevfusion/` |
| 独立启动/验证工具 | `scripts/bevfusion/` |
| 活动配置 | `deploy/bevfusion/configs/frontend.json` |
| 依赖锁定 | `deploy/bevfusion/requirements.lock.txt` |
| 原始官方源码和权重 | `data/bevfusion/artifacts/` |
| 编译工作副本 | `data/bevfusion/workspaces/mmdetection3d/` |
| 独立安装几何及证据 | `data/bevfusion/geometry/` |
| 独立IPC | `data/bevfusion/runtime/` |
| 本轮报告 | `data/bevfusion/verification/REPORT.txt` |

镜像为 `agps-bevfusion:runtime-20261110`，容器为 `agps-bevfusion`。
构建复用原BEV镜像的不可变依赖层，新容器中的包安装独立，不向YOLO虚拟环境
或GUI容器安装深度学习依赖。运行容器关闭网络、根文件系统和整个工程只读，
仅本次独立runtime可写；校正文件通过已验证副本只读挂载。
停止BEVFusion不停止相机和雷达，也不修改原BEV的control.json。

## 输入与兼容范围

官方L配置的点特征是 `[x,y,z,intensity,time_lag]`，训练使用关键扫描及九个历史扫描。
本轮现场入口明确使用完整单扫描，时间差为零，不把ring号作为时间差，不伪造历史帧。
原始强度保留；仅旋转调平、保留雷达原点，按官方范围裁剪。
没有使用自有VoD模型的虚拟高度平移，也没有施加相机视锥裁剪。

原公开checkpoint保持原始字节。L严格加载306/306项参数和buffer，CL严格加载582/582项；21个稀疏卷积权重
仅作KRSC到RSCK存储重排。三个真实GPU算子与dense参考数值检查通过，
最大绝对误差约1.49e-8。这些是兼容性证据，不是现场准确率证明。

AT128前向有限视野、不同强度分布、单扫描和室内场景均与nuScenes训练输入有差异。
官方六相机融合权重现用于真实CAM01的N=1技术适配与诊断对照；这不是六路或十路相机布局的完整适配。
QT128历史完整扫描和地面拟合只作为准备资产保存；当前CAM01-QT128投影授权未通过，
本入口不会自动转用QT128或显示未经授权的相机投影。

## 当前实测与限制

固定对照原始证据为
[`data/bevfusion/runtime/cl-comparison-20261110/summary.json`](../../data/bevfusion/runtime/cl-comparison-20261110/summary.json)。
固定0.30显示门槛和0.5粗2D ROI IoU，在12张历史人员配对帧与12张图像复核负例上：

| 指标 | L | CL（CAM01，N=1） |
|---|---:|---:|
| 粗2D人员匹配 | 10/12 | 10/12 |
| 人员帧中额外未匹配候选 | 3 | 1 |
| 12张图像负例中的可见候选总数 | 0 | 0 |
| 匹配目标原始分数中位数 | 0.5638 | 0.5072 |
| 离线单帧总耗时P50 | 357ms | 487ms |
| 离线单帧总耗时P95 | 396ms | 520ms |

CL减少了历史图像中两个椅子区域的额外行人候选，但分数中位数下降，
原先要求至少增加0.01的分数门槛未通过，原报告的`machine_gates_passed=false`保持不变。
CL同权重的归一化图像置零消融仅匹配1/12，说明相机分支实际影响输出，不代表精度验收通过。
耗时为对照脚本的准备加推理统计，不包含设备采集、配对、IPC和Qt绘制。
历史图像已被查看，无三维真值，`accuracy_accepted=false`；不宣称置信度提高、全面升级、
十相机融合、3D AP或新人员泛化通过。

静态几何缓存优化未通过GPU输出一致性验证，因此保持关闭，不纳入启用路径。
诊断准入与原机器验收分开记录，原对照报告不改写，默认L不变。

## 管理命令

```bash
bash scripts/bevfusion/manage.sh up       # 待机，不自动开启检测或设备
bash scripts/bevfusion/manage.sh status
bash scripts/bevfusion/manage.sh stop     # 仅关闭新模型
bash scripts/bevfusion/manage.sh down     # 停止新独立容器
```

回滚只需在原下拉框选择YOLO或原BEV；不删除任何模型、标定或录包。
若几何、设备身份或标定会话发生变化，服务拒绝使用旧投影，需要重新核验配置。

重建环境用 `scripts/bevfusion/build_environment.sh`。脚本保留已有构建容器和
封存资产，拒绝静默覆盖；源码固定commit，权重校验SHA，Thor算子按sm110重新编译。
已有试验结果不会因为重建或切换方案而删除。
