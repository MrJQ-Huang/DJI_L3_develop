# 十路运动预览与前向测距诊断（2026-11-01）

本轮保留YOLOv8m/960、相机安装和图像尺寸、全部标定、完整点云及原测距QA。已启用GPU FP16和等价点投影优化；辅助分割、聚类和mask测距只做离线试验，未接入当前系统。

## 帧率与延迟的口径

本机八秒短测中，以同generation的SDK原始frame_number增量除以图像主机接收时刻增量，十路均约29.94～30.02 FPS。数据来自真实正在运行的交换请求，不打开第二个相机句柄。它证明源帧号约30Hz增长，不证明应用逐帧都接收/处理，也不是完整无丢包验收。

十路各30FPS约为300张图/秒；每路检测2.7FPS约为总共27张/秒。当前单worker串行读原图、调用模型、执行完整点云关联，处理速度不足会让检测结果画面更新缓慢。界面目前显示检测对应原帧以保持框/图身份一致，不能用重复绘制旧框宣称检测帧率提高。

| 现场观测 | 第一轮 | FP16与投影优化后 |
|---|---:|---:|
| 读取的不同检测结果/路/秒 | 约2.12～2.15 | 约2.69～2.70 |
| 原图读入中位数 | 约7ms | 约7ms |
| 单图模型调用中位数 | 约19～21ms | 约15.5～18.3ms |
| 排队中位数 | 约371～464ms | 约219～292ms |

前者40秒、后者30秒；人员活动、进程重开与场景不同，因此不能当作严格控制变量的整体加速倍数。后者worker心跳计数差除时间差约26.9帧/秒，与十路读取速率相符。结果年龄P95仍约471～518ms，尚未达到流畅运动识别。界面的即时倒数FPS和该整段计数口径不同。

同一30张原图短基准中，FP16与FP32均保留cam5/cam6各12/12及前向6/6检出，无新增/丢失框，匹配IoU最低0.9887；这不是全场景准确率保证。主机模型调用均值27.89→20.27ms，GPU前向19.19→12.28ms；不能直接换算线上FPS。当前health.json的backend_runtime.precision为fp16，CPU回退强制FP32。

OpenCV的Python projectPoints即使不使用第二个返回值仍计算大型Jacobian。新project_pixels按官方pinhole公式支持4/5/8/12参数，14参数和奇异/未知情况回退OpenCV；保留float64、全部点和次序。十台相机真实完整云的可见像素最大差4.55e-13px，可见性掩码一致。同一保存云前向点的纯投影中位约30～36ms降至4～5ms；完整project_cloud还包含坐标变换、有限值和可见性筛选，实机并行负载下曾测约26ms，不能把整个融合写成5ms。原地面高度分箱改为有范围上限的整数计数，超界仍回退原稀疏计数，阈值不变。

## 前向无距的证据

第一轮169个人框：147次background_or_wall、21次no_cloud、1次no_points。多数已收到数千框内点；AT128“在线”不代表框内点已可归属人。saved pairs中有一组没有可用点云，不用别帧补造证据。

五组完整对复现原QA：排序相邻深度单链把约7.4～12.4m的人/地面/背景连成大簇，spread令同深度环域容差扩大至3～4.25m，最终拒测；即使移除环域条件也不满足原跨度条件。cam10约3.4m的近板边点无人体中心支持，应继续排除。当前地面估计没有通过平面残差门槛，进一步加重混簇。

用户人工粗估约7.8m；人体候选近带与其接近，但这不是独立测距真值。辅助v8n-seg的人体crop轮廓置信度约0.86～0.90，仍包含多个有空间支持的深度层。简单多数窗口能给出接近粗估的数值，但尚不能排除背景/地面归属，因此本轮没有放宽QA，也没有把候选数值写成有效person距离。诊断原型与测试保留在ignored prototypes目录，生产包只保留已通过等价验证的性能改动。

## 官方方法与下一步

- [Frustum PointNets原论文](https://arxiv.org/abs/1711.08488)：二维区域形成三维视锥，再分割点云并估计三维目标；说明框内所有点并不天然属于目标。
- [BEVFusion官方实现](https://github.com/mit-han-lab/bevfusion)：在统一BEV表示中融合相机与激光特征，适合后续自研BEV接入；其模型/硬件性能不能直接当成本机保证。
- [Ultralytics实例分割](https://docs.ultralytics.com/tasks/segment/)：实例轮廓可辅助语义归属，但仍需深度、遮挡和几何QA。
- [Argoverse 2官方采样设置](https://argoverse.github.io/user-guide/datasets/sensor.html)：相机20FPS、激光10Hz。
- [nuScenes原论文采样设置](https://openaccess.thecvf.com/content_CVPR_2020/papers/Caesar_nuScenes_A_Multimodal_Dataset_for_Autonomous_Driving_CVPR_2020_paper.pdf)：相机12Hz、激光20Hz、毫米波13Hz。
- [D3车规ISX028模组官方模式](https://docs.d3embedded.com/d3/nvidia/modules/latest/modules/cameras/isx028.html)：4K及1080p模式30FPS。以上分别是具体数据集采样或模组能力，不是所有量产车感知算法的统一帧率统计。

本项目后续建议目标为相机保持30FPS、十路有效检测先稳定到每路10FPS再向15～20FPS推进、距离与所匹配雷达帧率和有效QA对应。它是工程目标，未宣称已实现。优先做不等待凑满的公平microbatch、TensorRT适配、低复制帧交换，以及检测/融合并行调度；每项都要核对原帧身份、总延迟P95和漏检，不能仅优化平均FPS或扩大过期窗口。默认桥接150ms提交间隔还限制每路最高约6.67FPS，后续提高吞吐时必须一并调整。

测距侧应继续验证鲁棒地面、多层点云分割和语义掩码边界/时序误差，包含站立/坐姿/墙前/遮挡及独立测距参考；当前坐姿场景仍保留无可靠距离这一限制。

## 本机证据

`data/perception/verification/motion-20261101/`包含baseline-results.json、optimized-active-summary.json、source-camera-rate.json、匹配原图/完整点云、evidence-geometry/、model-bench/及未启用的离线原型。第一次optimized-first/optimized-live观察期间窗口关闭/无请求，零样本不计为性能结果。
