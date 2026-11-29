# 感知接口 V1

代码根为 calibration_system/perception。所有模块不得导入旧独立工作台。
进程间协议为 version=1 的 JSON 元信息与磁盘原子交换文件（同机共享 data/perception/runtime）。每相机只保留最新请求/结果；文件需原子替换，读取方验证 request_id、generation、serial、timestamp，过期结果不可叠加。

请求字段：version, request_id(str), camera(cam1..cam10), serial(str), generation(str), frame_id(str), received_monotonic(float秒), captured_at(float Unix秒，可空), clock_domain(host_monotonic), image_path(str), width(int), height(int)。图像为原始BGR帧编码，模型缩放仅发生在后端。

结果字段：version, request_id, camera, serial, generation, frame_id, received_monotonic, width, height, completed_monotonic, inference_ms, detections(list), error(str或null)。每个 detection: bbox_xyxy(原图像素), class_id, label(英文), confidence, track_id(int或null), distance_m(null或float), distance_quality(dict), position_m(null或3vector), lidar_id(null或str)。中文显示在UI层映射。不把单相机track_id当全局ID。

后端模块 backends/yolo.py 提供 YoloBackend(config:dict), predict(image_bgr, camera:str, generation:str)->list[dict]。可选 reset(camera)。后端不得依赖GUI/ROS。runtime/worker.py 负责可配置后端加载、目录轮询、处理最新请求、原子结果、健康信息。CLI入口 python -m calibration_system.perception.cli，支持 image/video/worker/selftest 等子命令，由视觉智能体实现。

融合模块 calibration/ 与 fusion/ 提供独立可测试API，融合智能体在README描述确切签名。默认不得产生伪测距；无点云必须distance_m=null。GUI桥接由主智能体实现，使用后端协议。配置 configs/default.json 由视觉智能体提供；环境智能体通过 PERCEPTION_PYTHON 与 PERCEPTION_MODEL 路径接入。
