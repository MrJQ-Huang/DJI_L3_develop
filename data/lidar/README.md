# LiDAR 数据

此目录用于保存激光雷达标定数据、点云样本和外参结果。AT128 的实时采集由
`drivers/hesai_at128/` 独立进程负责，GUI 预览不把完整点云写入本目录。

`cam1_at128p_FASTCalib_session02/` 保存已验证的 cam1–AT128P FAST-Calib 小型结果。
对应的原始 PNG、ROS 2 bag 和逐组中间 PCD 约 8.1 GB，按仓库规则从 Git 排除，
需通过移动硬盘或团队数据存储单独交接。
