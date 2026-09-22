# 空地感知联合调试系统架构

## 目录职责

    calibration_system/
    ├── camera/    # 海康相机采集、内参、双目外参
    ├── radar/     # ARS548 数据桥接与外参求解
    ├── lidar/     # 激光雷达独立扩展入口
    ├── core/      # 主题与跨传感器公共能力
    └── ui/        # 主窗口、页面编排与信号连接

## 边界规则

- camera 不得导入 radar 或 lidar。
- radar 不得依赖相机 SDK，ROS 数据桥接与外参数学放在本模块。
- lidar 在独立模块内检查禾赛 SDK、管理 AT128 采集进程、显示限量点云预览，并承载
  cam1-AT128P 配对采集、ROI 检查和 FAST-Calib 外参求解入口。
- ui 只组织页面、用户操作与任务状态，不新增传感器算法。
- 跨传感器的数据结构、配置和任务管理放入 core。

## 启动入口

项目根目录的 run.sh 是唯一正式入口；旧目录下的 run.sh 仅作兼容转发。

    cd ~/Desktop/air_ground_perception_system
    ./run.sh gui

常用子命令：probe、capture、preview、calibrate、stereo、distance。

## 数据目录

- `data/camera/`：相机图片、棋盘、内外参结果及原始压缩包。
- `data/radar/`：ARS548 点位 CSV 和外参 JSON/YAML。
- `data/lidar/`：激光雷达标定数据、点云样本和外参结果。

## 新增激光雷达

激光雷达的 Qt 控制器、点云模型、rosbag 控制和相机-激光外参页面组件放在
`calibration_system/lidar/`；
禾赛 SDK、ROS 2 桥接进程和启动脚本放在 `drivers/hesai_at128/`，再由
`ui/main_window.py` 注入页面。不要把 lidar 的 ROS topic、参数或标定算法
写进相机模块。

cam1-AT128P 专用 FAST-Calib 工具链位于 `tools/cam1_at128p/`，主 GUI 只负责选择
会话路径、启动采集/检查/求解进程并收集日志；数值算法和数据转换仍保留在工具目录。

## 界面设计

界面使用 Qt 官方 Style Sheet 机制，采用深色工程工作台、固定侧栏、顶部状态栏、
页面标题区和独立内容区。主题集中在 calibration_system/core/theme.py，公共面板、
状态芯片和页面标题组件集中在 calibration_system/ui/，避免各页面散落大量颜色
和按钮样式。
