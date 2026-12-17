# 绝影 X30 机器狗 + AMOV P450 无人机 空地协同激光雷达感知系统 (`dog_with_amov`)

本目录实现了以**云深处绝影 X30 机载感知主机（`192.168.1.106`）作为联合感知主电脑**、**AMOV P450 无人机（Jetson Orin NX）无线接入机器狗 5G 热点**的实时三维点云配准、双端位姿/运动轨迹可视化与三维行人目标级融合系统。

## 1. 系统拓扑与网络架构

| 节点 | 角色 | 网络接口与固定 IP | 运行模块 |
| --- | --- | --- | --- |
| **JueYing X30 主控** (`x30-perception`) | **空地联合感知主电脑** + 狗端激光感知 | 内网/热点局域网 `192.168.1.106/24`（热点 `X30021369_5G`） | 原生 `localization_rosnode` + OpenVINO INT8 `PointPillars/CenterPoint` + `x30_joint_perception.py` |
| **AMOV P450 无人机** (`tegra-ubuntu`) | 空中激光雷达+视觉感知节点 | 无线 `wlP1p1s0`: `192.168.1.50/24`（连狗 `X30021369_5G`）<br>有线 `enP8p1s0`: `192.168.1.11/24`（接机载 MID-360S `.100`） | `uav_onboard/p450_perception/aircraft.sh`（`FAST-LIO` + TensorRT `CenterPoint` + `YOLO11s` + `P45E v2.1`） |
| **地面调试电脑** (ROS 2 Humble) | RViz2 联合点云/位姿/轨迹监控端 | 有线或无线 `192.168.1.123/24` (`192.168.1.124/24`) | `scripts/x30_joint_ros2_bridge.py` + `rviz2` |

> **同网段双网卡路由隔离说明**：AMOV 有线口（接 `192.168.1.100` MID-360S 雷达）与机器狗 Wi-Fi 热点同处 `192.168.1.0/24`。AMOV 通过 NetworkManager `/32` 主机路由将 `192.168.1.100/32` 锁定在 `enP8p1s0`，将 `192.168.1.106/32` 锁定在 `wlP1p1s0`（配置名 `x30-dog-wifi`），实现机载雷达采集与空地 Wi-Fi 传输零冲突并发（实测无线 RTT `~1.0–1.8 ms`）。

## 2. 目录结构

- `dog_perception/`：狗端 3D 行人检测推理（OpenVINO INT8 `PointPillars` / `CenterPoint`、地面归一化、3D 卡尔曼跟踪）与 `X30E` 转置 LZ4 二进制流协议（支持单端 `CH_CLOUD` 与空地同步帧 `CH_JOINT`）。
- `air_ground_core/`：部署在狗端 Python 3.8 主机上的空地协同核心库（适配 X30 360° 全向激光雷达点云配准 `registration.py`、跨平台目标级融合 `object_fusion.py`、`P45E v2.1` 客户端 `uav_client.py`）。
- `remote/`：部署到狗端 `/home/ysc/dog_with_amov_bridge/` 的机载服务：
  - `x30_joint_perception.py`：**狗端空地联合感知主控**（采集狗端 `/lidar_points` + 无线拉取 AMOV `192.168.1.50` `P45E v2.1` 流 + 全局点云配准 + 行人目标融合 + 双端三维姿态与轨迹跟踪）。
  - `x30_onboard_perception.py`：狗端单机 3D 行人感知与数据采集节点。
- `scripts/`：
  - `start_joint_rviz2.sh`：**一键启动空地联合点云 + 双端三维位姿 + 运动轨迹 RViz2 可视化**。
  - `x30_joint_ros2_bridge.py`：地面端 ROS 2 Humble 桥接节点（发布联合点云、双端 `PoseStamped`、持久化 `Path` 运动轨迹、3D 机器狗/四旋翼姿态模型与融合目标框）。
  - `start_x30_rviz2.sh` / `x30_ros2_bridge.py`：狗端单机感知 RViz2 启动脚本。
  - `export_onboard_models.py`：导出狗端 OpenVINO INT8/FP32 ONNX 模型（输出至 `models/`）。
  - `connect_x30_wifi.sh`：地面端无线切换至 `X30021369_5G` 热点辅助脚本。
- `configs/x30_amov_joint.rviz`：空地联合点云、双端 3D 机体位姿坐标轴与运动轨迹 RViz2 配置文件。
- `OUTDOOR_REGISTRATION_PLAN.md`：已采纳的室外 `20~30 cm` 近距启动三级级联配准方案设计文档。
- `DEVELOPMENT_PLAN.md`：总体开发方案说明。

## 3. 快速启动

### 3.1 一键启动狗端 + AMOV 联合点云、位姿与轨迹 RViz2

```bash
./scripts/start_joint_rviz2.sh
```

启动后 RViz2（`Fixed Frame: map`）将实时绘制：
- **青蓝色点云** (`/x30/lidar_points`)：绝影 X30 实时 360° 激光点云；
- **橙金色点云** (`/amov/lidar_points`)：AMOV 无人机实时配准激光点云；
- **三维位置与姿态** (`/x30/pose`, `/amov/pose`, `/air_ground/platform_markers`)：绝影 X30 四足立体模型 + 狗头航向箭头 + 三轴姿态坐标；AMOV X 型四旋翼立体模型（前绿/后橙机头识别桨盘）+ 三轴姿态坐标 + 离地高度垂线与地面投影环；
- **双端运动轨迹** (`/x30/trajectory`, `/amov/trajectory`, `/air_ground/trajectory_markers`)：机器狗地面移动轨迹与无人机三维飞行轨迹（含高度幕布线与里程统计）；
- **空地融合 3D 行人目标框** (`/air_ground/fused_target_markers`)：翠绿 `[DOG+UAV 共视]`、天蓝 `[DOG 狗端]`、橙色 `[UAV 无人机]`。

### 3.2 导出狗端机载模型（首次部署或更新权重时）

```bash
python3 scripts/export_onboard_models.py --out-dir models
```
