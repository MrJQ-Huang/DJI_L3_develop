# cam1–AT128P 联合采集与 FAST-Calib 外参标定

该目录封装已在本机跑通的 `cam1 (DB2189859) → AT128P` 静态多姿态采集、板面 ROI
提取和 HKU-MARS FAST-Calib 离线求解流程。原始照片和 rosbag 不进入 Git。

## 坐标方向和输出

结果 `multi/extrinsics.json` 中：

```text
p_cam1_optical = R * p_at128p_lidar + t
```

同时保存 `T_camera_from_lidar` 与逆矩阵 `T_lidar_from_camera`，平移单位为米。程序不会自动
发布 TF、修改驱动或写入设备配置。

## 固定设备与标定板

- cam1：Hikrobot `MV-CS023-10GC`，序列号 `DB2189859`，1920×1200。
- AT128P：历史配置 IP `192.168.1.202`，主机 IP `192.168.1.88`。
- 相机内参默认使用仓库中的
  `data/camera/cam1_parm_inside_DB2189859/calibration_20260918_111338/intrinsics.json`。
- 板：1400×1000 mm；ArUco `DICT_6X6_250`，ID 1/2/3/4；标记边长 0.2 m；
  标记中心距 1.1×0.7 m；孔径 0.24 m；孔中心距 0.5×0.4 m。

镜头、对焦、ROI、相机或雷达安装位置改变后，旧外参不能继续使用。

## 首次安装

```bash
cd /path/to/Air_Ground_Perception_System
bash tools/cam1_at128p/install_dependencies.sh
bash drivers/hikrobot_mvs/scripts/link_system_install.sh
bash tools/cam1_at128p/fast_calib_offline/build.sh
bash scripts/install_cam1_at128p_launcher.sh
```

MVS 是海康专有 SDK，不随仓库上传。默认在 `~/.local/opt/MVS-5.0.1`，也可设置
`MVS_ROOT`。

采集上位机默认通过下面的命令启动已有 Hesai ROS 2 驱动：

```bash
bash ~/lidar_radar_drive_ubuntu22.04/scripts/start.sh at128p
```

其点云话题必须为 `/at128p/lidar_points`，字段必须包含 `x/y/z/ring`。驱动路径不同时，
启动前设置：

```bash
export AT128P_START_SCRIPT=/实际路径/lidar_radar_drive_ubuntu22.04/scripts/start.sh
```

若本机没有上述旧驱动目录，采集工具自动使用同目录的 `start_local_lidar.sh`，
启动本项目已构建的 `drivers/hesai_at128`，并发布 `/at128p/lidar_points`。
可通过 `AT128P_DEVICE_IP`、`AT128P_HOST_IP`、`AT128P_UDP_PORT`、
`AT128P_SOURCE_PORT` 和 `AT128P_CORRECTION_FILE` 配置地址、端口和设备专属校正文件。
必须先取得当前设备的校正文件；官方 SDK 的示例文件不能替代设备校正。
采集与主 GUI 共用同一 UDP 端口锁，切换入口前应停止另一入口的激光雷达采集。

## 上位机操作

双击桌面 `cam1_AT128P一键采集.sh`，或运行：

```bash
bash tools/cam1_at128p/preview_lidar_pair.sh
```

1. 选择本轮新的会话目录，例如 `session_03`。
2. 保持相机、雷达固定；每组移动板后完全停稳。
3. 按 `SPACE`：保存一张相机原图并录制约 10 秒点云。
4. 按 [18 组采集计划](../../docs/calibration/cam1_AT128P_capture_plan_18_groups.md) 完成采集：1～12 组是求解候选集，13～18 组独立验证；预计约 15 GB，采集盘预留至少 20 GB。
5. `D` 或右上角按钮更换目录；`Q` 退出。
6. `F` 或顶部 `FAST-CALIB` 打开外参求解窗口。

每组格式：

```text
scene_时间戳/
├── image.png
├── image.json
├── capture_result.json
├── rosbag.log
└── at128p/
    ├── metadata.yaml
    └── *.db3
```

图像保存时间处在录包区间内，但这不是硬件曝光同步。因此录制十秒内板、相机和雷达必须
完全静止。

## FAST-Calib 求解窗口

1. 核对会话目录、cam1 的 `intrinsics.json` 和 ROI 辅助目录。
2. 新会话先点“生成/刷新板面 ROI”。
3. 检查 ROI 目录每组的 `planes.png` 与 `holes.png`。自动流程沿用已验证数据的
   `plane1` 规则；图中若不是标定板，不能继续求解。
4. 点“检查输入”，确认每组图像、录包、内参和 ROI 完整。
5. 点“开始 FAST-Calib 求解”。各组失败会保留 `run.log`；训练组至少需要三组成功。

若直接点击求解而 ROI 缺失，窗口会自动先生成 ROI 并停下等待人工检查，不会把未经检查的
板面直接送入求解。只采完 1～12 组时，窗口会将验证组数自动改为 0；第 13～18 组完成后
再改回 6。

相机预览会加载 MVS SDK 自带的旧版 `libusb`。求解窗口已在子进程中排除该动态库路径，
避免 PCL 报 `undefined symbol: libusb_set_option`。

结果进入：

```text
会话/fast_calib_results/calibration_时间戳/
├── 01...NN/                 # 每组 PCD、参数、提取日志和中心
└── multi/
    ├── extrinsics.json
    ├── extrinsics.yaml
    ├── multi_calib_result.txt
    └── run.log
```

官方 `multi_scene.cpp` 实际只使用成功训练记录中的最后三组。JSON 会分别列出
`training_records` 和 `actually_used_by_official_multi`，避免把全部成功组误写为实际优化输入。
默认末 6 组留出验证。留出误差只有在该验证组独立提取成功时才会生成；它是特征一致性，不是真值精度。

## 命令行复现

```bash
source /opt/ros/humble/setup.bash

# 自动生成各组 board.npz；完成后必须检查 planes.png / holes.png
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 tools/cam1_at128p/board_roi_extractor.py all \
  --session /data/session_03 \
  --intrinsics data/camera/cam1_parm_inside_DB2189859/calibration_20260918_111338/intrinsics.json

# 只检查，不计算
/usr/bin/python3 tools/cam1_at128p/fast_calib_runner.py \
  --session /data/session_03 --dry-run

# 新建时间戳结果目录并求解
/usr/bin/python3 tools/cam1_at128p/fast_calib_runner.py \
  --session /data/session_03
```

## 已验证基线

对 `session_02` 十组复算：成功提取组为 1、2、4、5、7、10；官方最终使用 4、5、7；
9、10 留出，其中第 10 组可独立评估。新入口输出矩阵与原官方适配结果逐元素完全一致，
第 10 组为 `12.673 mm / 4.997 px`。这些数值只用于软件回归，不代表外参绝对真值精度。
该次可复用的小型结果文件已保存到
`data/lidar/cam1_at128p_FASTCalib_session02/`；8.1 GB 原始数据不在 Git 中。

完整历史、数据路径、两种算法比较及限制见
[`docs/calibration/cam1_AT128P_FASTCalib_handoff_20260922.md`](../../docs/calibration/cam1_AT128P_FASTCalib_handoff_20260922.md)。

## 上游与许可

FAST-Calib 数值代码来自 `hku-mars/FAST-Calib` commit
`1018ecfdf9deda51b91a8a11bd11972a0b159008`。ROS 2 离线适配只替换 ROS 1 输入输出；
生成源码的 SHA256 在 `fast_calib_offline/generated/manifest.json`，上游许可保存在
`fast_calib_offline/FAST_CALIB_LICENSE`。
