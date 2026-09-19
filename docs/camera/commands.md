# 相机启动与标定命令速查

完整环境、网络、数据和质量判断见 [双相机交接手册](handoff.md)。以下命令均在项目根目录执行。

## 接线与枚举

两台相机供电并接入千兆交换机，交换机连接电脑网口。2026-09-19 实机验证：cam1 `DB2189859 -> 192.168.1.213/24`，cam2 `DB2189878 -> 192.168.1.214/24`，主机 `eno1 -> 192.168.1.88/24`。旧电脑上的网卡名为 `enp88s0`，其他机器以 `ip -br link` 为准。

```bash
ip -br link show eno1
ip -br addr show eno1
cd ~/Desktop/air_ground_perception_system
./run.sh probe
ping -c 3 192.168.1.213
ping -c 3 192.168.1.214
```

cam2 曾回退到 `169.254.20.226`。若枚举出现 `169.254.*`，运行 `drivers/hikrobot_mvs/MVS/bin/Ip_Configurator`，按序列号 Force IP 到上述地址，掩码 `255.255.255.0`，网关留空或 `0.0.0.0`。枚举因主机多个 IPv4 地址而重复显示相同序列号时，不代表多出了物理相机。

当前数据来自 **MV-CS023-10GC**，不是原计划的 MV-CS050-10GC。若接入其他型号或更换镜头，请重新标定。

## 上位机

只运行一个上位机或 MVS 程序，避免相机被独占而报 `0x80000203`。SDK 优先使用 `MVS_ROOT`，然后自动检测项目内 `drivers/hikrobot_mvs/MVS`、`/opt/MVS` 和旧目录。

```bash
./run.sh gui --serial DB2189859 --output-dir "$HOME/camera_calib_capture" \
  --intrinsics data/camera/results/DB2189859/calibration_20260918_111338/intrinsics.json
```

启动 GUI 前可分别抓取单帧验收：

```bash
./run.sh snapshot --serial DB2189859 --output /tmp/cam1_check.png
./run.sh snapshot --serial DB2189878 --output /tmp/cam2_check.png
```

两条命令都应输出 `1920x1200`和 `lost_packets=0`。

连接相机后，普通采集按物理位置进入 `cam1_parm_inside_DB2189859/` 或 `cam2_parm_inside_DB2189878/`。勾选“外参配对采集”后进入 `cam1_parm_outside_DB2189859/`、`cam2_parm_outside_DB2189878/`，同时显示双画面。棋盘固定时按空格保存同组两张照片，然后再移动棋盘并点“下一组”。界面的文件夹选择器已使用 Qt 目录窗口；若运行的是旧窗口，关闭后重新启动。

## 取得原图后离线复算

**2026-09-18 的原始照片没有上传 GitHub。**以下命令需要另行取得采集电脑的四个照片目录，并把 `CAPTURE_DESKTOP` 改为照片共同根路径；无需接相机，输出目录必须尚不存在。

```bash
CAPTURE_DESKTOP="/path/to/received_capture_desktop"
./run.sh calibrate --images "$CAPTURE_DESKTOP/cam1_parm_inside_DB2189859" \
  --square-mm 50 --fix-k3 --output /tmp/cam1_intrinsics_check
./run.sh calibrate --images "$CAPTURE_DESKTOP/cam2_parm_inside_DB2189878" \
  --square-mm 50 --fix-k3 --output /tmp/cam2_intrinsics_check
./run.sh stereo \
  --camera1-images "$CAPTURE_DESKTOP/outside/cam1_parm_outside_DB2189859" \
  --camera2-images "$CAPTURE_DESKTOP/outside/cam2_parm_outside_DB2189878" \
  --intrinsics1 data/camera/results/DB2189859/calibration_20260918_111338/intrinsics.json \
  --intrinsics2 data/camera/results/DB2189878/calibration_20260918_103029/intrinsics.json \
  --square-mm 50 --expected-angle-deg 60 --output /tmp/stereo_check
```

`extrinsics.json` 满足 `p_cam2 = R_camera1_to_camera2 × p_cam1 + T_camera1_to_camera2_mm`；60° 仅用于结果核查，不约束求解。当前只有 7 组，外参结果仍需增加姿态和核对真实安装角。
