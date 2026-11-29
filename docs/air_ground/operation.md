# 空地协同操作手册

## Thor 启动

在 Thor 桌面终端进入本分支。车端保持静止，先给无人机、AT128 和交换机上电。Thor 的有线地址应为 `192.168.1.88/24`，用自检确认 `.11` 与 `.202` 走同一条实验室有线链路。

```bash
cd /home/mrjq311/AirGround
git switch feature/air-ground-fusion
sudo apt-get install python3-pyqt5 python3-numpy python3-scipy python3-opencv python3-lz4 openssh-client iproute2
bash scripts/air_ground/setup_thor_uav_link.sh --generate-key
```

首次生成密钥时，由有权管理无人机的人员把脚本打印的受限**公钥行**追加至飞机账号的 `~/.ssh/authorized_keys`。确认机载端强制入口指向 `/home/amov/MrJQ_develop/p450_perception/aircraft.sh`，该入口应提供 P45E 2.1。已经授权过的专用密钥可用 `--key /绝对路径` 检查。私钥属于 Thor 的桌面用户，权限为 `600`。

```bash
python3 scripts/air_ground/preflight_check.py --probe-uav
./run.sh gui
```

自检从四类报文和 LIO 就绪后开始。默认采样 5 秒并断开。测机载双模型吞吐可追加 `--enable-models --duration 15`。在 UI 中展开 **设备、配准与目标**，进入 **设备**，点击 **连接飞机**，再点击 **启动机载感知**。使用非默认 SSH 路径时，启动前设置 `AIR_GROUND_SSH_KEY` 和 `AIR_GROUND_KNOWN_HOSTS`，也可在页面上选择私钥。

车端继续使用已部署的海康 MVS、禾赛和车端 YOLO 环境。已有车端感知启动脚本部署时，可用 `bash scripts/start_perception.sh gui` 打开同一主窗口。私钥和主机公钥保存在工作区外。GUI 在 Linux 容器内运行时，使用宿主机网络和同一桌面 UID/GID，将工作区及完整帧交换目录映射到容器可见路径，X11/GPU 设置沿用现有启动方式。新建 GUI 容器时使用 `AIR_GROUND_SSH_DIR=/绝对路径/专用SSH目录 bash scripts/start_perception.sh gui`，启动器会将专用目录只读挂载并设置容器内路径。使用已有容器时，需要匹配已有的只读挂载，也可直接从宿主机启动。该目录只放专用客户端密钥与已核验的主机公钥。容器内还需安装 `python3-lz4`、`openssh-client` 和 `iproute2`。

## 建图和双端目标验收

1. 在 **联合标定** 打开车端已验收会话。车端 `cam1` 透视框需要匹配的相机序列号、原图分辨率和有效的 cam1–AT128 外参。可在启动时用 `./run.sh gui --integrated-session data/calibration_integrated/sessions/<会话>` 指定。完整历史帧已发布时页面会直接读取。尚未采集时使用 **启停已有 AT128 链路**。若已有进程占住 UDP 2369，保持原进程运行并检查它的完整帧桥接路径。已有 ROS 话题却缺少历史帧时，在宿主机执行 `bash scripts/perception/lidar.sh start --lidar AT128 --session /路径/授权会话` 订阅会话登记的话题。这个命令默认复用现有驱动，车端已具备完整帧时可省略。
2. 等待静止 AT128 的 10 个独立有效帧建基准。两台雷达均在线且已通过同一相机的外参检查时，可合并 QT128 历史帧。需要在十路可见光之间切换时使用车端画面上方的相机选择。
3. 无人机开始时要看到与 AT128 重叠的墙角、柱子或隔断。自动配准锁定后核对残差、结构内点率和墙面重影。对称空间可在 **配准与回放** 使用 **车前同向快锁** 或应用 `Δx/Δy/Δz/Δyaw`。微调应用后输入框归零。已独立核对初值的场地可以勾选 **强制锁定手动位姿** 再执行快锁或微调。强制锁定期间沿用该位姿，并在里程计失效时退出锁定。点击 **自动全局配准** 恢复自动纠偏。
4. 用 **启停已有车端感知** 打开现有 YOLO 链路。可在设备页 **订阅 XSIM 结果**，也可传入 `--air-ground-xsim /当前运行/predictions.jsonl`。XSIM 应订阅现有 ROS 点云并实时写出预测，沿用同一 AT128 所有者。在已有 BEV 结果提供 `host_monotonic` 时间和 AT128 几何变换时，可加 `--air-ground-bev /当前运行/result.json`。
5. 验收时让测试者依次经过车端单见区、双端共视区，以及只有 UAV 能看到的隔断后方。用态势表核对三种角色、稳定 ID 和地面速度。橙色车端框表示 UAV 目标按标定变换投影入该画面。固定目标处于三维相机视锥时，框应贴合投影位置。观察人员经过后是否留下动态残点，并通过来源着色检查静态盲区补全。机载端单独失锁时，车端基准仍可观察。

## 录制与回放

**配准与回放 → 开始录制** 会写入 `data/air_ground/recordings/`，保留双端数据和相对时序。演示后先停止录制。**离线回放** 可选择含 `events.bin` 的录制目录，也可用命令启动。

```bash
./run.sh gui --air-ground-replay /路径/录制目录
QT_QPA_PLATFORM=offscreen python3 -m pytest tests/gui/test_air_ground_page.py -q
```

## 故障检查

| 现象 | 检查 |
| --- | --- |
| SSH 连不上 | 检查自检的路由、专用公钥授权、私钥权限，以及已固定的 ED25519 主机密钥。 |
| 机载报告 `.capture.lock` 占用 | 关闭原有 UAV 预览或感知会话。强制入口只允许一个 MID-360S 采集所有者。 |
| UDP 2369 已占用 | 保留当前驱动，从 `<runtime>/clouds/AT128.history.json` 和完整帧槽获取输入。检查发布者与 UI 是否共用同一个交换根目录。 |
| 只有车端地图 | 检查 v2.1 里程计、车机重叠结构和配准内点率。对称场景补足可区分的结构后重新配准。 |
| 相机无补盲投影 | 检查相机在线、会话授权、序列号、分辨率、目标是否进入该相机视锥，以及两个观测的时间差。 |
| GPU 视图回退软件渲染 | 检查 Qt 能否创建 OpenGL 上下文、NVIDIA 图形设备和容器的图形挂载。无头模式会自动使用软件视图。 |
