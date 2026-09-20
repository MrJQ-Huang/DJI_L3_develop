# 空地感知联合调试系统

用于海康 GigE 双相机、Continental ARS548 4D 毫米波雷达以及禾赛 AT128 激光雷达的统一调试与外参标定。本文件是团队和 Codex 的唯一必读入口。

## 当前状态

| 模块 | 状态 | 已验证能力 |
| --- | --- | --- |
| 双相机 | 可用 | MVS 枚举、双路 `1920x1200` 取帧、内参、双目外参、位姿显示 |
| ARS548 | 可用 | Nebula 解码、约 `10 Hz` 检测、角反跟踪、多点外参求解 |
| 相机 + ARS548 | 可用 | 同一 GUI 中双相机取帧和毫米波 Marker 同时运行 |
| 激光雷达 | 可用 | 禾赛 SDK 解码、GUI 内独立进程启停、点云预览和 ROS 2 `PointCloud2` 发布 |

当前实机映射：

- cam1：`DB2189859 -> 192.168.1.213/24`
- cam2：`DB2189878 -> 192.168.1.214/24`
- 相机主机地址：`192.168.1.88/24`
- AT128P：`192.168.1.202`，PTC `9347`，主机 UDP `2369`，源端口过滤 `10000`
- ARS548：`10.13.1.113`，主机 VLAN：`10.13.1.166/24`，组播 `224.0.2.2`，UDP `42102`

## 新电脑部署

支持 Ubuntu 22.04 + ROS 2 Humble。首次 clone 后在项目根目录执行：

```bash
# 安装官方海康 MVS 后，将它接入项目的固定驱动目录
./drivers/hikrobot_mvs/scripts/link_system_install.sh /opt/MVS
./drivers/hikrobot_mvs/scripts/check_sdk.sh

# 安装依赖并构建仓库内的 Nebula ARS548 工作区
./drivers/ars548_nebula/scripts/install_dependencies.sh
./drivers/ars548_nebula/scripts/build.sh

# 接入本机已授权的禾赛 SDK，并构建 AT128 独立采集进程
ln -sfn "$HOME/Downloads/HesaiLidar_SDK_2.0" drivers/hesai_at128/SDK
./drivers/hesai_at128/scripts/build.sh
```

MVS 是闭源 SDK，二进制不进入 Git；可链接系统安装，或将获授权的完整 SDK 放到 `drivers/hikrobot_mvs/MVS/`。禾赛 SDK 同样只通过本机链接接入，SDK 和构建产物不进入 Git。Nebula 所需源码已纳入本仓库，`build/install/log` 由每台电脑本地生成。

## 运行

首次可安装桌面图标：

```bash
./scripts/install_desktop_launcher.sh
```

之后可直接双击桌面的“空地感知联合调试系统”。GUI 会自动检测 `10.13.1.113`：ARS548 在线时启动 Nebula 和角反节点，不在线时跳过雷达驱动，相机功能仍可使用。毫米波页的按钮可手动重试或停止整套雷达进程；激光雷达页单独控制 AT128 采集进程。

先验证硬件：

```bash
./run.sh probe
./drivers/ars548_nebula/scripts/check_network.sh
```

终端 1 启动 ARS548 和角反节点：

```bash
./drivers/ars548_nebula/scripts/start_calibration.sh
```

终端 2 启动联合上位机：

```bash
./run.sh gui
```

停止时在雷达终端按 `Ctrl+C`。不要同时用 MVS 官方 GUI 和本上位机独占同一台相机。

## 目录

```text
calibration_system/   相机、毫米波、激光雷达、界面与公共逻辑
drivers/              MVS 接入层和 Nebula ARS548 ROS 2 工作区
data/camera/          相机标定板、参数和结果
data/radar/           ARS548 点位与外参结果
data/lidar/           激光雷达标定数据和结果
docs/                 按主题归档的详细文档
tests/                纯软件自动测试
```

## 文档导航

只在任务相关时读取对应文档：

- 团队 Git/PR 流程：[`CONTRIBUTING.md`](CONTRIBUTING.md)，完整版见 [`docs/team-workflow.md`](docs/team-workflow.md)
- 架构与模块边界：[`docs/architecture.md`](docs/architecture.md)
- 相机快速命令：[`docs/camera/commands.md`](docs/camera/commands.md)
- 相机采集与标定：[`docs/camera/guide.md`](docs/camera/guide.md)
- 双相机历史数据与故障排查：[`docs/camera/handoff.md`](docs/camera/handoff.md)
- 驱动统一部署：[`drivers/README.md`](drivers/README.md)
- AT128 驱动接入：[`drivers/hesai_at128/README.md`](drivers/hesai_at128/README.md)
- 多传感器标定方案历史：[`docs/calibration/linux-handoff.md`](docs/calibration/linux-handoff.md)

## 团队与 Codex

开始任务前只必须读取本 `README.md` 和 `CONTRIBUTING.md`；再根据任务查阅一篇专项文档。不要为了一个局部任务遍历所有历史记录。

开发必须从最新 `main` 创建 `feature/`、`fix/`、`refactor/` 或 `docs/` 分支，推送后通过 Pull Request 和 CI 合并。禁止提交 SDK 二进制、私钥、rosbag、DB3 和大型原始图像。

## 测试

```bash
python3 -m compileall -q calibration_system
python3 -m unittest discover -s tests -v
bash -n run.sh drivers/hikrobot_mvs/scripts/*.sh drivers/ars548_nebula/scripts/*.sh drivers/hesai_at128/scripts/*.sh
bash -n scripts/*.sh
```

GitHub Actions 检查软件部分；相机、ARS548 和后续 LiDAR 的真实数据链路仍必须在 PR 中记录实机验证结果。
