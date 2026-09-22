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

### 官方驱动与 SDK 来源

| 组件 | 官方来源 | 本项目的使用方式 |
| --- | --- | --- |
| 海康 MVS | [HIKROBOT 机器视觉软件下载](https://www.hikrobotics.com/cn/machinevision/service/download?module=0) | 下载并安装 Linux 版 MVS，再把 `/opt/MVS` 链接到项目；MVS 本体不进 Git |
| 禾赛 SDK 2.0 | [HesaiTechnology/HesaiLidar_SDK_2.0](https://github.com/HesaiTechnology/HesaiLidar_SDK_2.0) | 从官方仓库克隆固定版本 `v2.0.12`，再链接到 `drivers/hesai_at128/SDK` |
| TIER IV Nebula | [tier4/nebula](https://github.com/tier4/nebula) | 官方上游用于溯源；本仓库已包含适配 ARS548 的源码和项目修改，不要用全新 clone 直接覆盖 |

三者都应从上述官方入口取得，不从聊天附件或未知网盘安装。部署命令：

```bash
# 安装官方海康 MVS 后，将它接入项目的固定驱动目录
./drivers/hikrobot_mvs/scripts/link_system_install.sh /opt/MVS
./drivers/hikrobot_mvs/scripts/check_sdk.sh

# 安装依赖并构建仓库内的 Nebula ARS548 工作区
./drivers/ars548_nebula/scripts/install_dependencies.sh
./drivers/ars548_nebula/scripts/build.sh

# 下载官方禾赛 SDK v2.0.12，接入项目并构建 AT128 独立采集进程
git clone --branch v2.0.12 --recurse-submodules \
  https://github.com/HesaiTechnology/HesaiLidar_SDK_2.0.git \
  "$HOME/Downloads/HesaiLidar_SDK_2.0"
ln -sfn "$HOME/Downloads/HesaiLidar_SDK_2.0" drivers/hesai_at128/SDK
./drivers/hesai_at128/scripts/build.sh
```

MVS 是闭源 SDK，二进制不进入 Git；可链接系统安装，或将获授权的完整 SDK 放到 `drivers/hikrobot_mvs/MVS/`。禾赛 SDK 通过本机链接接入，避免在本项目中重复维护官方源码；SDK 和构建产物不进入 Git。Nebula 所需源码和本项目的 ARS548 修改已纳入本仓库，`build/install/log` 由每台电脑本地生成。AT128 的角度校正文件可能与具体设备绑定；若官方 SDK 中没有当前设备对应文件，应从雷达读取或由设备持有人单独交接。

### 标定数据交接

- 相机原始内参图片和双目配对图片体积较大，被 `.gitignore` 排除，必须通过移动硬盘、NAS 或团队文件存储单独交给队友。
- 仓库中的 `intrinsics.json`、`camera_info.yaml` 和 `extrinsics.json` 可以直接用于当前相机、镜头、分辨率和安装状态；不必为了运行 GUI 重做标定。
- JSON 不能替代原始图片：需要复算、质量审查或相机重新对焦/拆装时，仍必须拿到原图或重新采集。
- 原图交接后放回 `data/camera/` 中对应的 `cam1_parm_inside_*`、`cam2_parm_inside_*` 和 `outside/` 目录，不要强制提交到普通 Git。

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
- cam1–AT128P 一键采集与 FAST-Calib：[`tools/cam1_at128p/README.md`](tools/cam1_at128p/README.md)
- cam1–AT128P 18 组采集姿态表：[`docs/calibration/cam1_AT128P_capture_plan_18_groups.md`](docs/calibration/cam1_AT128P_capture_plan_18_groups.md)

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
