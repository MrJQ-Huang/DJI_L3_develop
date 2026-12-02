# 本次开发 handoff

2026-12-02 一体化地面联调控制台 UI：新增 `pc_viewer/l3_console.py`、`scripts/start_l3_console.sh` 与 `pc_viewer/test_l3_console.py`。集成五级全链路拓扑状态显示（本机 Tailscale/USB → 4G/RNDIS 隧道 → 妙算3 SSH/时钟/Serve → M400 → 禅思 L3）、自动发现机载 Tailnet 地址与部署目录、按需纯只读硬件自检（`--video-info`）、1080p 原码流高清预览（停止预览不关闭控制台）、可见光（源 1）/二维点云画面（源 14）切换、机载 YOLOX 人员检测开关、实时码率/帧率双曲线及本地原图抓拍。39 项 Python 离线单测及桌面纯 4G 实机链路/M400+L3 只读探测验证通过；保留原 `l3_preview.py` 兼容不变。

2026-12-02 妙算3用户态 Tailscale 开机自启与无调试线冷启动 4G 验收：新增 `scripts/install_manifold_tailscale_autostart.sh` 与 `scripts/ensure_local_tailscale.sh`。机载仅托管纯网络层用户态 `tailscaled`（`crontab @reboot` + 每分钟 `flock` 保活 + `9101`/`9102` TCP Serve 自检），不改系统路由，**绝不自启任何 DJI PSDK 业务进程**，本轮未调用任何相机录制或飞控接口。同时定位妙算3原厂镜像将系统时钟作为 M400 从时钟（`dji_sys`），长期室内断网未开遥控器或无卫星时可能落后于 Tailscale 新轮换证书 `NotBefore` 时间；经遥控器一次授时后 M400 自身保持走时。已在关闭遥控器、拔除调参 USB 线、飞机完整断电重启的冷启动条件下实测通过：机载 4G 自动上线 Tailnet，`serve_9101=yes`、`serve_9102=yes`，纯 4G SSH 登录成功。节点地址与凭据均保留在本地私有状态目录。

2026-11-18 同进程切源候选版通过妙算回环 40 次切换，两个方向各 20 次，收到新订阅 IDR 的中位数为 3.174 秒，P95 为 3.275 秒。使用匹配的机载构建和 `--fast-switch` 启用，默认仍走原完整重连；候选版保留同一个 PSDK Core、CameraManager 和 SSH 控制会话，单独重订阅 Liveview。4G 上屏验证独立于回环结果。见[同进程切源试验](docs/REMOTE_SYSTEM_DEVELOPMENT_PLAN.md#12-同进程切源试验2026-11-18)。

2026-11-17 切源按钮修复（**本段及[开发方案第11节](docs/REMOTE_SYSTEM_DEVELOPMENT_PLAN.md#11-切源按钮修复2026-11-17)优先于下方旧的切源失败记录**）：本轮只修按钮及其机载切源调用。已确认 L3 实际相机源为 **1=可见光广角，14=二维点云画面**；此前误用了7。PSDK3.18的`[7,14]`静态范围表及本地不支持检查不能作为此设备的切源依据。`l3_video_control.c`限定精确L3、有效挂载端口、源1/14，通过固定SDK内部相机传输函数发送原有02/09、11字节切源包，再读回确认；CMake独立校验官方ARM64库SHA256。没有为切源修改vendor库、放开其他相机或改变Liveview DEFAULT订阅。

正式Tk按钮已实机完成14→1→14→1→14，两轮往返四次切源均有ACK和正确读回，每段至少30帧新的1920×1080画面；累计解码201帧、结束码0、末帧年龄0.06秒。普通窗口按钮按实际1/14显示；切换中及预览即将结束时禁用重复点击；修复视频EOF先于切源ACK导致使用旧源重订阅的竞争，等待控制结果并采用旧会话最终读回源，沿用完整重订阅取得新IDR。18项原生CTest、19项Python测试、切源C测试的ASan/UBSan通过。机载默认目录仍为`/open_app/workspaces/dji/l3-dev/repair-20261117`。4G、码率、编码、录制门槛、ROS及其他模块不属本轮修改，不能将按钮修复扩大成长期高清流畅验收。

2026-11-17 晚间修复接续（**本段及[开发方案第10节](docs/REMOTE_SYSTEM_DEVELOPMENT_PLAN.md#10-sdk越读退出与视频恢复修复2026-11-17)优先于下方同日旧记录**）：用户重新插拔后恢复管理连接；当前仍只用妙算3/PSDK转发二维点云视频，不用MSDK/RViz，不降分辨率、码率或二次编码。修正版部署在`/open_app/workspaces/dji/l3-dev/repair-20261117`，普通预览入口已默认指向它。旧部署保留。

已实现固定PSDK3.18 ARM64库的构建副本修正：USB发送只读取实际源长度，并在目标缓冲补零至4096；原官方库不改、源分配不扩容、ASan不关闭。新增OSAL适配修复未对齐句柄、线程取消后等待退出，以及未创建信号量的销毁。最终20秒真实视频诊断收37,683,136字节，运行/退出无ASan越界或UBSan错误，Liveview/CameraManager/Core清理均成功；**LeakSanitizer仍报12,000,762字节/74次分配残留，不能写成全SDK内存检查通过**。正常版15秒本机回环、45秒4G和90秒恢复测试均正常退出。XYZ录制门槛继续OFF，未开启扫描或录制。

接收端现在跳过损坏帧继续解码；TCP断开后先完整退出旧SDK进程，再在原时间预算内重新订阅以取得启动IDR。90秒实测解码543帧、两次重新订阅恢复画面，末帧仍停更17.24秒，因此**持续原码率实时回传未通过**。按用户后续要求保留原4G/Tailscale通路，停止备用中转实验；关闭桌面系统代理，L3视频DERP连接绕过环境代理，复测约4.8Mbps，原流约15Mbps。不能把这个路径速率写成4G硬件上限，也不再自行扩展新中转方案。

切换尚未打通：已证实`0x00000021000000e0`来自SDK本地功能表，非相机直接拒绝；私有隔离版本越过该检查后返回`0x00000021000000e3`，读回仍14。该未成功分支不进入部署默认版。CameraManager的`[7,14]`是SDK类型范围表，不能当成设备写能力确认；7/14直接用于Liveview的隔离实验均返回`0x100`且0字节，不能混用两套源枚举。18项妙算原生CTest、17项Python测试、旧JPEG协议测试通过；真实画面、日志、SDK对象与临时网络凭据均留私有忽略目录。

以下为此前阶段记录。

2026-11-17 最新阶段：用户明确把二维点云相机画面作为普通视频显示，增加可见光/点云画面切换按钮，高清回传且不压低码率；只用妙算3/PSDK，不用MSDK，不接RViz。本机入口为`bash scripts/start_l3_preview_4g.sh --host MANIFOLD_TAILNET_IP --seconds 300`，已改为普通Tk视频窗口；机载目录`/open_app/workspaces/dji/l3-dev/hd-preview-20261117`。FFmpeg转码/缩放/降帧率/800kbps配置已从该入口移除，直接转发相机原始H.264；`--rviz`不再支持。详见[当前高清预览记录](docs/REMOTE_SYSTEM_DEVELOPMENT_PLAN.md#9-原始高清普通视频窗口与切换按钮2026-11-17)。

**已验证但尚未完成稳定验收：** 精确L3 / PSDK3.18.0 / L3固件17.2.0.59，CameraManager范围`[7,14]`、当前14，Liveview DEFAULT输出1920×1080二维彩色点云图像，普通窗口已实机目视确认。45秒原始订阅收到83,560,796字节，约14.86Mbps；当前4G/DERP路径本机接收约4–6Mbps，实际只解码118帧/8,311,570字节后停更，机载慢客户端断开1次、本机解码错误1次，不能称为流畅高清实时通过。不能通过压低码率掩盖此结果。

切换按钮已接受检查的PSDK写接口，但视频运行中`SetStreamSource(7)`仍返回`0x00000021000000e0`（UNSUPPORTED_COMMAND），读回保持14；UI显示失败并保留实际源，**未打通软件切换或双路同时输出**。源7是头文件VISIBLE_CAM，源14由此设备实测确认，均不是Liveview源枚举。另一次有界Liveview子源1实验8秒0字节，没有保留或盲试其他源。

本轮还定位L3只在订阅开始出现IDR，后续关键帧请求ACK成功但不产生新IDR；因此先建立接收TCP再订阅。已修复初次源状态读回误触发解码器重连。断线后的IDR恢复仍有实机限制，窗口停更时需停止后重开会话。最后45秒测试在Liveview/CameraManager/Core清理ACK成功后仍报`corrupted double-linked list`及进程abort；本机SSH最终返回255，不得写成正常退出或SDK稳定性已通过。原先SDK内存错误门槛继续OFF，不启XYZ录制。真实媒体/截图/日志均仅保存在私有忽略目录；无电机、飞控、云台、扫描/录制操作。

历史低码率实验（已被当前高清入口取代）：960×540/10fps/800kbps的60秒测试曾解码546帧；45秒ROS/RViz实验解码424帧、发布236条Image，未发布XYZ。不能把这些结果套用于当前原码流模式。下方更早阶段的XYZ/ROS要求保留为历史记录。

2026-11-17 点云优先实施：用户已批准上一轮方案，包括SDK诊断、ROS/RViz以及修复验证后的20秒点云和5分钟双流采集，优先激光点云；无需重复询问这些权限。新增`--stream --streams points`（不启Liveview，门槛仍OFF）和本机`l3_ros_bridge.py`/`l3.rviz`/`start_l3_rviz.sh`（默认只接点云）。14项妙算原生CTest、新增6项ROS测试通过；实际机载4G合成点流在本机RViz运行32秒、接收/发布319包，无点包/发布错误；不是真实XYZ。纯Core无相机/无录制ASan对照在本项目socket和官方阻塞socket下分别14.300/14.649秒复现相同28→4096越读。两轮均已结束，未启动点云录制；详见[故障报告](docs/TEST_REPORT_2026-11-16.md#2026-11-17无相机无录制的最小对照)。新机载目录`/open_app/workspaces/dji/l3-dev/points-20261117`。下一步依赖可验证的SDK修复或官方适用方案，不能绕开该结果直接录制。

2026-11-17 版本对照补充：为排除降级规避，已用同一最小`--sdk-diagnostic`在妙算原生编译并实机复现，3.14.0、3.17.0、3.18.0 三版 ARM64 官方库均在约5秒等待后于`mop_flow_ctrl_thread → DjiMopChannel_UsbBulkSendData`发生相同28字节→4096越读。3.14.0 已是官方开始支持 L3 的版本，因此当前没有支持 L3 且可规避该问题的降级版本。构建目录在妙算`/open_app/workspaces/dji/l3-dev/points-314test`、`points-317test`；lib 的 SHA256 见[故障报告](docs/TEST_REPORT_2026-11-16.md#2026-11-173140--3170--3180-arm64-版本对照)。真实点云录制门槛继续关闭，下一步只能是取得 DJI 修复库或官方规避方案。

2026-11-17 验收范围更新：用户明确只验收“真实L3可见光与激光点云经4G送至本机，并在本机RViz同时显示”。保留已实现的双客户端能力，但不要求两台物理电脑验收；现有PSDK新链路尚无ROS发布桥接，需补`Image`和`PointCloud2`，沿用本机Humble环境。真实取流仍先处理已复现SDK内存错误，当前未开启新的录制。

2026-11-17 MVP开发接续：已新增SDK无关双TCP分发、增量H.264/点云接收、有效合成双客户端集成测试，并接入`metadata_inspect.c --stream`。持续控制器有独立Stop，短时探测保留20秒限制；`--stream`仍在读取配置和初始化SDK之前受默认关闭的修复门槛限制，当前未运行真实采集。妙算原生开发目录为`/open_app/workspaces/dji/l3-dev/mvp-20261117`，SDK库仍为原已复现越读的hash。最新运行说明及验证边界只维护在[开发方案](docs/REMOTE_SYSTEM_DEVELOPMENT_PLAN.md#7-已实现代码运行与实测边界)。

同日网络：用户已安装4G模块；妙算经机载默认出口DNS及HTTPS实际通过。两端官方Tailscale 1.104.7静态包已校验并以用户态进程运行，已授权同一Tailnet，私有状态在各自`~/.local/state/l3-tailscale/`，未改系统路由、未自启。妙算Serve9101/9102、本机SOCKS1055已工作，实际4G路径上两个接收实例已解码有效合成双流并通过单端断开/重连测试；并非真实L3或两台物理PC验收。路径为DERP中继，RTT约313~721ms。USB中断后通过Tailnet SSH完成最新原生编译、13项CTest及默认禁用门槛验证。USB接口名勿写死；VNC服务曾卡住，已单独重启Vino并降为1280×720。登录链接与节点身份留在本地，不入仓库。

2026-11-16 测试结果接续：先读[首次测试记录](docs/TEST_REPORT_2026-11-16.md)。L3 DEFAULT H.264 8 秒探测收到 518416 bytes / 194 callbacks，电脑解码 1920×1080 真可见光预览；该轮退出 CoreDeInit 时 SIGABRT，随后 ASan 在运行期复现 SDK `DjiMopChannel_UsbBulkSendData` 从 28 字节源缓冲读取 4096 字节。没有开启点云录制或实际收 XYZ，不得直接重跑录制；先取得并验证 SDK 修复。点云控制器 10 个 Linux 纯模拟场景与完整原生构建通过，不是实机点云验收。当前会开启录制的入口默认禁用。短时视频样本是结束后传回电脑，尚不等于持续实时回传。

2026-11-16 后续测试启动：用户已要求推送开发文档，并进行妙算端 L3 视频和点云有线回传测试；用户已确认退出 Pilot 2，且当前没有其他录制任务。以下“暂停”是上一轮整理方案时的历史状态。当前先完成视频探测，点云采用单次短时测试并准备独立停录机制，仍然严禁起飞和飞控。测试结果另行记录，不预先将双流标为通过。

2026-11-16 当前接续：先读[空地多模态数据传输开发方案](docs/REMOTE_SYSTEM_DEVELOPMENT_PLAN.md)。用户本轮要求先整理网页讨论方案，新的取流测试已暂停。妙算接 M400 E2，电脑接飞机调参 USB，SSH `.130` 已成功；妙算 Ubuntu 20.04/AArch64/GCC 9.4，独立 PSDK 3.18.0 元数据程序已原生构建并运行成功，确认 M400 19.01.10.03、PSDK 负载位置 1 为 L3。SDK 初始化、软件会话启动及清理均成功；未运行视频/点云订阅或录制。应用凭据已配置在本地与妙算私有文件，禁止复制到 Git。下一开发阶段是有界 H.264 解码验证和有独立停录机制的点云探测；原生4G/Tailscale/多客户端为待验证阶段。最终业务数据不经过遥控器，现有 C 模块保留复用，暂不迁移目录或配置自启动。下方旧状态保留为历史记录。

2026-11-04 妙算路线接续：请先阅读 [妙算 3点云开发流程](docs/MANIFOLD3_POINTCLOUD_WORKFLOW.md)，按设备上线、PSDK 实际收点、有线传输、ROS/RViz、遥控器转发的顺序开发验收。当前本机 Ubuntu 22.04 / ROS 2 Humble 的 RGB/RViz 链路已验证，真实 XYZ 尚未取得，妙算 3尚未接入；此前已批准的一次及后续三次地面录制均已停止，授权已用完。该流程为实施计划，不是已完成的驱动。下文保留历史交接记录，以新流程的状态与边界为准。

更新：2026-11-03，Asia/Shanghai。本文供在 Linux 电脑继续开发的 agent 使用。

## 1. 用户目标与当前阶段

最终目标是 Matrice 400 挂载禅思 L3，实时获取可见光图像和真实激光点云到电脑处理/展示，之后集成秒算3和 Linux。用户不熟悉 Android 开发，需要给出可直接执行的说明。

本次先完成了可见光链路：

```text
L3 → M400 → 无线图传 → RC Plus 2 Android App（MSDK 5.18）
                                  ↓ NV21 回调 → JPEG
                            USB / ADB reverse
                                  ↓
                         Windows Python → BGR / OpenCV
```

**严禁起飞，只允许获取 L3 数据。不要为了取点云启电机、解锁、起飞或调用飞控。**

## 2. 已实机确认的事实

- 设备：Matrice 400、Zenmuse L3、DJI RC Plus 2；遥控器 Android 11 / API 30。
- 遥控器已允许 ADB 调试；安装的 App 已通过 MSDK 注册，运行时确认产品为 `DJI_MATRICE_400`。
- 包名：`com.dji.sampleV5.aircraft`。SDK 版本：5.18.0；Android build compile/target API 35、min API 24、arm64-v8a。
- 相机精确类型 `ZENMUSE_L3`；本机实际端口 `PORT_1`；当前源 `WIDE_CAMERA`，硬件返回范围 `[WIDE_CAMERA, POINT_CLOUD_CAMERA]`。下一设备需重新枚举。
- 已收到并显示真实可见光场景。图传帧为 1920×1080，画面本身可能含黑边，不等于相机原始测绘照片分辨率。
- SDK 解码回调为 NV21。发送端最多每 200 ms 取一帧，复制 SDK 缓冲后交给容量为 1 的最新帧队列；编码 JPEG quality 80；PC 解码为 `uint8` BGR 数组。
- 18:28 左右的 24.09 秒观测窗口约 4.57 fps，协议错误 0。
- 本地最终统计：887 帧、242.109 秒（包含启动等待）、平均 3.664 fps、1 次连接、0 个协议错误、superseded_frames=19，结束状态 `stopped`。不能把这写成相机原生帧率或稳定 5 fps，0 协议错误也不代表无线链路零丢包。
- APK 已编译、签名校验、覆盖安装并在真机运行。软件中没有起飞、电机、飞控、对频、云台动作或相机源写操作。
- Python 离线协议测试及 Windows GUI 烟测已通过，覆盖拆包、重连、无效长度/尺寸拒绝、BGR 解码、有限帧退出、首帧 Unicode 路径写入和有界缓冲。

统计是历史验收记录，不是现在设备还在线的承诺。不要把真实图像、日志或设备身份上传仓库。

## 3. 代码与上游

本仓库不是整份 DJI SDK。它保留自定义代码、可复现补丁、接收器与文档：

| 文件 | 用途 |
|---|---|
| `android/L3ReadOnlyActivity.kt` | 专用遥控器页面：SDK 就绪后枚举 L3，异步读元数据，预览并取帧传输 |
| `android/patches/msdk-5.18-l3-read-only.patch` | 对固定上游提交的完整修改，包含新 Activity、Manifest、USB 入口与 networkImp |
| `pc_viewer/receiver.py` | 接收、校验 JPEG、解码 BGR、显示、状态 JSON；可作为模块调用 |
| `pc_viewer/test_protocol.py` | 无硬件合成数据集成测试 |
| `scripts/start_linux.sh` | Linux USB 映射、启动专用页面、启动接收器 |
| `docs/LINUX_SETUP.md` | Linux 最小环境、可选 ROS 2、Android 构建和点云接续计划 |

官方上游：[dji-sdk/Mobile-SDK-Android-V5](https://github.com/dji-sdk/Mobile-SDK-Android-V5)。本次下载分支 `dev-sdk-main`，ZIP 注释给出的准确提交为：

```text
91bf2d957e74635932ae639bc9bc9ac70eb200f4
```

原始 ZIP SHA256：`bcaef6597d374ac3e901037b39e2f5ebe4b39aa71990a1e08ef34cb3525b3f2e`。构建入口是 `SampleCode-V5/android-sdk-v5-as`，任务 `:sample:assembleDebug`。补丁不包含个人机器的 Gradle 配置或 App Key。

版本：JDK 17、Gradle 8.12、AGP 8.7.0、Kotlin 2.1.0、Android API 35，已有 build-tools 34.0.0 成功构建。上游虽然定义 NDK 21.4 变量，但本次工程没有使用它编译原生源码，不要提前下载大体积旧 NDK。

补丁做了四件事：

1. 新增 `L3ReadOnlyActivity`，只用相机读取接口，精确匹配 L3。
2. Launcher 指向专用页面，保留原示例源代码但不从其控制界面操作。
3. `UsbAttachActivity` 同样跳转专用页面，避免 USB 事件切回原主页。
4. 添加 `runtimeOnly deps.networkImp`，提供注册所需 SDK 联网能力。

Windows 本地还配置过 JDK 路径、SDK 路径、代理和 `android.overridePathCheck=true`。这些不是跨机配置，不应直接抄到 Linux。上游带旧 JCenter/Fabric/Bintray 仓库，本次在已有本地代理下解析成功；以后如依赖解析失败，应根据实际错误处理，不要盲目升级整套 SDK/Gradle。

## 4. 两端分工和通信协议

MSDK 始终在遥控器 Android App 中运行。电脑只提供 ADB USB 端口映射、TCP 接收、处理和显示；电脑由 Windows 换成 Linux 不要求重写 APK。

遥控器 App 连接自身 `127.0.0.1:9000`。电脑运行：

```bash
adb reverse tcp:9000 tcp:9000
```

ADB 把这个连接送到电脑 `127.0.0.1:9000` 的接收服务。接收器绑定 loopback，不需要打开公网端口。更换电脑、重新连接 USB 或 ADB 重启后要检查映射与授权。

每帧由 32 字节大端头和 JPEG 组成，Python 格式 `>4sIIIQQ`：

| 字段 | 类型 | 含义 |
|---|---|---|
| magic | 4 bytes | ASCII `L3F1` |
| payload_length | uint32 | JPEG 长度 |
| width / height | uint32 各一个 | 解码图像尺寸 |
| sequence | uint64 | 本次 App 进程的采样序号 |
| remote_callback_monotonic_ns | uint64 | 遥控器接收回调时的单调时钟 |

**时间戳不是传感器曝光时间，不是硬件同步时间，不能直接与 PC 时钟相减来测单向延迟。**

PC 限制 JPEG ≤8 MiB，尺寸 ≤8192、总像素 ≤32 Mi，验证 JPEG 头尺寸与协议尺寸一致；断线重新 accept，最新帧单槽避免积压。GUI 使用显示副本，`Frame.image` 保留无叠字 BGR。

接收器模块用法（先关闭独立 viewer，避免端口占用）：

```python
from receiver import Receiver  # 在 pc_viewer 目录运行，或将该目录加入模块路径
rx = Receiver()
rx.start()
try:
    frame = rx.latest_frame()
    if frame is not None:
        bgr = frame.image  # uint8, H×W×3；修改前 copy()
finally:
    rx.stop()
```

这是单次读取示例；实际算法需要自行循环获取最新帧，并跳过重复序号。

## 5. 尚未完成的工作

- Linux 电脑的 ADB、真实 USB 链路、Python GUI 和持续收帧验收。
- 真实 L3 XYZ / intensity / RGB 点云的订阅、解包、坐标系和单位验证。
- ROS 2 `PointCloud2` / `Image` 发布、RViz2 配置。
- 秒算3应用部署、点云经 MOP 下传、带宽和延迟测试。
- 点云与 RGB 硬件时间同步、标定和高精度建图。

**不要把 `POINT_CLOUD_CAMERA` 的图像当作 XYZ 数据；换 Linux 或装 RViz 不会自动增加点云接口。**

## 6. 真实点云：已知证据与下一步

官方 L3 FAQ 明确：点云录制期间，可由 OSDK/PSDK 设备订阅实时点云。实时流是用于现场预览的抽稀数据，不能等同于存储卡内的高精度测绘数据。

官方 PSDK `DjiTest_CameraManagerSubscribePointCloud()` 示例使用 MOP 通道 **49154**，UNRELIABLE，按负载挂载端口寻址，接收彩色点云结构。49154 是 DJI MOP channel ID，不是 PC TCP/UDP 端口。该示例会调用启动/停止点云录制，只接收 30 包，然后停止；**不要照搬综合示例运行**。

本机 5.18.0 provided JAR 的 `javap` 和 `MopVM.kt` 已确认存在：

```text
connectPipeline(ComponentIndexType, int, PipelineDeviceType, TransmissionControlType)
```

因此可提出有界实验候选 `已确认L3端口 / 49154 / PAYLOAD / UNRELIABLE`。注意线上及随包 HTML 文档仍可能只列旧三参数重载；这是发现候选路径的依据，**不是 MSDK 已成功直接取 L3 点云的证据**。

下一位 agent 按顺序执行：

1. 先在 Linux 复现已有 RGB 路径，保存脱敏测试结论。
2. 重新核对当前 SDK、固件和官方点云协议；确认 L3 扫描/录制状态满足订阅前提，清楚说明必要采集操作，遵守用户授权和地面限制。
3. 在专用页面内做一次有界 MOP connect/read/disconnect 实验，不发送测试数据，不调用飞控，不盲扫 ID。
4. 接收线程使用循环而非递归；只解析 `result.length` 有效字节，处理部分包、边界、断流和取消。按匹配版本的 packed 定义核对 flag/seq/timestamp/dataByte、点结构和单位，不能凭点数看起来合理就宣布成功。
5. 只有持续收到有效坐标、点数和序号，才认定 MSDK 直取成功；只连接成功或没有数据都不能证明全部支持/不支持。
6. 若该路径没有成功，采用标准机载路线：`L3 → M400 → 秒算3 PSDK → 网络 → Linux PC`，先验证有线，再考虑 `秒算3 → 自定义MOP → RC App → USB → PC`。
7. 取得真实数据后再封装 `sensor_msgs/msg/PointCloud2`，明确 frame_id、坐标轴、单位和时间戳含义，配置 RViz2。只有本地显示时可以先用固定 L3 frame，不要伪造世界坐标或硬件同步。

当前 M400 标准 PSDK 相机管理路线要求秒算3。MOP 的基础互联能力不能简单等同于全部相机高级能力，所以也不能断言任何客户端都绝对必须使用秒算3。

PC 可通过 **M400 调参 USB 口** 的虚拟网络访问已经装在 E-Port 上的秒算3，再接收秒算3应用发出的数据。飞机 USB 不直接变成 L3 XYZ 设备。**秒算3自身 USB-C 不支持直接接电脑**，不要把两个 USB 口混淆。

本轮点云调研未操作设备。当前点云教程要求关闭 Pilot 2；历史 L2 通道说明提到冲突优化，不能据此保证 L3 可与 Pilot 2 并发。不要为了得到机身感知数据执行文档中的解锁/起飞流程，本任务只允许 L3。

## 7. 原 Windows 工作目录（仅供定位，不是 Linux 路径）

```text
E:\如影随形\DJI_MSDK\
  Mobile-SDK-Android-V5-dev-sdk-main\SampleCode-V5\android-sdk-v5-as\
  Mobile-SDK-Android-V5-dev-sdk-main\SampleCode-V5\android-sdk-v5-sample\
  pc_viewer\
  build-debug.cmd
  start-l3-viewer.cmd
```

Windows 工具位置：JDK17 在 `E:\javaJDK`，SDK 在 `D:\AndroidSDK`，Python 在 `D:\anaconda\python.exe`，Android Studio 在 `F:\Android\Android Studio`。不要把这些路径写进 Linux 配置。

实际 App Key 只存在原 Windows 本地工程；不要复制进 Git。新建应用时包名须匹配 `com.dji.sampleV5.aircraft`。已有 APK 使用同一个包名/签名，覆盖安装要保持签名一致，不能未经评估卸载已有 App 来规避签名问题。

## 8. 官方参考

- [MSDK 官方源码](https://github.com/dji-sdk/Mobile-SDK-Android-V5)；[运行 Sample](https://developer.dji.com/doc/mobile-sdk-tutorial/en/quick-start/run-sample.html)
- [相机视频与取帧 API](https://developer.dji.com/api-reference-v5/android-api/Components/IMediaDataCenter/ICameraStreamManager.html)
- [ADB 反向端口映射](https://developer.android.com/develop/ui/views/layout/webapps/access-local-server)
- [L3 官方 FAQ](https://enterprise.dji.com/zenmuse-l3/faq)
- [PSDK 点云示例](https://github.com/dji-sdk/Payload-SDK/blob/master/samples/sample_c/module_sample/camera_manager/test_camera_manager.c)
- [PSDK 相机管理](https://developer.dji.com/doc/payload-sdk-tutorial/en/function-overview/advanced-function/basic-camera-management.html)
- [PSDK 开放能力](https://developer.dji.com/doc/payload-sdk-tutorial/en/development-preparation/development-platform-overview/open-capability-list.html)
- [秒算3连接方式](https://developer.dji.com/doc/payload-sdk-tutorial/en/manifold-quick-start/manifold-connect.html)
- [秒算3互联能力](https://developer.dji.com/doc/payload-sdk-tutorial/cn/manifold-quick-start/psdk-capabilities-overview.html)
- [实时预览数据质量的官方支持答复](https://github.com/dji-sdk/Payload-SDK/issues/480)

