# 基础感知操作

## 版本与环境

开发工作目录：`/home/agpc/Desktop/agps-perception-v1`。原完整标定目录仍为`agps-docker/workspace`；不要同时打开两个系统争用同一相机。标签及回滚见`versions.md`。

感知模型在宿主独立`.venv-perception`运行，GUI/ROS在`agps-perception-ui`容器运行。它们只交换最新原图和结果文件，不混装Python包。标定会话复制在新目录，原会话未删除或覆盖。模型与数据不上传Git。

## 安装与启动

```bash
cd /home/agpc/Desktop/agps-perception-v1
bash scripts/start_perception.sh install
# 明确选定会话，只读核查后生成忽略的本机配置；更换标定时重新执行。
.venv-perception/bin/python scripts/configure_perception.py \
  --session data/calibration_integrated/sessions/rig10_dual_lidar_20261029_094139_071969
bash scripts/start_perception.sh gui
```

GUI需要桌面DISPLAY/Xauthority，以及已准备的MVS和固定版本Hesai SDK。GUI容器依赖准备见environment.md。未准备本机标定配置时仍可启动视觉检测，距离为空。

桌面快捷方式安装：`bash scripts/install_perception_launcher.sh`。安装器复用桌面和应用菜单的 `air-ground-perception-system.desktop`，保留原系统名称、图标及其他属性，仅将 Exec/Path 指向当前 worktree 的 `start_perception.sh gui --desktop`。原 `agps-calibration.desktop` 独立标定入口保留。旧预览入口 `agps-perception-preview.desktop` 先备份再移除，不再新增第二个系统图标。当前 worktree 的 `install_desktop_launcher.sh` 和 `launch_gui.sh` 兼容入口也转入相同启动链路；原 workspace 内同名文件不变。

所有被替换/移除的入口先备份到 `data/perception/launcher-backups/<时间戳-随机后缀>/`，含 SHA-256 清单和 `restore.sh`。需要恢复时运行安装器打印的 `bash <备份目录>/restore.sh`，恢复本次变更前的桌面及菜单入口（包括预览图标）；重复安装已统一的入口不再写文件或产生备份。恢复仅涉及入口，不停止进程或切换依赖。桌面启动日志位于 `data/perception/logs/desktop.log`。

launcher 检查容器字体/MVS 转码库，缺失时仅在独立容器内以 root 准备；GUI 使用运行 launcher 的宿主 UID/GID（本机 UID 2001）。启动时只补回该宿主用户已拥有的 video/render 数字组，不传入 docker/sudo 等组；降权后所有 capability 为 0、NoNewPrivs=1。无需 privileged、额外设备映射或容器重建。已运行 GUI 的组不会被原地修改，修复在下次正常启动 GUI 时生效；不要为应用此修复中断正在采集的会话。诊断和验证见 [环境管理](environment.md#gui-nvrm-权限与进程组)。

自定义配置可使用 `configure_perception.py --output <配置路径>`，启动时设置 `PERCEPTION_CONFIG=<配置路径>`；worker 与 GUI 从同一配置读取标定会话。`PERCEPTION_PYTHON` 可指定独立解释器。`PERCEPTION_RUNTIME` 必须位于本工作区，GUI 自动映射为 `/workspace/...`；自定义 runtime 时，status/stop 也需使用相同环境变量。会话须位于工作区或 `AGPS_CALIBRATION_DATA` 对应的只读挂载中。

1. 总览点击“刷新设备”（位于未绑定相机区域），再连接需要的相机。也可沿用“一键启用”。
2. 点击“目标检测”，人车框显示在各自相机画面上。没有目标时没有框。
3. “显示距离”只控制标注；无雷达覆盖或关联不可靠时显示“—”。
4. “目标详情”显示所选检测的原图、红色关联点和该点簇的三维视图。这是固定结果快照，不是不断更新的实时点云。
5. 总览“识别调试”进入相机调试的“目标识别”页。左右两路都可显示检测框；调节置信度、重叠抑制IoU、推理尺寸（640/960/1280）和人车/仅人类别，点击“应用到十路”。参数全局共享，状态显示“等待后端”或已应用版本；旧版本框会清除。不是仅改变画框阈值，而是后端对后续原帧使用新参数。
6. 此页“显示设置”调整提交频率上限和结果有效期。实际FPS与原帧年龄在画面底部显示；过期框自动消失。
7. 暂停目标检测不停止原始相机采集；关闭GUI会异步结束本GUI拥有的设备与交换线程。

后台状态与停止：
```bash
bash scripts/start_perception.sh status
bash scripts/start_perception.sh stop
```

停止命令仅停止该目录拥有的感知worker与CLI启动的雷达桥接；页面启动的采集/桥接请在“激光雷达”页面停止，关闭窗口也会释放。GUI可继续原有预览。切换模型/配置先执行 `bash scripts/start_perception.sh stop`，再执行 `bash scripts/start_perception.sh gui`，不能把旧worker当成已加载新配置。已有 worker 参数不同或旧记录无法核实配置时，启动会明确拒绝，不自动停止原进程。

## 激光测距

总览“一键启用”会分别启动相机、AT128、QT128及ARS548；“一键断开”会停止两台激光雷达和各自的完整点云桥接。激光雷达页使用AT128/QT128两个标签页，可独立查看和启停；总览显示两台的实际点云状态，一台在线不等于双雷达在线。日常也可在对应标签页点击“启动采集”。按启动时明确选择的标定会话，页面自动使用登记topic/frame并启动完整PointCloud2桥接；无需另外运行终端命令。页面显示完整点数和当前测距登记，预览仍可抽样。联合标定中切换会话不会静默更换测距标定；更换测距来源需停止后重新配置并启动。

下面的CLI用于独立运行或诊断，不能与页面同时启动同一雷达桥接。使用明确的当前会话路径：

```bash
bash scripts/perception/lidar.sh probe --lidar AT128 \
  --session data/calibration_integrated/sessions/rig10_dual_lidar_20261029_094139_071969
bash scripts/perception/lidar.sh start --lidar AT128 \
  --session data/calibration_integrated/sessions/rig10_dual_lidar_20261029_094139_071969
```

无已有驱动时可加`--start-driver`启动所配置驱动；占用时会拒绝重复启动。QT128同理替换lidar名称。默认up-vector为当前Hesai原始frame的Z正方向；更改安装或坐标转换后必须重新核对。

原已登记的AT128主标定留出通过；QT128原留出未通过。2026-11-02补齐cam6–cam7后，当前会话的十边网络尚未冻结，雷达外参仍关联旧视觉网络，当前测距因此被参数校验拦住；按用户选择保留当前会话，待完成标定处理后再做实机测距验证。软件能兼容经核验的闭环优化结果，不会因优化后位姿不再严格等于各条原始边而全局加载失败。测距为相机光心到目标可见表面代表点的欧氏距离，不是完整三维包围盒中心。

时间关联使用同主机接收时间，并显示时间差；不是硬件曝光同步。墙面、地面、遮挡、多个深度簇、点数不足、时间差超限、身份或标定不符都会拒绝测距。

## 离线图片与配对回放

```bash
bash scripts/perception/run.sh image data/perception/examples/bus.jpg --device 0
bash scripts/perception/run.sh video /path/to/video.mp4 --device 0 --max-frames 300
bash scripts/perception/run.sh pairs --session /path/to/session \
  --pairs /path/to/paired.jsonl --output data/perception/paired-new
```

图片输出原图副本、标注图和JSON。单RGB图无激光距离；配对回放需明确的对应完整点云和同域时间戳。图像样例检测、模拟十路吞吐与真实十相机运行属于不同验证项，不能互相替代。

## 接入自研模型

在`calibration_system/perception/backends/`新增适配器，遵循`interface-contract.md`。设置本地配置的`backend="包路径:类名"`与`model`路径；依赖安装在新的独立环境。输入输出兼容的后端可以直接切换配置，新的雷达字段/BEV输出须实现对应适配；不可仅换权重路径就宣称兼容任意模型。

## 本机漏检对照与当前设置

2026-11-01对留存cam5/cam6原图使用同一YOLOv8n模型做尺度对照：cam6在640下即使将置信度从0.30降到0.15也没有框，960/0.30时检出该区域人员（约0.49）。这是这组图的对照，不代表全场景准确率；1280低阈值还出现重复框。

该轮测试持久设置为960、置信度0.30、IoU0.70、人车类别。之后35秒左右两路真实预览中cam5/cam6均出现人框、相机零读帧错误，AT128页面约16万完整点/帧、10Hz预览正常。两路目标无AT128投影覆盖，因此没有距离；不把空距离当作驱动失败。完整证据位于 `data/perception/verification/debug-camera/` 和 `debug-live-final/`，不上传原图与日志。


## 逆光坐姿检测更新（2026-11-01）

默认模型已从YOLOv8n升级为YOLOv8m，默认960输入、0.30置信度；本机保留用户选择的“仅人”，不会替用户改回人车类别。详见 [真实原图对照与限制](detection-quality.md)。已有 `settings.json` 优先于默认值；可在相机调试→目标识别查看和修改。

模型与依赖依旧在独立感知目录，标定参数和相机曝光未改动。只换推理worker即可生效，不要求重启相机或雷达。模型优先级：命令行 `--model` > 配置文件 `model` > `PERCEPTION_MODEL`；本机 `data/perception/local.json` 已显式固定medium。回退时先停止受管理worker，将配置 `model` 改为原 `yolov8n.pt` 的本地路径，再用同一配置启动；仅设置环境变量不能覆盖配置中的model。不要删除模型、运行设置或标定会话。

2026-11-01已启用GPU FP16（CPU回退FP32）和等价完整点云投影优化。实际十路检测仍约2.7FPS/路，源帧号约30Hz；前向复杂坐姿测距仍有点归属歧义，详见 [运动性能与测距诊断](motion-performance.md)。实验性分割/聚类未部署为测距通过条件。

多人测距对同一帧各框分别取支撑，并处理交叠框的深度归属；邻近人员回波不直接当作墙面。远距坐姿仍需足够、分布合理的完整点云支撑；多个合理深度、同距争抢及遮挡不明确时保留“—”。历史回放和合成回归不等于现场精度验收，详见 [多人关联说明](multi-person-ranging.md)。

2026-11-03修复了直接连接与全景网络的依赖耦合：对当前明确登记的原始相机—雷达外参，独立核验本相机内参、板参数、雷达身份/校正、训练来源和留出材料后，可使用 `local_direct`。当前仅cam1–AT128通过这条局部路线；没有替换会话或回退旧视觉网络。cam2～cam10的派生测距继续要求通过全景网络校验，QT128原失败留出仍不放行。目标详情会说明“本相机直接标定”或“全景网络推导”。

现场录制增加 `--wait-for-result`：缓存原图和当时完整点云，再匹配同请求的检测结果，防止录制到原图却丢失稍后返回的框/距离。多人、坐姿现场验证仍需真实人员和独立距离参考；无人员片段只用于链路检查。
