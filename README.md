# 空地感知标定系统V1.0

面向 NVIDIA Thor / Linux ARM64 的十路相机、AT128/QT128激光雷达和ARS548毫米波雷达调试、采集与标定系统。本分支只发布当前完整上位机的核心源码、必要配置、启动脚本和自动测试。

## 当前功能

- 总览：十路已绑定相机和五路未绑定预览，手动刷新、单设备连接与全传感器启停。
- 相机调试：两路独立选机、预览、增益调节和普通图片保存；设备身份通过悬停查看。
- 激光雷达：AT128/QT128切换、实时点云、显示点数和点大小调整。
- 联合标定：十台相机内参、相邻相机外参、任意cam1～cam10与AT/QT的20种组合、留出验证、投影和导出。
- 数据管理：类别/设备/用途/组号命名，整组查看、删除、撤销；采集记录可收起，预览与记录高度可拖动调整。
- ARS548：驱动接入、点云显示及角反检测参数调整。

已接入独立环境的YOLOv8m人车检测和激光距离关联，见 [感知操作说明](docs/perception/operation.md)。标定参数的生成和几何精度验证是不同步骤；界面保留验证未通过及缺少闭环等状态。

桌面与窗口采用 `assets/icons/311-lab-badge.png` 实验室标识，原图标保留。设备状态面板与窗口自适应设计已合入当前系统。

## 目录

```text
calibration_system/ui/                         # 完整上位机及总览
calibration_system/radar/                      # 毫米波调试与标定
calibration_system/integrated_calibration/
  camera/ core/ lidar/ workbench/              # 当前系统自有采集、UI和标定逻辑
  tools/cam1_at128p/fast_calib_offline/         # FAST-Calib适配和必需C++源文件
  drivers/hesai_at128/                         # 自有驱动桥接、配置与构建入口
scripts/                                      # 桌面入口与依赖准备
drivers/ars548_nebula/                        # ARS548源码和项目适配
tests/                                       # 当前系统的软件回归
```

旧独立工作台、重复的旧相机/激光包及其启动入口不包含在本发布快照中。`integrated_calibration/workbench/`是当前系统正在调用的联合标定核心，必须保留。

## 环境与构建

推荐使用已有 ROS 2 Humble / Ubuntu 22.04 容器。需要 Python 3.10、NumPy、SciPy、OpenCV（含ArUco）、PyQt5、PyYAML；原生标定需要CMake、编译器、PCL和OpenCV开发库。ROS环境还需rclcpp、sensor_msgs、rosbag2及Python消息支持。

```bash
sudo apt-get install python3-numpy python3-scipy python3-opencv python3-pyqt5 \
  python3-yaml python3-pytest build-essential cmake libpcl-dev libopencv-dev
source /opt/ros/humble/setup.bash
```

MVS为独立环境依赖，安装海康Linux SDK至`/opt/MVS`或设置`MVS_ROOT`，不提交SDK安装包。大恒SDK按需另行安装。

禾赛SDK固定为官方v2.0.12（`534c707846a810e8211b93446f878dbf415f7000`），不重复上传其源码或二进制：

```bash
bash scripts/prepare_hesai_sdk.sh
bash calibration_system/integrated_calibration/drivers/hesai_at128/scripts/build.sh
bash calibration_system/integrated_calibration/tools/cam1_at128p/fast_calib_offline/build.sh
```

准备脚本也可接受已安装的同版本SDK路径。它只准备源码链接及本系统需要的设备校正配置，不修改网口或传感器。AT/QT设备校正文件与绑定SN对应；更换设备时须重新读取，不能直接套用。FAST目录内`generated/*.h`、`*.hpp`和`multi_scene.cpp`是编译必需源文件，保留其许可证；构建产物及生成过程清单不上传。

ARS548环境按`drivers/ars548_nebula/README.md`构建。发布快照排除上游录包测试样本，运行构建使用`BUILD_TESTING=OFF`；本仓库的Python软件检查仍保留。厂商SDK、ROS、驱动本地build/install均须在目标机器准备。

## 运行

```bash
./run.sh gui
# 或安装桌面快捷方式
bash scripts/install_desktop_launcher.sh
```

宿主机已有名为`agps`、将本项目挂载为`/workspace`的容器时，可运行`bash scripts/launch_gui.sh`。该脚本按本机DISPLAY/Xauthority转发桌面；其他机器应配置自己的挂载和显示环境。

先手动刷新设备，再连接或启动预览。联合标定流程见[操作说明](docs/calibration/workflow.md)。相机编号绑定见`integrated_calibration/camera/bindings.py`；雷达配置见`integrated_calibration/lidar/devices.py`。

## 数据与参数

新会话默认保存在`data/calibration_integrated/sessions/`，可设置`AGPS_INTEGRATED_DATA_ROOT`更换存储根。图片、rosbag、点云、求解运行目录、报告、日志、缓存及本机历史标定会话均不上传。

已有参数和采集数据仍保留在原电脑。跨机器续用时单独交接完整会话，再通过“导入会话副本”导入；版本、SN、图像尺寸和历史哈希继续校验。仅clone本分支不会自动获得该电脑已有的内外参。

## 软件检查

```bash
QT_QPA_PLATFORM=offscreen python3 -m pytest tests --ignore=tests/gui -q
QT_QPA_PLATFORM=offscreen python3 -m pytest tests/gui -q
python3 scripts/check_release_contents.py
```

测试使用临时数据；真实相机、网络、ROS点云链路及目标机器编译仍需各机器验证。团队分支规则见[CONTRIBUTING.md](CONTRIBUTING.md)。

## 基础感知开发

日常仍使用“空地感知联合调试系统”入口；目标检测是同一完整系统的增量功能，相机调试中的“目标识别”页调整参数，总览显示结果。底层推理环境独立。

`feature/perception-v1`在完整标定系统上加入可独立关闭的YOLO人车检测和保守激光测距。模型运行于独立宿主Python环境，GUI与ROS沿用隔离容器。原始会话不会被推理修改；仅可靠时空关联显示距离。

```bash
bash scripts/start_perception.sh install
bash scripts/start_perception.sh gui
```

详细步骤见[感知操作说明](docs/perception/operation.md)、[环境管理](docs/perception/environment.md)、[融合约定](docs/perception/fusion.md)及[历史版本](docs/perception/versions.md)。默认模型为官方YOLOv8n；模型、采集文件、运行日志不纳入Git。参数与验收限制按所选会话报告显示，求解或推理运行成功不代表测距精度已验证。
