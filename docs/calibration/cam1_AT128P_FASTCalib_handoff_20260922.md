# cam1–AT128P / FAST-Calib 外参标定交接

整理日期：2026-09-22。工作机：ybbb-Lenovo-Legion-Y70002021，Ubuntu 22.04 / ROS2 Humble。

## 0. 新对话先读：当前做到哪里

用户要标定 cam1 与 AT128P 的外参，已有官方规格四圆孔 ArUco 板。相机曾被移动，因此旧单场景外参失效；当前有效数据是 `session_02` 的十组。已完成两条路线：

1. 本地 ArUco/PnP + 雷达独立圆拟合 + 多姿态鲁棒配准，7组训练、2组验证，1组排除。
2. 用户要求同批数据跑官方流程后，已拉取官方 FAST-Calib，保留数值算法，适配 ROS2 离线输入并成功编译运行。十组中六组官方提取成功，官方多姿态代码实际只使用最后三个训练记录，即第4、5、7组。

共同留出验证（第9、10组，使用相同的本地提取孔中心）：本地6.057px / 15.412mm，官方5.563px / 13.649mm。官方结果有小幅改善，未达到“高精度验收通过”的结论。未把新外参写入驱动、未发布TF、未改设备配置。

**接手不要做：** 不要重新采集或重算一切；不要用相机移动前的 `scene_01`；不要称此次为原封不动运行官方ROS1 launch；不要把训练残差当真值精度；不要声称当前PTP正常；不要未经用户要求替换线上TF。

文档性质：包含当前可见对话中的用户请求脉络、已保存结果和执行流程。早期助手逐字回复与全部工具日志未完整保留在当前上下文；本次检查也未找到预期日期的本机会话归档目录。因此下文“对话记录”是忠实整理的交接记录，**不是冒充完整逐字聊天导出**。数值与文件应以磁盘报告和源码为准。

## 1. 标定相关对话记录与决策经过

按发生顺序整理，引用为用户关键请求；回复与操作为摘要。

1. 用户：“我现在有fast_calib的标定版，想通过它标定相机与at128的外参，结合已有驱动和github上的相关开源为我规划实现路径。”提供实体板照片。
   - 目标确定为相机—激光雷达外参，不是毫米波雷达标定。参考 hku-mars/FAST-Calib 与 ROS2 移植项目。
2. 用户：“标定版的尺寸和摆放方式按照图中所示（与官方相同）。”提供1400×1000mm官方图纸。
   - 采用横向摆放、四孔和四ArUco布局。具体参数见下一节。
3. 用户：“先标定cam1，所有的设备现在都在交换机上连接。”
   - cam1序列号DB2189859；读取已有内参；AT128P使用 `/at128p/lidar_points`。
4. 用户执行 `bash run.sh preview --serial DB2189859`，报缺少 `--output-dir`。
   - 普通预览入口需要显式输出目录；后续提供专用一键采集入口，不再依赖这条不完整命令。
5. 用户确认两个设备都能看到板子，提供相机预览和点云截图。
6. 用户录制10s雷达点云，路径为旧 `scene_01/at128p_20260921_161906`，随后保存两张图片，表示期间均未移动。
   - 旧数据是静态假设下的非硬件同步采集。先完成点云提取、板面和孔中心检查、初步单场景外参。
7. 用户：“进行提取”“进行下一步”“fast calib官方的要求是录制几个姿态的标定版？”
   - 官方README支持单场景；多场景要求至少三个不同场景，示意正前/右/左。推荐8～12组、后来安排10组是本地提高冗余的建议，不是官方硬性要求。
8. 用户旋转板面，要求采集所需数据。
9. 用户：“我重启了at128……但是相机位置被移动，因此上一外参无法使用。原文件夹不为空，相机存储新图像的位置也需要修改。为我规划十组标定版姿势。”
   - 明确旧外参失效。新建 `session_02`，不覆盖早期图片/数据。采用距离、左右位置和倾角变化；保留最后两组验证。当前上下文没有完整保留当时十组姿态逐项口令，不应伪造。
10. 用户：“我需要一键保存一张图片并录制10s点云。”
    - 实现采集脚本、唯一时间戳目录、录包完整性检查。
11. 用户：“关闭相机预览我无法得知标定版是否在画面内。”
    - 改为持续实时预览，SPACE触发拍一张图片并录10s点云，不关闭预览；采集忙时防重复按键。
12. 用户：“十组采集完毕，最后几组没有严格按照要求采集。”
    - 不因姿态与计划不同就自动删除；检查实际可见性、孔提取、几何一致性。
13. 用户：“继续完成上一任务，计算出外参。”
    - 十组均完成约10s点云与图像采集；本地联合求解使用1～5、7、8组，排除第6组孔提取异常，9/10验证。保存矩阵、投影和报告。
14. 用户追问：“算法不一样吗？6.06像素、15.41mm误差大吗？激光雷达是不是不支持毫米级标定？”
    - 解释：本地与官方基本思路相似但实现不同，不能把本地结果称为官方输出。当前可试用融合但不宜精细轮廓验收；孔中心配准残差不等于外参平移真值误差，也不能用它判定雷达的精度上限。拟合可降低随机噪声但不能消除系统误差。
15. 用户：“同一批数据再跑官方流程。”
    - 拉取官方commit，适配离线入口、编译；按官方含ring分支跑十组；六组提取成功。官方multi只取最后三组，因此用4、5、7求解。9/10仍留出，共同特征验证5.56px / 13.65mm。另做官方自身提取的第10组验证。
16. 用户当前要求：“把完整的fastcalib外参标定相关对话记录和流程以及文件路径整理成一个md文档放到桌面，便于本机另一个codex对话接手。”
    - 本文件是交接产物。本次未启动采集、未修改外参或设备。

## 2. 设备、板子与内参

### 相机 cam1

- 型号 MV-CS023-10GC，序列号 **DB2189859**。
- 历史配置IP `192.168.1.213`，主机同网段IP `192.168.1.88`；这是采集配置记录，不是2026-09-22实时网络检查结果。
- 图像1920×1200，ROI偏移0,0；采集曝光5000us，增益约15.006。
- 内参原始文件：`/home/ybbb/桌面/cam1_parm_inside_DB2189859/calibration_20260918_111338/intrinsics.json`。

```text
K =
[1402.6420433542696  0                   961.5154070921806]
[0                  1399.2778175704968  619.1404352380555]
[0                  0                   1]
D = [-0.13049642395128963, 0.09306964903577186,
     -0.0010575024165713604, 0.0011653015713524362, 0]
```

不要对缩放后的预览图直接使用上述K；标定原图是1920×1200。改变镜头焦距、对焦、分辨率或ROI后应重新核查内参。

### AT128P

- IP `192.168.1.202`，目标UDP端口2369；网卡 `enp88s0`。
- 话题 `/at128p/lidar_points`，frame `at128p_lidar`，约10Hz。
- 启动入口：`bash /home/ybbb/lidar_radar_drive_ubuntu22.04/scripts/start.sh at128p`。先检查已有进程，不要重复启动占端口。
- 此批点云PointCloud2有 x/y/z/intensity(float32)、ring(uint16)、timestamp(float64)，point_step26；含大量零点。使用有限、非零有效几何点。
- 官方代码依据ring字段选择机械多线处理分支，不能仅凭产品“半固态”描述改变分支。

### 标定板

|项目|数值|
|---|---|
|外尺寸|横向1400×1000mm|
|ArUco边长|200mm|
|标记距离板边|50mm|
|标记中心横/纵间距|1100/700mm|
|圆孔直径/半径|240/120mm|
|圆孔中心横/纵间距|500/400mm|
|字典|DICT_6X6_250|
|ID排列|左上1、右上2、左下3、右下4|

```yaml
marker_size: 0.2
delta_width_qr_center: 0.55   # 半间距，不是1.1
delta_height_qr_center: 0.35 # 半间距，不是0.7
delta_width_circles: 0.5
delta_height_circles: 0.4
circle_radius: 0.12
```

用户确认与官方图纸一致，未完成独立计量级孔距/板平整度核验。

## 3. 数据路径与十组编号

主目录：`/home/ybbb/codex_prj/calibration_data/cam1_at128p/`

|目录|含义|
|---|---|
|`scene_01/`|相机移动前的第一轮，不可用于当前安装外参|
|`scene_02/`|早期试采目录，非当前十组；不要与session_02混淆|
|`session_02/`|相机移动后十组，是当前结果的数据来源|
|`session_02/calibration_results/`|本地流程结果|
|`session_02/official_fast_calib_results/`|官方核心流程结果|
|`FAST-Calib-official/`|官方源码，固定commit|
|`FAST-Calib-ROS2-reference/`|第三方ROS2参考代码，本次没有用它产出结果|
|`official_adapter/`|离线适配源码、运行脚本、生成头文件和构建目录|

以下场景目录均位于 `session_02/`，编号按目录时间排序，不能重新按人工姿态标签排序：

|组|目录|点云帧数|本地用途|官方提取|
|---|---|---:|---|---|
|1|scene_20260921_172415_357416|102|求解|成功|
|2|scene_20260921_172509_390018|102|求解|成功|
|3|scene_20260921_172610_655284|98|求解|失败|
|4|scene_20260921_173710_929541|101|求解|成功，最终求解|
|5|scene_20260921_174038_450366|102|求解|成功，最终求解|
|6|scene_20260921_174133_559850|102|排除|失败|
|7|scene_20260921_174233_106663|101|求解|成功，最终求解|
|8|scene_20260921_174433_257899|102|求解，残差较大|失败|
|9|scene_20260921_174620_249073|102|留出验证|失败|
|10|scene_20260921_174649_948012|102|留出验证|成功，仅验证|

每个场景含 `image.png`、`image.json`、`capture_result.json`、`at128p/`下sqlite3 db3及rosbag metadata和日志。原始数据全部保留，没有覆盖。

## 4. 采集工具与操作

代码目录：`/home/ybbb/codex_prj/camera_intrinsics_mvs/`

- `live_preview.py`：实时预览，新增 `--paired-record` 模式；相机由预览主线程独占，录包工作线程通过队列请求拍照。
- `capture_lidar_pair.py`：等待点云、录包、拍照回调、SIGINT收尾、完整性检查。
- `preview_lidar_pair.sh`：专用预览+采集入口，默认cam1和session_02。
- `capture_lidar_pair.sh`：独立拍照版本，不能与另一个占用相机的预览实例并行。
- 桌面入口：`/home/ybbb/桌面/cam1_AT128P一键采集.sh`。

使用桌面入口或：

```bash
bash /home/ybbb/codex_prj/camera_intrinsics_mvs/preview_lidar_pair.sh
```

保持cam1与AT128P相对固定，板子完整进入两个视场。SPACE启动一次：先等雷达首帧，再录约10s，录制过程中约2s保存新图像。忙时忽略重复SPACE；采集结束再移动板子；Q在非录制状态退出。每次使用唯一时间戳子目录。十组均通过拍照时间位于录包主机时间区间的检查。

**同步限制：** “图片保存时间落在录包期间”不等于硬件曝光同步。记录中雷达时间与主机Unix时间明显不一致，本次依据静态场景成立。不要把此数据宣称为PTP同步采集。若物体、板子、相机或雷达在录制中动，误差解释会改变。

## 5. 本地流程与结果

脚本：`/home/ybbb/codex_prj/calibration_data/cam1_at128p/session02_calibrate.py`

1. ArUco亚像素角点+已有K/D进行solvePnP，按图纸模型推导相机坐标中的四孔中心。
2. 雷达RANSAC提取候选平面，检查十组板面均对应plane1。
3. 每组抽帧索引5,15,…95，共10帧；拟合板面并投影；0.003m网格去重复。
4. 邻域角间隙提边缘、按布局初始化孔位置，独立鲁棒拟合圆。不是强制把四孔间距锁成图纸值。
5. 1～5、7、8组共28对孔中心进行soft_l1鲁棒刚体优化。6组孔距误配约73～90mm，排除；9/10不参与优化。

变换方向：`p_cam1_optical = R * p_at128p_lidar + t`，平移单位米。

```text
T_local =
[-0.00454582 -0.99958638  0.02839736  0.09109642]
[ 0.03406045 -0.02853595 -0.99901230  0.06409287]
[ 0.99940944 -0.00357410  0.03417608 -0.00389116]
[ 0           0           0           1         ]
```

训练整体RMS：13.22mm / 3.95px；留出验证15.41mm / 6.06px，验证最大单孔约8.64px。第8组部分孔距测得0.418～0.421m，而设计0.400m，需复查。

结果根目录 `/home/ybbb/codex_prj/calibration_data/cam1_at128p/session_02/calibration_results/`：

- `extrinsic_cam1_at128p.json`、`.yaml`：完整矩阵、逆矩阵和指标。
- `标定报告.md`：方法和局限。
- `camera_poses.json`、`lidar_holes.json`：逐组特征。
- `camera_scenes.png`：十组图片缩略图。
- `01`～`10`：`projection.png`、`holes.png`、`holes.json`、`board.npz`、`frame.npz`、`timestamps.json`、候选`plane*.npz`等。

旧单场景相关脚本 `extract_scene01.py`、`inspect_planes.py`、`fit_holes.py`、`solve_initial.py` 仅供历史参考，不要误当新流程入口。

## 6. 官方流程：实际运行内容

官方：https://github.com/hku-mars/FAST-Calib

commit：`1018ecfdf9deda51b91a8a11bd11972a0b159008`。

官方为ROS1工程，本机只有ROS2 Humble。此次没有运行原ROS1 launch；通过 `official_adapter` 将官方数值代码编译为离线可执行文件：

- `prepare_sources.py`：仅剥离ROS相关include并加入适配头；复制common_lib.h、color.h、qr_detect.hpp、lidar_detect.hpp、multi_scene.cpp；保存SHA256清单。
- `offline_ros.hpp`：文件配置代替ROS参数、stdio日志代替ROS日志、发布器为空；FLANN包含顺序修复编译冲突，PCL_NO_PRECOMPILE提前。
- `main.cpp`：从PCD和PNG输入，调用官方QR检测、`detect_mech_lidar`、排序和SVD；额外检查恰好四孔，否则退出而不输出伪矩阵。
- `run_dataset.py`：只读ROS2 sqlite3，保留XYZ/ring和原顺序，整个录包累积。用此前人工确认板面包围盒每轴扩0.12m配置XYZ裁剪，没有输入此前外参或孔中心。
- `evaluate.py`：按时间顺序汇总成功训练记录，运行原官方multi，然后用共同验证特征比较两版；额外比较官方自身第10组特征。
- `build/official_single`、`build/official_multi`：实际可执行程序。
- `generated/manifest.json`：上游源码哈希；官方原仓库保持未修改。

实际环境：系统OpenCV4.5.4、PCL1.12.1。第三方 `FAST-Calib-ROS2-reference` 虽已获取，但不是结果来源。

重要源码行为：`DataPreprocess`遇ring字段走mech；`multi_scene.cpp`只取最后3个block。成功训练记录按1、2、4、5、7写入，实际使用4、5、7，共12对；9/10没有进入记录文件。未修改为七组或五组联合，也未通过试遍组合挑选验证误差最小者。

## 7. 官方矩阵、比较与误差解释

```text
p_cam1_optical = T_official * p_at128p_lidar（齐次坐标）

T_official =
[-0.007036 -0.999363  0.034980  0.097702]
[ 0.034984 -0.035205 -0.998768  0.057922]
[ 0.999363 -0.005804  0.035209 -0.000684]
[ 0         0         0         1       ]
```

官方原输出只有六位小数。训练RMS日志0.0081m，不是验证精度。

|比较口径|本地矩阵|官方矩阵|
|---|---:|---:|
|相同本地特征，9/10组三维RMS|15.412mm|13.649mm|
|相同本地特征，9/10组投影RMS|6.057px|5.563px|
|相同本地特征，9组投影RMS|5.812px|4.689px|
|相同本地特征，10组投影RMS|6.293px|6.317px|
|官方提取特征，仅10组三维RMS|14.867mm|12.673mm|
|官方提取特征，仅10组投影RMS|5.202px|4.997px|

不同口径不要跨行直接比较。官方9组提取失败，所以不存在“9/10两组均由官方提取”的验证指标。共同特征比较不是独立测量真值验证，且训练组数、累积帧数、OpenCV版本等不同，不是最终优化器的纯消融实验。两版矩阵差约9.59mm平移、0.407°旋转，这也是结果差异而非真实误差。

孔中心残差同时包含雷达噪声、边缘混合回波、扫描稀疏、相机内参、PnP、板子制造和平整度、外参估计等影响。不能把13.65mm称为“外参平移精度13.65mm”。多点拟合可降低随机噪声，但不能保证系统误差消失。不能据此断言AT128P不支持毫米级估计或当前已到硬件上限。

相机光学坐标轴为右/下/前；目标frame建议名 `cam1_optical_frame`。若TF父是 `at128p_lidar`，子是 `cam1_optical_frame`，应使用 **T_lidar_from_camera逆矩阵位姿**，不能直接把上面t当作相机在雷达坐标中的位置。当前没有发布新TF。

官方结果目录：`/home/ybbb/codex_prj/calibration_data/cam1_at128p/session_02/official_fast_calib_results/`

- `官方流程对照报告.md`：更详细方法记录。
- `01`～`10`：`params.yaml`、`input.pcd`、`run.log`、`exit_code.txt`、`edges.pcd`、`plane.pcd`；成功组另有`matrix.txt`、`markers.png`、`circle_center_record.txt`。
- `multi/multi_calib_result.txt`：官方原始多姿态输出。
- `multi/extrinsic.yaml`、`multi/comparison.json`：矩阵、逆矩阵、分组和指标。
- `multi/run.log`、`multi/circle_center_record.txt`：实际多姿态输入与日志。
- `multi/validation_09.png`、`validation_10.png`：共同验证孔中心投影；绿十字为相机模型中心，紫圆为官方矩阵投影的雷达中心。

## 8. 复现命令与避免覆盖

先读脚本和报告，再决定是否需要重跑；所有结果已经在磁盘。Python使用 `/usr/bin/python3`。本地脚本使用较新用户site OpenCV ArUco API，**不要盲目给本地标定脚本设置PYTHONNOUSERSITE=1**；采集启动器自行设置该变量是其独立环境选择。

本地流程（会写既有结果目录，若做新实验应先改成新的结果目录或备份）：

```bash
cd /home/ybbb/codex_prj
source /opt/ros/humble/setup.bash
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 calibration_data/cam1_at128p/session02_calibrate.py audit
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 calibration_data/cam1_at128p/session02_calibrate.py extract
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 calibration_data/cam1_at128p/session02_calibrate.py solve
```

官方流程：

```bash
cd /home/ybbb/codex_prj
/usr/bin/python3 calibration_data/cam1_at128p/official_adapter/prepare_sources.py
/usr/bin/cmake -S calibration_data/cam1_at128p/official_adapter -B calibration_data/cam1_at128p/official_adapter/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=/usr/bin/g++ -DCMAKE_C_COMPILER=/usr/bin/gcc
/usr/bin/cmake --build calibration_data/cam1_at128p/official_adapter/build -j2
source /opt/ros/humble/setup.bash
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 calibration_data/cam1_at128p/official_adapter/run_dataset.py
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 calibration_data/cam1_at128p/official_adapter/evaluate.py
```

`run_dataset.py`跳过已有run.log，避免官方追加孔记录；若变更参数应创建新输出根目录，不能以为再次运行会重新提取。`evaluate.py`会重写multi比较文件和图。不要删除原记录来强制重跑，应保留基线。

## 9. 接手建议与待办

1. 先读本文、第5/7节指向的两份报告和两个外参文件，再看留出验证投影。
2. 当前没有生成整场景物体轮廓的独立精度验收。下一项合理工作是固定设备采新静态场景，检查墙边、桌边、板边等真实物体投影，而不只看用于模型拟合的孔中心。
3. 若继续优化，优先检查板平整度/实测孔距、孔边缘回波、官方失败场景3/6/8/9和本地异常场景6/8。不能只为降低验证数值调参数。
4. 若修改官方算法或联合超过三组，保存新目录并标注“官方代码改进版”，不要再称未修改官方基线。
5. 9/10已被用于多次方法比较，未来进一步以它们调参后，应补充新的独立验证集。
6. 用户未要求此阶段部署TF或推GitHub；需按新的明确请求执行。
7. 不知道2026-09-22设备是否仍开机、是否有人再次移动相机；部署或新采集前确认机械固定状态。若相对安装又变了，两套矩阵均需重新标定。

## 10. 新对话可直接引用的交接提示

> 请先完整阅读 `/home/ybbb/桌面/FASTCalib_cam1_AT128P_完整交接_20260922.md`。cam1(DB2189859)与AT128P的session_02十组已完成本地和官方核心离线标定，原始数据与结果均在磁盘。不要沿用scene_01旧安装外参，不要重新从零搭建，不要把残差当真值精度。先核对两份报告与外参方向，再按我接下来的请求继续。任何新实验保留原结果，不自动替换驱动或TF。
