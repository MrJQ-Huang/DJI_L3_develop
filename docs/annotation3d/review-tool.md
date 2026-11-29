# 离线三维标注复核

使用 [naurril/SUSTechPOINTS](https://github.com/naurril/SUSTechPOINTS) 官方前端，固定提交
`50fa18871a6d46507ff9057175669235885f79f9`。完整源码与 GPL-3.0 LICENSE
保留在 `data/annotation3d/tools/SUSTechPOINTS`；启动时检查提交和跟踪文件未变。
部署清单见 `deploy/annotation3d/upstream.json`，本地 `/LICENSE` 可读许可证。

## 安装与启动

在仓库根目录运行：

```bash
bash scripts/annotation3d/review_tool.sh setup
bash scripts/annotation3d/review_tool.sh doctor
bash scripts/annotation3d/review_tool.sh self-test
```

脚本仅创建独立 `.venv-annotation3d`。服务端只用 Python 3.12 标准库，没有第三方
Python 运行依赖，不安装上游 `requirement.txt`，也不导入上游 Python ML/server 模块。
`deploy/annotation3d/requirements.lock.txt` 记录这个空依赖集。原上游启动路径会加载
TensorFlow 模型并提供直接保存、shell/crop 等接口，本部署不执行这些路径。

主控完成导出、确认 scene 根目录后，前台启动，例如：

```bash
bash scripts/annotation3d/review_tool.sh serve \
  --scene-root data/annotation3d/sessions/lab_cam1_at128_20261110_01/viewer/data \
  --output data/annotation3d/sessions/lab_cam1_at128_20261110_01/annotations/edited \
  --reviews-file data/annotation3d/sessions/lab_cam1_at128_20261110_01/reviews.json \
  --port 8765
```

打开 <http://127.0.0.1:8765/>，选择 scene/frame；也支持
`http://127.0.0.1:8765/?scene=walking_historical_adjustment&frame=<真实frameid>`。
Ctrl+C 停止。安装、自检不会启动服务。不同复核输出独占文件锁，禁止多个服务写同一输出
或 reviews.json。`--reviews-file` 不传时使用输出目录下的 `reviews.json`。

仅绑定 `127.0.0.1`，拒绝非 localhost Host、跨来源写请求，写入需页面 token。
页面资源、相机图片、帮助均来自本地；CSP 限制同来源连接，不上传录包。
不要配置公网反向代理或端口转发。浏览器内附带的 TFJS 强制 CPU 初始化；三维绘制使用
浏览器 WebGL。本服务不加载 Python GPU/检测模型，不控制设备，不重启原 GUI 或服务。
原 UI、YOLO 环境、BEV/标定/在线配置和录包均不改动。

可选的完整浏览器合成操作检查（仅使用已有 Chromium，不安装浏览器依赖）：

```bash
.venv-annotation3d/bin/python -I deploy/annotation3d/browser_smoke.py
```

该检查使用独立无头浏览器 profile 与软件 SwiftShader，临时 localhost 端口和合成 scene，
不会打开或操作现有浏览器/GUI。模拟显式按钮确认、保存变更后失效、再次确认、撤销；
结束时关闭临时服务、清理合成 scene/草稿且不保留有效确认，证据留在
`data/annotation3d/verification/browser-*/summary.json`、`page.html` 和日志。

真实帧只读截图可用独立环境内的可选 Playwright；版本固定在
`deploy/annotation3d/browser-requirements.lock.txt`。这些包仅用于截图自动化，不被
review_server 导入；直接使用已有 `/snap/bin/chromium`，不下载另一套浏览器。

## scene 导出约定

`--scene-root` 是多个独立 scene 的父目录。历史 adjustment、embargo、holdout 和
review-only 场景分别保留，不合并为新的独立测试集。

```text
viewer/data/
  walking_historical_adjustment/
    lidar/000001.pcd
    camera/CAM01/000001.png
    calib/camera/CAM01.json
    label/000001.json
  walking_historical_embargo/...
  walking_historical_holdout/...
  camera_absence_review_review_only/...
  trial_review_only/...
```

- 同帧点云、图片、标签 basename 完全相同，建议等宽零填充。scene 内点云扩展名一致，
  相机图片扩展名一致。每个声明的相机必须覆盖每个点云帧。
- 点云为地面调平后的 AT 原点米制坐标；PCD 使用标准 x/y/z 字段，可带 intensity。
  也支持小端 float32 Nx4 XYZI `.bin`，不能直接放 Nx5。
- `CAM01` 大小写需同时出现在 camera 目录和 calib 文件名，官方按名称关联。
  此部署的前视复核按钮接受 `CAM01` 或 `cam1`；当前仅一台真实相机，不复制六路。
- 输入 labels 是待复核候选。所有输入只读；编辑写入独立 `--output/<scene>/<frame>.json`，
  本任务即 `session/annotations/edited/<scene>/<frame>.json`。原始候选及其分数等来源信息
  仍保留在输入侧。未提供候选时 viewer 用空数组起稿，
  **不代表人工确认无目标**。

相机标定 JSON 为两个**平铺行优先**数组：

```json
{
  "extrinsic": [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1],
  "intrinsic": [1000,0,960, 0,1000,540, 0,0,1]
}
```

上例只说明结构，真实值必须使用该 scene 的几何。`extrinsic = geometry.camera_from_model`，
将**当前点云/框坐标**转换到相机光学坐标（x 右、y 下、z 前），不是其逆矩阵。
`intrinsic` 用原 K。投影为 `p_cam = E @ [x,y,z,1]`，随后
`[u,v,1] ~ K @ p_cam[:3]`，只显示正深度点。上游不应用镜头畸变：PNG 必须按同一 K
预先去畸变，不再添加 D，不额外缩放、裁剪或改变分辨率。包装服务拒绝非零畸变参数。
上游也支持平铺 3×4 intrinsic 和可选 4×4 rect；本任务用 E16/K9 即可，不需要 rect。

每帧 label 是 PSR 对象数组：

```json
[
  {
    "obj_id": "1",
    "obj_type": "Pedestrian",
    "psr": {
      "position": {"x": 5.0, "y": 0.0, "z": 0.9},
      "scale": {"x": 0.6, "y": 0.6, "z": 1.8},
      "rotation": {"x": 0.0, "y": 0.0, "z": 0.0}
    }
  }
]
```

position 是**几何中心**；输入七维框若为底面中心，先 `center_z = bottom_z + height/2`。
scale 是局部轴 dx/dy/dz（米），rotation 是弧度，本任务水平框用 x=y=0、z=yaw（绕 +Z）。
框与点云使用同一调平坐标系。类别显示 `Pedestrian` / `Car`，obj_id 必须是字符串，
同一 scene 内建议对象身份连续。服务保存仅保留 PSR、obj_type、obj_id 和可选 obj_attr；
候选携带的 human_verified/confidence/annotator 字段不能成为人工复核凭据。

## 编辑与显式人工确认

打开/切帧/普通保存只编辑草稿。底部工具栏 reviewer 默认 `agpc`、可修改。
人工检查 CAM01 前视人员/车是否穷尽，并核对位置、尺寸和朝向；不能判断就不要确认。
点击 **本帧已复核** 后仍需确认提示，工具先保存当前帧，再绑定实际标签文件字节的
SHA-256。空框也必须明确点击确认，才表示该 scope 内无人员/车。

修改标签并保存会删除该帧当前有效确认，旧版本标签放入 `.review-history`，操作写入
`events.jsonl`；再次人工检查后才能重新确认。未保存编辑时页面显示未确认。
撤销按钮显式删除当前确认。输入源文件变更也使确认失效，并拒绝在旧输出中重新确认，
须重新导出独立 scene/输出。

## 与主控 import/export 的记录接口

`--reviews-file` 可直接指向 `session/reviews.json`，采用约定 schema：

```json
{
  "schema": "agps-annotation3d-reviews-v1",
  "frames": {
    "walking_historical_adjustment/000001": {
      "review_status": "reviewed",
      "reviewer": "agpc",
      "reviewed_at": "2026-11-10T00:00:00Z",
      "label_sha256": "<实际编辑后label文件字节的64位SHA256>",
      "scope": "cam1_front_person_car",
      "exhaustive_within_scope": true
    }
  }
}
```

实际文件另含 repo 相对的 `output_root` / `scene_root`；output_root 为
`data/annotation3d/sessions/<session>/annotations/edited`。每项另含 scene/frame、
`label_path: <scene>/<frame>.json`（相对 output_root）、`source_files`（repo 相对 path+SHA256）、
`source_fingerprint`、`action: explicit_frame_review_button`、
`human_verified: true`、`full_scene_3d_verified: false`。
完整 schema 在 `deploy/annotation3d/reviews.schema.json`。
source_fingerprint 是 source_files 有序列表经 UTF-8、sort_keys、indent=2、末尾换行
JSON 序列化后的 SHA256，与服务 `encoded()` 相同。源文件内容仅在主动确认时做完整 hash，
浏览/轮询检查 stat 版本，避免反复读取整段原始点云。

导入方必须重新核对当前**编辑后输出**标签文件 SHA，而不是原始候选文件；验证
scene/frame、review_status、scope、exhaustive_within_scope、reviewer/time 和源 hash。
标签或源 hash 不一致即视为 unreviewed。离线外部改动可能尚未触发页面轮询，不能只信
ledger 的字符串状态。不存在记录也视为 unreviewed，普通保存绝不能补 reviewed。

空框确认只可作为 **cam1_front_person_car** 范围负例，不证明后方/遮挡区/其他类别不存在，
也不是全场景 3D GT。不得把该记录推广为已验证全场景 `gt_boxes_3d=[]`。

## 有界验证与维护

`self-test` 使用临时合成 PCD、CAM01 PNG、E/K 和 PSR，不读实际录包。
检查源文件不可变、显式确认、空框范围、hash 失效、跨来源拒绝、输出隔离和接口兼容性。
本次验证：13 项契约测试通过；完整 Chromium 软件渲染操作检查通过，TFJS backend=cpu、
源文件不变、结束时有效 reviews=0。已处理上游 TFJS 1.0 不提供 `tf.ready()` 的兼容性。
部署覆盖层仅位于 `deploy/annotation3d` 与 review_server；不修改下载的上游文件。
服务时关闭上游自动多帧预加载，场景列表只读标签而不复制所有点云。自动 ML、crop、
shell 接口禁用，手工编辑可用。更新固定版本须另行审查，启动不会自动 pull。

2026-11-10 实际导出后的服务已在 `127.0.0.1:8765` 启动。直接打开含人物的帧：
<http://127.0.0.1:8765/?scene=walking_historical_adjustment&frame=walking_cam1_AT128_000002>。
已将 653 帧初始化为 edited 草稿，JSON 内容与候选相同；编辑稿采用规范 JSON 序列化，
原始候选文件字节及 hash 保留不变。实际浏览器使用只允许 GET/HEAD 的独立上下文，
成功显示 134,514 点、2 个待复核框、1920×1200 CAM01 图像和复核按钮。
截图仅调整浏览器视角并关闭日志浮窗，不改变标签、不点击确认。
证据保存在 `data/annotation3d/verification/real-server-20261110/`：
`review-tool-real-frame.png`、`render.json`、`final-integrity.json`，运行 PID/命令在
`server.json`，服务日志为 `server.log`。检查结束 reviews 仍为空。
