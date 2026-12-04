# Thor 空地协同联合感知一键启动

Thor 实机 `agpc@192.168.5.9`，项目位于 `/home/agpc/AirGround-JQ`，分支 `air-ground-JQ`。

## 1. 一键启动（粘贴到 Thor 桌面终端执行）

下面整段可直接粘贴到 **Thor 桌面终端**一次性执行（自动完成环境检查、车端模型软链自愈、AT128 点云采集桥接复用/启动，并直接打开「空地协同」界面；**默认仅开启车端点云流**，其余检测与无人机连接均由界面按钮手动控制）：

```bash
bash <<'THOR_START'
set -euo pipefail
cd "$HOME/AirGround-JQ"
cache="$HOME/.cache/air-ground-jq"
mkdir -p "$cache/runtime"

session="$HOME/Desktop/agps-docker/workspace/data/calibration_integrated/sessions/rig10_dual_lidar_20261029_094139_071969"
v1_root="$HOME/Desktop/agps-perception-v1"

# 1) 自愈挂载车端模型与推理环境（位于 gitignore 忽略目录内，不污染仓库）
if [[ -d "$v1_root/data/xsim_pointpillars" ]]; then
    ln -sfn "$v1_root/data/xsim_pointpillars" "$PWD/data/xsim_pointpillars"
fi
if [[ -d "$v1_root/.venv-perception" ]]; then
    mkdir -p "$PWD/data/perception"
    ln -sfn "$v1_root/.venv-perception" "$PWD/data/perception/venv"
    for sub in models ultralytics matplotlib wheels; do
        if [[ -e "$v1_root/data/perception/$sub" ]]; then
            ln -sfn "$v1_root/data/perception/$sub" "$PWD/data/perception/$sub"
        fi
    done
    cat > "$PWD/data/perception/local.json" <<JSON
{
  "fusion_enabled": true,
  "calibration_session": "$session",
  "lidar_runtime_dir": "$cache/runtime/clouds",
  "classes": [0, 1, 2, 3, 5, 7],
  "conf": 0.3,
  "model": "$PWD/data/perception/models/yolov8m.pt",
  "imgsz": 960,
  "half": true
}
JSON
fi

# 2) 配置海康 MVS SDK 动态库路径（仅挂载 lib/aarch64，避免与系统 PyQt5 冲突）
export PERCEPTION_RUNTIME="$cache/runtime" MVS_ROOT=/opt/MVS
if [[ -d "$MVS_ROOT/lib/aarch64" ]]; then
    export MVCAM_SDK_PATH="$MVS_ROOT"
    export MVCAM_COMMON_RUNENV="$MVS_ROOT/lib"
    export MVCAM_SOFTWARE_LIBENV="$MVS_ROOT/lib"
    export MVCAM_GENICAM_CLPROTOCOL="$MVS_ROOT/lib/CLProtocol"
    export LD_LIBRARY_PATH="$MVS_ROOT/lib/aarch64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export DISPLAY="${DISPLAY:-:1}"
export XAUTHORITY="${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
export QT_QPA_PLATFORM=xcb

# 3) 若联合感知窗口已在运行，直接提示切回现有窗口
for pid in $(pgrep -f '^/usr/bin/python3 (.*air-ground-jq/launch-(joint-desktop|live)\.py|-m calibration_system\.ui\.main_window)([[:space:]]|$)' || true); do
    if [[ "$(readlink "/proc/$pid/cwd" 2>/dev/null || true)" == "$PWD" ]]; then
        printf '%s\n' "联合感知界面已在运行 (PID=$pid)，请直接切到现有窗口；如需重启可执行下方“一键重启界面”命令。"
        exit 0
    fi
done

# 4) 确保车端 AT128 点云桥接在线（复用已有采集，绝不重复抢占 UDP 2369）
if ! bash scripts/perception/lidar.sh status --lidar AT128 |
        python3 -c 'import json,sys; raise SystemExit(not json.load(sys.stdin)["running"])'; then
    if [[ -n "$(ss -H -lun 'sport = :2369')" ]]; then
        printf '%s\n' 'AT128 端口已被现有采集占用，请确认它发布在同一个 runtime。' >&2
    else
        if [[ "$(docker inspect -f '{{.State.Running}}' agps)" != true ]]; then
            docker start agps >/dev/null
        fi
        bash scripts/perception/lidar.sh start --lidar AT128 --container agps \
            --session "$session" --start-driver
    fi
fi

# 5) 预置飞机双链路（192.168.5.71 Wi-Fi / 192.168.1.11 直连网口）主机指纹与免密密钥
mkdir -p -m 700 "$HOME/.ssh/air-ground-jq"
known_hosts="$HOME/.ssh/air-ground-jq/uav_known_hosts"
touch "$known_hosts" && chmod 600 "$known_hosts"
uav_pin='ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIKfI7CQTX+rkn9wqBwm3+u026ZJcV5TeYxh5lPeWS68l'
for host_ip in 192.168.5.71 192.168.1.11; do
    if ! grep -qF "$host_ip $uav_pin" "$known_hosts" 2>/dev/null; then
        printf '%s %s\n' "$host_ip" "$uav_pin" >> "$known_hosts"
    fi
done
export AIR_GROUND_KNOWN_HOSTS="$known_hosts"

# 6) 生成/更新桌面启动器（默认仅开启车端点云，其余功能由 UI 手动交互开启）
cat > "$cache/launch-joint-desktop.py" <<'LAUNCHER'
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from PyQt5.QtCore import QTimer
from calibration_system.air_ground.object_fusion import CO_OBSERVED, UAV_BLIND_SPOT, VEHICLE_ONLY
from calibration_system.ui import main_window


def _preferred_uav_ip():
    env_ip = os.environ.get('AIR_GROUND_UAV_HOST', '').strip()
    if env_ip:
        return env_ip
    for candidate in ('192.168.1.11', '192.168.5.71'):
        res = subprocess.run(['ping', '-c', '1', '-W', '1', candidate],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if res.returncode == 0:
            return candidate
    return '192.168.5.71'


class ThorDesktop(main_window.JointCalibrationWindow):
    def __init__(self, args):
        super().__init__(args)
        self._report_timer = QTimer(self)
        self._report_timer.setInterval(1000)
        self._report_timer.timeout.connect(self._report)
        QTimer.singleShot(0, self._open_air_ground)

    def _open_air_ground(self):
        self.show_page(main_window.PAGE_AIR_GROUND)
        self.raise_()
        self.activateWindow()
        self.air_ground_page.host.setText(_preferred_uav_ip())
        self._report_timer.start()

    def _report(self):
        s = self.air_ground_page.runtime.latest.read()
        uav, car = s.uav, s.vehicle
        xsim_on, xsim_note = self.air_ground_page.xsim_service.status_summary()
        role_counts = {
            'CAR': sum(1 for t in s.targets if t.role == VEHICLE_ONLY),
            'UAV': sum(1 for t in s.targets if t.role == UAV_BLIND_SPOT),
            'CAR+UAV': sum(1 for t in s.targets if t.role == CO_OBSERVED),
        }
        status = Path.home() / '.cache/air-ground-jq/desktop-status.json'
        output = dict(
            pid=os.getpid(), time=time.monotonic(), visible=self.isVisible(),
            page=self.pages.currentIndex(),
            vehicle_cloud_enabled=s.vehicle_cloud_enabled,
            vehicle=list(car.available),
            vehicle_points=len(car.points) if car.points is not None else 0,
            xsim_running=xsim_on, xsim_status=xsim_note,
            uav=uav.state, message=uav.message,
            uav_points=len(uav.cloud.value) if uav.cloud is not None else 0,
            rgb_shape=list(uav.rgb.value.shape) if uav.rgb else None,
            lio=bool(uav.cloud and (uav.cloud.metadata.get('odom') or {}).get('valid')),
            registration=s.registration_state, diagnostic=s.diagnostic,
            residual_m=s.alignment.residual_m if s.alignment else None,
            align_progress=dict(step=s.progress.step_index, percent=s.progress.percent, title=s.progress.title),
            models={k: (uav.statuses or {}).get(k, {}).get('state') for k in ('rgb', 'lidar')},
            targets_total=len(s.targets),
            targets_by_role=role_counts,
        )
        temp = status.with_suffix('.tmp')
        temp.write_text(json.dumps(output, ensure_ascii=False))
        temp.replace(status)


main_window.JointCalibrationWindow = ThorDesktop
sys.exit(main_window.main())
LAUNCHER

export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
key="${AIR_GROUND_SSH_KEY:-$HOME/.ssh/p450_thor_ed25519}"
if [[ -r "$key" && "$key" != *.pub ]]; then
    export AIR_GROUND_SSH_KEY="$key"
    exec /usr/bin/python3 "$cache/launch-joint-desktop.py" --integrated-session "$session"
fi

pub_key="$HOME/.ssh/air-ground-jq/uav.pub"
for socket in "${SSH_AUTH_SOCK:-}" "$cache"/p450-agent*.sock; do
    if [[ -S "$socket" ]] && SSH_AUTH_SOCK="$socket" ssh-add -T "$pub_key" >/dev/null 2>&1; then
        export SSH_AUTH_SOCK="$socket"
        export AIR_GROUND_SSH_KEY="$pub_key"
        exec /usr/bin/python3 "$cache/launch-joint-desktop.py" --integrated-session "$session"
    fi
done

printf '%s\n' '未检测到飞机免密私钥，先打开联合界面与车端 AT128 点云（可在界面内手动选密钥）。'
exec /usr/bin/python3 "$cache/launch-joint-desktop.py" --integrated-session "$session"
THOR_START
```

---

## 2. 界面操作说明（全 UI 交互控制）

进入「空地协同」页面后，**默认仅开启车端 AT128 点云流**，其余模块均按需手动开启：

1. **车端点云流实时开关**：
   - 3D 视口上方 **`车端点云`** 勾选框与底部「设备」页 **`车端点云流: 开启/已关`** 按钮同步联动，可随时实时暂停/恢复车端点云接入与显示。
2. **车端目标检测（手动启停）**：
   - **`启动车端3D检测`**：启动后台 `XSIM PointPillars (FP16)` 实时 3D 点云检测（右侧 `范围` 可调前向检测距离，室内默认 `14 m`，室外可调至 `75 m`；`车阈值` 默认 `0.35`；下方可按 `行人 / 车辆 / 骑行者` 筛选）。
   - **`开启车端相机` / `启动车端YOLO`**：打开当前所选海康环视相机（右上角可切换 `cam1`–`cam10`）并启动 `YOLOv8m + AT128 测距` 视觉-激光融合检测。
3. **无人机连接与机载感知（手动启停）**：
   - 点击 **`切WiFi/直连`** 可在 `192.168.5.71`（Wi-Fi 链路）与 `192.168.1.11`（无线接收网口装到 Thor 后的直连地址）间一键切换；启动时也会自动探测在线地址预填。
   - 点击 **`连接飞机`** 建立机载数据流并自动全局配准建图（3D 视口底部与状态栏实时展示 **`步骤 1/6 → 6/6`** 可视化对齐进度条、帧数与耗时，锁定 2.4 秒后浮层自动淡出）；连接后点击 **`启动机载感知`** 开启机载 `YOLO11s + CenterPoint/PointPillars` 双模型。
4. **融合点云目标颜色、标注与协同增强说明**：
   - **`[CAR]` 车端识别目标（亮蓝 `#2ea8ff`）**
   - **`[UAV]` 无人机识别目标（亮橙 `#ff922b`）**
   - **`[CAR+UAV]` 双端共视融合目标（亮绿 `#2ee59d`）**
   - 内置**双层互证唤醒 + 2D 视觉视锥救援 + VRU 跨类消歧 + 多帧率共视抗闪烁保持**，在抑制单帧室内杂波误报的同时提升弱目标与遮挡目标召回率。
   - 视口上方可单独勾选显隐 **`CAR(蓝)` / `UAV(橙)` / `共视(绿)`**，勾选 **`共视双框`** 时会在绿色融合框旁同时绘制蓝色 CAR 原始虚线框与橙色 UAV 原始虚线框以便对比重合度。

---

## 3. 常用状态检查与重启命令

```bash
# 查看当前界面与传感器状态快照
cat "$HOME/.cache/air-ground-jq/desktop-status.json"; echo

# 检查 AT128 采集状态与飞机连通性
cd "$HOME/AirGround-JQ"
PERCEPTION_RUNTIME="$HOME/.cache/air-ground-jq/runtime" bash scripts/perception/lidar.sh status --lidar AT128
nc -zvw2 192.168.5.71 22 || nc -zvw2 192.168.1.11 22

# 关闭当前联合感知界面窗口（保留后台 AT128 桥接供下次秒开）
pkill -f 'air-ground-jq/launch-joint-desktop\.py' || true
```
