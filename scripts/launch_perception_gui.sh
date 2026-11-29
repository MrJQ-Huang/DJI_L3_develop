#!/usr/bin/env bash
set -euo pipefail
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
container_name="agps-perception-ui"
# Keep the optional service's exchange caller-owned under the existing workspace
# mount. This neither starts inference nor changes the original BEV runtime.
if ! mkdir -p "$project_root/data/bevfusion/runtime"; then
  echo 'BEVFusion 运行目录不可写；原系统继续启动，BEVFusion 暂不可用。' >&2
fi
if [[ -f /.dockerenv ]]; then
  cd "$project_root"
  exec ./run.sh gui "$@"
fi
# A separate GUI container preserves the installed calibration environment.
# Original data is mounted read-only; inference exchange belongs to this branch.
source_data="${AGPS_CALIBRATION_DATA:-/home/agpc/Desktop/agps-docker/workspace/data}"
source_data="$(realpath "$source_data")"
# Resolve the same profile/runtime as the host worker before touching Docker.
gui_paths="$(python3 - "$project_root" "$source_data" <<'PY_PATHS'
import json,os,sys
from pathlib import Path
root=Path(sys.argv[1]).resolve()
os.chdir(root)
runtime=Path(os.environ.get('PERCEPTION_RUNTIME',root/'data/perception/runtime')).expanduser().resolve()
if not runtime.is_relative_to(root):
    raise SystemExit('PERCEPTION_RUNTIME 必须位于当前工作区，以便 GUI 通过 /workspace 访问')
profile=Path(os.environ.get('PERCEPTION_CONFIG',root/'data/perception/local.json')).expanduser()
session_path=''
if profile.is_file():
    config=json.loads(profile.read_text())
    if not isinstance(config,dict):
        raise SystemExit('感知配置必须是 JSON 对象')
    if config.get('calibration_session'):
        session=Path(config['calibration_session']).expanduser().resolve()
        if not (session/'session.json').is_file():
            raise SystemExit('标定会话缺少 session.json: '+str(session))
        for host,container in ((root,Path('/workspace')),(Path(sys.argv[2]),Path('/calibration-data'))):
            if session.is_relative_to(host):
                session_path=str(container/session.relative_to(host))
                break
        if not session_path:
            raise SystemExit('标定会话不在 GUI 已配置挂载中: '+str(session))
elif os.environ.get('PERCEPTION_CONFIG'):
    raise SystemExit('感知配置不存在: '+str(profile))
print('/workspace/'+str(runtime.relative_to(root)))
print(session_path)
PY_PATHS
)"
mapfile -t gui_paths <<< "$gui_paths"
gui_runtime="${gui_paths[0]}"
session_path="${gui_paths[1]:-}"
authority="${XAUTHORITY:-$HOME/.Xauthority}"
sdk_path="$(readlink -f "$project_root/calibration_system/integrated_calibration/drivers/hesai_at128/SDK")"
[[ -d "$sdk_path" ]] || { echo '请先运行 scripts/prepare_hesai_sdk.sh 准备固定版本SDK。' >&2; exit 1; }
[[ -n "${DISPLAY:-}" && -r "$authority" ]] || { echo '请从桌面终端启动（需要DISPLAY/Xauthority）' >&2; exit 1; }
ssh_mount=()
if [[ -n "${AIR_GROUND_SSH_DIR:-}" ]]; then
  air_ground_ssh="$(realpath -e "$AIR_GROUND_SSH_DIR")"
  case "$air_ground_ssh" in
    "$project_root"|"$project_root"/*) echo '空地协同 SSH 目录必须在工作区外。' >&2; exit 1 ;;
  esac
  [[ -r "$air_ground_ssh/p450_thor_ed25519" && -r "$air_ground_ssh/known_hosts" ]] || {
    echo '空地协同 SSH 目录需要 p450_thor_ed25519 和 known_hosts。' >&2; exit 1;
  }
  ssh_mount=(--mount "type=bind,src=$air_ground_ssh,dst=/run/air-ground-ssh,readonly")
  export AIR_GROUND_SSH_KEY=/run/air-ground-ssh/p450_thor_ed25519
  export AIR_GROUND_KNOWN_HOSTS=/run/air-ground-ssh/known_hosts
fi
if docker inspect "$container_name" >/dev/null 2>&1; then
  mounted="$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/workspace"}}{{.Source}}{{end}}{{end}}' "$container_name")"
  [[ "$mounted" == "$project_root" ]] || { echo '已有感知容器对应其他代码目录，请使用其启动脚本或先手动移除已停止的容器。' >&2; exit 1; }
  if ((${#ssh_mount[@]})); then
    mounted_ssh="$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/run/air-ground-ssh"}}{{.Source}}:{{.RW}}{{end}}{{end}}' "$container_name")"
    [[ "$mounted_ssh" == "$air_ground_ssh:false" ]] || {
      echo '现有 GUI 容器缺少指定的只读空地 SSH 挂载。可从宿主机运行 ./run.sh gui。' >&2; exit 1;
    }
  fi
  if [[ "$(docker inspect -f '{{.State.Running}}' "$container_name")" != true ]]; then
    docker start "$container_name" >/dev/null
  fi
else
  docker run -d --name "$container_name" --network host --ipc host \
    --runtime nvidia -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e MVS_ROOT=/opt/MVS -e QT_X11_NO_MITSHM=1 "${ssh_mount[@]}" \
    -v "$project_root:/workspace" -v "$source_data:/calibration-data:ro" \
    -v /opt/MVS:/opt/MVS:ro -v "$sdk_path:$sdk_path:ro" -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
    -v /run/udev:/run/udev:ro agps:ros2-humble-ubuntu22.04 sleep infinity >/dev/null
fi
# Verify fonts and vendor lazy-loaded conversion libraries in this container.
if ! bash "$project_root/scripts/perception/prepare_gui.sh" --check --container "$container_name" > /dev/null; then
  bash "$project_root/scripts/perception/prepare_gui.sh" --install --container "$container_name"
fi
explicit_session=false
for argument in "$@"; do
  case "$argument" in --integrated-session|--integrated-session=*) explicit_session=true;; esac
done
if [[ "$explicit_session" == false && -n "$session_path" ]]; then
  set -- --integrated-session "$session_path" "$@"
fi
docker cp "$authority" "$container_name:/tmp/agps-perception.xauthority"
docker exec "$container_name" chown "$(id -u):$(id -g)" /tmp/agps-perception.xauthority
docker exec "$container_name" chmod 600 /tmp/agps-perception.xauthority
export PERCEPTION_GUI_RUNTIME="$gui_runtime"
exec bash "$project_root/scripts/perception/exec_gui_user.sh" \
  bash -c 'source /opt/ros/humble/setup.bash && exec ./run.sh gui "$@"' _ "$@"
