#!/usr/bin/env bash
set -euo pipefail
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
case "${1:-gui}" in
  install)
    exec bash scripts/perception/install.sh
    ;;
  status)
    bash scripts/bev/manage.sh status || true
    if [[ -f scripts/bevfusion/manage.sh ]]; then
      bash scripts/bevfusion/manage.sh status || true
    fi
    bash scripts/perception/start.sh status || true
    bash scripts/perception/lidar.sh status --lidar AT128
    bash scripts/perception/lidar.sh status --lidar QT128
    ;;
  stop)
    bash scripts/bev/manage.sh down || true
    if [[ -f scripts/bevfusion/manage.sh ]]; then
      bash scripts/bevfusion/manage.sh down || true
    fi
    bash scripts/perception/lidar.sh stop --lidar AT128
    bash scripts/perception/lidar.sh stop --lidar QT128
    bash scripts/perception/start.sh stop
    ;;
  gui)
    shift || true
    if [[ "${1:-}" == --desktop ]]; then
      shift
      log_dir="$project_root/data/perception/logs"
      mkdir -p "$log_dir"
      exec >>"$log_dir/desktop.log" 2>&1
      printf '\n[%s] 主系统桌面入口: %s\n' "$(date -Is)" "$project_root"
    fi
    source scripts/perception/env.sh
    if [[ ! -x "$PERCEPTION_PYTHON" ]]; then
      echo '请先执行 bash scripts/start_perception.sh install' >&2
      exit 1
    fi
    profile="${PERCEPTION_CONFIG:-$project_root/data/perception/local.json}"
    if [[ -n "${PERCEPTION_CONFIG:-}" && ! -f "$profile" ]]; then
      echo "感知配置不存在: $profile" >&2
      exit 1
    fi
    # Both processes use the same host runtime, translated to /workspace for GUI.
    PERCEPTION_RUNTIME="$(python3 - "$project_root" "${PERCEPTION_RUNTIME:-$project_root/data/perception/runtime}" <<'PY_RUNTIME'
import sys
from pathlib import Path
root=Path(sys.argv[1]).resolve()
runtime=Path(sys.argv[2]).expanduser().resolve()
if not runtime.is_relative_to(root):
    raise SystemExit('PERCEPTION_RUNTIME 必须位于当前工作区，以便 GUI 通过 /workspace 访问')
print(runtime)
PY_RUNTIME
)"
    export PERCEPTION_RUNTIME
    if [[ -f "$profile" ]]; then
      bash scripts/perception/start.sh start --config "$profile"
    else
      bash scripts/perception/start.sh start
    fi
    # BEV remains idle until selected in the original GUI. Its optional failure
    # must never prevent the existing camera, calibration or YOLO system opening.
    bash scripts/bev/manage.sh up || echo 'BEV 环境尚未就绪；原系统继续启动。' >&2
    if [[ -f scripts/bevfusion/manage.sh ]]; then
      bash scripts/bevfusion/manage.sh up || echo 'BEVFusion 环境尚未就绪；原系统继续启动。' >&2
    fi
    exec bash scripts/launch_perception_gui.sh "$@"
    ;;
  *)
    echo '用法: bash scripts/start_perception.sh {install|gui|status|stop}' >&2
    exit 2
    ;;
esac
