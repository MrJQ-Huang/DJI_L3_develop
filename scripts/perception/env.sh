#!/usr/bin/env bash
# Source this file before starting the application/worker.
_perception_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
# Lifecycle inspection/stop must remain available when a selected config or
# qualification has changed. Skip option values while finding the action;
# sourcing this file must not consume the launcher's positional arguments.
_perception_lifecycle_only() {
  while [[ $# -gt 0 ]]; do
    case "$1" in
      stop|status) return 0 ;;
      --runtime-dir|--config|--model|--device|--max-age-s|--calibration-session|--lidar-runtime-dir)
        [[ $# -ge 2 ]] || return 1
        shift 2
        ;;
      --*) shift ;;
      *) return 1 ;;
    esac
  done
  return 1
}
# Explicit caller settings take precedence. Only a qualified sidecar selects
# another isolated interpreter; the existing .venv and local.json stay intact.
if ! _perception_lifecycle_only "$@" &&
   [[ -z "${PERCEPTION_PYTHON:-}" && -z "${PERCEPTION_CONFIG:-}" &&
      -f "$_perception_root/data/perception/runtime/worker-selection.json" ]]; then
  _perception_selection="$(python3 "$_perception_root/scripts/perception/optimization.py" resolve --shell-paths)" || return $?
  mapfile -t _perception_selected_paths <<< "$_perception_selection"
  export PERCEPTION_PYTHON="${_perception_selected_paths[0]}"
  export PERCEPTION_CONFIG="${_perception_selected_paths[1]}"
  unset _perception_selection _perception_selected_paths
fi
unset -f _perception_lifecycle_only
if [[ -z "${PERCEPTION_PYTHON:-}" ]]; then
  if [[ -x "$_perception_root/.venv-perception/bin/python" ]]; then
    export PERCEPTION_PYTHON="$_perception_root/.venv-perception/bin/python"
  elif [[ -x "$_perception_root/data/perception/venv/bin/python" ]]; then
    export PERCEPTION_PYTHON="$_perception_root/data/perception/venv/bin/python"
  else
    export PERCEPTION_PYTHON="$_perception_root/.venv-perception/bin/python"
  fi
fi
export PERCEPTION_MODEL="${PERCEPTION_MODEL:-$_perception_root/data/perception/models/yolov8m.pt}"
export YOLO_CONFIG_DIR="${YOLO_CONFIG_DIR:-$_perception_root/data/perception/ultralytics}"
export MPLCONFIGDIR="${MPLCONFIGDIR:-$_perception_root/data/perception/matplotlib}"
export YOLO_OFFLINE=true
export YOLO_AUTOINSTALL=false
export YOLO_VERBOSE=false
export MPLBACKEND=Agg
export PYTHONNOUSERSITE=1
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-4}"
unset _perception_root
