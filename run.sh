#!/usr/bin/env bash
set -euo pipefail
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PYTHONPATH="$project_root:/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
cd "$project_root"

detect_mvs_root() {
  if [[ -n "${MVS_ROOT:-}" ]]; then
    printf '%s\n' "$MVS_ROOT"
  elif [[ -d "$project_root/drivers/hikrobot_mvs/MVS" ]]; then
    printf '%s\n' "$project_root/drivers/hikrobot_mvs/MVS"
  elif [[ -d /opt/MVS ]]; then
    printf '%s\n' /opt/MVS
  else
    printf '%s\n' "$HOME/.local/opt/MVS-5.0.1"
  fi
}

export MVS_ROOT="$(detect_mvs_root)"
if [[ -d "$MVS_ROOT/lib/64" ]]; then
  _mvs_lib_dir="$MVS_ROOT/lib/64"
elif [[ -d "$MVS_ROOT/lib/aarch64" ]]; then
  _mvs_lib_dir="$MVS_ROOT/lib/aarch64"
else
  _mvs_lib_dir=""
fi
if [[ -n "$_mvs_lib_dir" ]]; then
  export MVCAM_SDK_PATH="$MVS_ROOT"
  export MVCAM_COMMON_RUNENV="$MVS_ROOT/lib"
  export MVCAM_SOFTWARE_LIBENV="$MVS_ROOT/lib"
  export MVCAM_GENICAM_CLPROTOCOL="$MVS_ROOT/lib/CLProtocol"
  export LD_LIBRARY_PATH="$_mvs_lib_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
unset _mvs_lib_dir

case "${1:-}" in
  probe|snapshot|capture)
    exec /usr/bin/python3 -m calibration_system.integrated_calibration.camera.hikrobot_capture "$@"
    ;;
  preview)
    shift
    exec /usr/bin/python3 -m calibration_system.integrated_calibration.camera.live_preview "$@"
    ;;
  gui)
    shift
    exec /usr/bin/python3 -m calibration_system.ui.main_window "$@"
    ;;
  stereo)
    shift
    exec /usr/bin/python3 -m calibration_system.integrated_calibration.camera.stereo_calibration "$@"
    ;;
  calibrate)
    shift
    exec /usr/bin/python3 -m calibration_system.integrated_calibration.camera.intrinsic_calibration "$@"
    ;;
  distance)
    shift
    exec /usr/bin/python3 -m calibration_system.integrated_calibration.camera.board_distance "$@"
    ;;
  mvs)
    shift
    mvs_root="$MVS_ROOT"
    if [[ -d "$mvs_root/lib/64" ]]; then
      mvs_library_dir="$mvs_root/lib/64"
    elif [[ -d "$mvs_root/lib/aarch64" ]]; then
      mvs_library_dir="$mvs_root/lib/aarch64"
    else
      echo "MVS library directory not found under $mvs_root" >&2
      exit 1
    fi
    export MVCAM_SDK_PATH="$mvs_root"
    export MVCAM_COMMON_RUNENV="$mvs_root/lib"
    export MVCAM_SOFTWARE_LIBENV="$mvs_root/lib"
    export MVCAM_GENICAM_CLPROTOCOL="$mvs_root/lib/CLProtocol"
    export LD_LIBRARY_PATH="$mvs_root/bin:$mvs_library_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export QT_QPA_PLATFORM_PLUGIN_PATH="$mvs_root/bin/QtPlugins/platforms"
    cd "$mvs_root/bin"
    exec ./MVS -platform xcb "$@"
    ;;
  *)
    echo "Usage: $0 {probe|snapshot|preview|gui|stereo|capture|calibrate|distance|mvs} [options]" >&2
    exit 2
    ;;
esac
