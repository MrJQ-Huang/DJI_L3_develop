#!/usr/bin/env bash
# Install annotation-only CPU dependencies; never modify YOLO, ROS or BEV environments.
set -euo pipefail
annotation_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
annotation_env="$annotation_root/.venv-annotation3d"
unset PYTHONPATH PYTHONHOME LD_PRELOAD
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 CUDA_VISIBLE_DEVICES=''
if [[ ! -e "$annotation_env" ]]; then
  python3 -m venv "$annotation_env"
fi
"$annotation_env/bin/python" -I -c 'import sys; assert sys.prefix != sys.base_prefix'
"$annotation_env/bin/python" -I -m pip install --disable-pip-version-check --only-binary=:all: \
  -r "$annotation_root/deploy/annotation3d/requirements-cpu.lock.txt"
"$annotation_env/bin/python" -I -c 'import numpy,scipy,cv2; print("Annotation CPU:",numpy.__version__,scipy.__version__,cv2.__version__)'
