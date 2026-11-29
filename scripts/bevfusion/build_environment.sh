#!/usr/bin/env bash
# No modifications to the GUI, YOLO venv, original BEV image, or its container.
set -euo pipefail
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$project_root"
build_name=agps-bevfusion-build
if docker inspect "$build_name" >/dev/null 2>&1; then
  echo 'BEVFusion构建容器已存在；请先检查并保留其产物，脚本不覆盖。' >&2
  exit 1
fi
python3 scripts/bevfusion/prepare_assets.py
docker build -t agps-bevfusion:base-20261110 -f deploy/bevfusion/Dockerfile deploy/bevfusion
docker run -d --name "$build_name" --runtime=nvidia --gpus all --cap-drop=ALL \
  --security-opt=no-new-privileges --shm-size=2g \
  -e NVIDIA_DRIVER_CAPABILITIES=compute,utility \
  -v "$project_root:/workspace:ro" \
  -v "$project_root/data/bevfusion:/workspace/data/bevfusion:rw" \
  -v /usr/local/cuda-13.2:/usr/local/cuda:ro \
  agps-bevfusion:base-20261110 sleep infinity
docker exec "$build_name" python -m pip install pyquaternion==0.9.9
docker exec "$build_name" bash -c \
  'cd /workspace/data/bevfusion/workspaces/mmdetection3d && FORCE_CUDA=1 MAX_JOBS=4 python projects/BEVFusion/setup.py build_ext --inplace'
python3 scripts/bevfusion/prepare_assets.py --seal
docker exec "$build_name" python -m pip check
docker exec "$build_name" python -m pip freeze > deploy/bevfusion/requirements.lock.txt
docker commit "$build_name" agps-bevfusion:runtime-20261110
echo '独立环境已构建；进行数值检查和录包验证后，再通过原上位机选择BEVFusion部署。'
