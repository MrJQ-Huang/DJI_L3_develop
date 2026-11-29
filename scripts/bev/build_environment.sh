#!/usr/bin/env bash
# Build an independent environment. Never writes to the YOLO venv or GUI image.
set -euo pipefail
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$project_root"
build_name=agps-bev-build
base_image=agps-bev-lcl:base-20261105
runtime_image=agps-bev-lcl:runtime-20261105
mkdir -p data/bev/verification data/bev/artifacts/wheels
if docker inspect "$build_name" >/dev/null 2>&1; then
  echo '已有 BEV 构建容器；请先检查并保留其产物，脚本不会覆盖它。' >&2
  exit 1
fi
[[ -f data/bev/workspaces/20261105/bev_vehicle_bundle/manifest.json ]] || {
  echo '请先从原始 ZIP 准备 dated bundle/working copy。' >&2; exit 1;
}
[[ -d /usr/local/cuda-13.2 ]] || { echo '本配方要求已验证的 CUDA 13.2 工具链。' >&2; exit 1; }
docker build --build-arg "BEV_UID=$(id -u)" --build-arg "BEV_GID=$(id -g)" \
  -t "$base_image" -f deploy/bev_lcl/container/Dockerfile deploy/bev_lcl/container
docker run -d --name "$build_name" --runtime=nvidia --gpus all --cap-drop=ALL \
  --security-opt=no-new-privileges --shm-size=2g \
  -e NVIDIA_DRIVER_CAPABILITIES=compute,utility \
  -v "$project_root:/workspace" -v /usr/local/cuda-13.2:/usr/local/cuda:ro \
  "$base_image" sleep infinity
# Official wheel cache is read only as installation input: site-packages are
# newly installed in /opt/bev, with no inherited venv or system-site-packages.
docker exec "$build_name" python -m pip install --no-index \
  --find-links=/workspace/data/perception/wheels torch==2.10.0+cu130 torchvision==0.25.0+cu130
if [[ ! -f data/bev/artifacts/wheels/mmcv-2.0.1-cp312-cp312-linux_aarch64.whl ]]; then
  [[ -d data/bev/artifacts/mmcv-2.0.1 ]] || \
    git clone --depth 1 --branch v2.0.1 https://github.com/open-mmlab/mmcv.git data/bev/artifacts/mmcv-2.0.1
  python3 deploy/bev_lcl/patch_mmcv.py data/bev/artifacts/mmcv-2.0.1 \
    --output data/bev/verification/mmcv-build-patch.json
  docker exec "$build_name" python -m pip install setuptools==75.8.2 wheel ninja psutil numpy==1.26.4
  docker exec "$build_name" bash -c 'cd /workspace/data/bev/artifacts/mmcv-2.0.1 && FORCE_CUDA=1 MMCV_WITH_OPS=1 MAX_JOBS=4 python -m pip wheel --no-deps --no-build-isolation . -w /workspace/data/bev/artifacts/wheels'
  # Wheels embed build timestamps. A rebuilt binary needs its own audited hash;
  # do not silently replace the frozen native wheel identity in the lock file.
  echo '新算子已构建。请核对 wheel 哈希与 requirements.lock.txt，记录新构建版本后再次运行。' >&2
  exit 2
fi
docker exec "$build_name" python -m pip install -r /workspace/deploy/bev_lcl/requirements.lock.txt
docker exec "$build_name" python -m pip check
python3 deploy/bev_lcl/patch_runtime.py
docker exec "$build_name" python scripts/bev/verify_deployment.py \
  --bundle /workspace/data/bev/workspaces/20261105/bev_vehicle_bundle \
  --output /workspace/data/bev/verification/thor-rebuild-fp32.json
docker commit "$build_name" "$runtime_image"
echo 'BEV 环境及固定样本回归完成；使用 bash scripts/bev/manage.sh up 启动待命服务。'
