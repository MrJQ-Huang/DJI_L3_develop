#!/usr/bin/env bash
set -euo pipefail
annotation_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
annotation_python="$annotation_root/.venv-annotation3d/bin/python"
unset PYTHONPATH PYTHONHOME LD_PRELOAD
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 CUDA_VISIBLE_DEVICES=''
[[ -x "$annotation_python" ]] || { echo 'Run bash scripts/annotation3d/setup_cpu.sh first.' >&2; exit 1; }
cd "$annotation_root"
exec "$annotation_python" -I "$annotation_root/scripts/annotation3d/dataset.py" "$@"
