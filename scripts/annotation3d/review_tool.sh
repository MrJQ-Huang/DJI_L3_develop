#!/usr/bin/env bash
# Only the independent annotation environment; no service/container/device calls.
set -euo pipefail
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
tool="$project_root/data/annotation3d/tools/SUSTechPOINTS"
annotation_python="$project_root/.venv-annotation3d/bin/python"
commit=50fa18871a6d46507ff9057175669235885f79f9
unset PYTHONPATH PYTHONHOME LD_PRELOAD
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 CUDA_VISIBLE_DEVICES=''
if [[ "${1:-help}" == setup ]]; then
  if [[ ! -d "$tool/.git" ]]; then
    [[ ! -e "$tool" ]] || { echo 'Refuse to replace an existing non-git tool directory.' >&2; exit 1; }
    git clone --no-checkout https://github.com/naurril/SUSTechPOINTS.git "$tool"
    git -C "$tool" checkout --detach "$commit"
  else
    [[ "$(git -C "$tool" rev-parse HEAD)" == "$commit" ]] || { echo 'Tool commit differs; preserve it and inspect manually.' >&2; exit 1; }
    git -C "$tool" diff --quiet HEAD --
  fi
  if [[ ! -e "$project_root/.venv-annotation3d" ]]; then
    python3 -m venv "$project_root/.venv-annotation3d"
  fi
  "$annotation_python" -I -c 'import sys; assert sys.prefix != sys.base_prefix; print(sys.executable)'
  exec "$annotation_python" -I "$project_root/scripts/annotation3d/review_server.py" doctor
fi
[[ -x "$annotation_python" ]] || { echo 'Run: bash scripts/annotation3d/review_tool.sh setup' >&2; exit 1; }
if [[ "${1:-help}" == self-test ]]; then
  exec "$annotation_python" -I "$project_root/deploy/annotation3d/test_review_server.py"
fi
if [[ "${1:-help}" == help ]]; then
  exec "$annotation_python" -I "$project_root/scripts/annotation3d/review_server.py" --help
fi
exec "$annotation_python" -I "$project_root/scripts/annotation3d/review_server.py" "$@"
