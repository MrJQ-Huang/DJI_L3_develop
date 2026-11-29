#!/usr/bin/env bash
# Rebuild only this isolated runtime; do not change the original perception environment.
set -euo pipefail
task_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$task_root"
task_base="$task_root/data/xsim_pointpillars"
task_env="$task_base/environment"
task_torch_base="$task_root/data/perception/environments/trt-fp16/lib/python3.12/site-packages"
if [[ ! -d "$task_torch_base/torch" ]]; then
  echo 'Missing the validated local Thor PyTorch 2.10/cu130 environment.' >&2
  exit 2
fi
if [[ ! -x "$task_env/bin/python" ]]; then
  python3 -m venv "$task_env"
fi
export PATH="$task_env/bin:$PATH"
export CUMM_CUDA_VERSION=''
export CUMM_DISABLE_JIT=1
export SPCONV_DISABLE_JIT=1
export CUDA_HOME=/usr/local/cuda
export TORCH_CUDA_ARCH_LIST=11.0
export MAX_JOBS=3
export OPENBLAS_NUM_THREADS=1
python - "$task_env" "$task_torch_base" <<'PY'
from pathlib import Path
import sys
site=Path(sys.argv[1])/'lib/python3.12/site-packages'
(site/'torch_base_readonly.pth').write_text(sys.argv[2]+'\n')
PY
python -m pip install easydict==1.14 ninja==1.13.2 pccm==0.4.16 pybind11==3.1.0 \
  scikit-image==0.26.0 numba==0.68.1 pytest==9.2.0 wheel==0.48.0 plotly==7.2.0
mkdir -p "$task_base/dependencies" "$task_base/wheels"
if [[ ! -d "$task_base/dependencies/cumm/.git" ]]; then
  git clone --depth 1 --branch v0.4.11 https://github.com/FindDefinition/cumm.git "$task_base/dependencies/cumm"
fi
if [[ ! -d "$task_base/dependencies/spconv/.git" ]]; then
  git clone --depth 1 --branch v2.3.6 https://github.com/traveller59/spconv.git "$task_base/dependencies/spconv"
fi
[[ "$(git -C "$task_base/dependencies/cumm" rev-parse HEAD)" == 92a3dfa7e3ad4f0d185fbe14a38c79adfb63d313 ]]
[[ "$(git -C "$task_base/dependencies/spconv" rev-parse HEAD)" == 125a194d895b1bc3ad6ff907bc72641548397b32 ]]
python - "$task_base" <<'PY'
from pathlib import Path
import sys
p=Path(sys.argv[1])/'dependencies/cumm/include/tensorview/core/printf2.h'
text=p.read_text()
if '#include <cstdint>' not in text:
    p.write_text(text.replace('#pragma once','#pragma once\n#include <cstdint>',1))
PY
python -m pip wheel --no-deps --no-build-isolation "$task_base/dependencies/cumm" -w "$task_base/wheels"
python -m pip install --no-deps "$task_base"/wheels/cumm-0.4.11-*.whl
python -m pip wheel --no-deps --no-build-isolation "$task_base/dependencies/spconv" -w "$task_base/wheels"
python -m pip install --no-deps "$task_base"/wheels/spconv-2.3.6-*.whl
if [[ ! -d "$task_base/runtime/L4DR" ]]; then
  python scripts/xsim_pointpillars/prepare_runtime.py
fi
python scripts/xsim_pointpillars/build_ops.py build_ext --inplace
