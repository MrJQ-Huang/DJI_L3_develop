#!/usr/bin/env bash
set -euo pipefail
task_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export CUMM_CUDA_VERSION=''
export CUMM_DISABLE_JIT=1
export SPCONV_DISABLE_JIT=1
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=4
export PYTHONPATH="$task_root${PYTHONPATH:+:$PYTHONPATH}"
if [[ "${1:-}" == "gui" ]]; then
    shift
    exec "$task_root/data/xsim_pointpillars/environment/bin/python" -m calibration_system.xsim_pointpillars.gui "$@"
fi
exec "$task_root/data/xsim_pointpillars/environment/bin/python" -m calibration_system.xsim_pointpillars "$@"
