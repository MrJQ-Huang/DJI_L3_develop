#!/usr/bin/env bash
# Explicit experiment interpreter only. This wrapper never creates/installs a venv.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
: "${PERCEPTION_TRT_PYTHON:?Set PERCEPTION_TRT_PYTHON to the isolated experiment venv python}"
exec "$PERCEPTION_TRT_PYTHON" "$script_dir/tensorrt_experiment.py" "$@"
