#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$root"
unset PYTHONHOME PYTHONPATH LD_LIBRARY_PATH LD_PRELOAD
export PYTHONNOUSERSITE=1
[[ "$(uname -m)" == aarch64 ]] || { echo 'This lock targets Linux aarch64/Python 3.12.' >&2; exit 1; }
python3.12 -m venv "$root/.venv-perception"
python="$root/.venv-perception/bin/python"
export PIP_REQUIRE_VIRTUALENV=true
export PIP_CACHE_DIR="$root/data/perception/pip-cache"
mkdir -p "$root/data/perception/logs"
"$python" -m pip install --disable-pip-version-check --require-hashes -r requirements/perception-bootstrap.txt
"$python" -m pip install --require-hashes --report "$root/data/perception/logs/reinstall.json" -r requirements/perception-cu130.lock.txt
"$python" scripts/perception/check_environment.py
"$python" scripts/perception/download_assets.py
printf 'PERCEPTION_PYTHON=%s\nPERCEPTION_MODEL=%s\n' "$python" "$root/data/perception/models/yolov8m.pt"
