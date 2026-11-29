#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$root/scripts/perception/env.sh"
[[ -x "$PERCEPTION_PYTHON" ]] || { echo "Missing venv: run scripts/perception/install.sh" >&2; exit 1; }
# The CLI resolves --model/config before the environment default. Let the
# backend validate that selected local weight, including explicit nano rollback.
# Do not inherit a ROS Python path into this independent worker process.
unset PYTHONHOME PYTHONPATH LD_LIBRARY_PATH LD_PRELOAD
cd "$root"
exec "$PERCEPTION_PYTHON" -m calibration_system.perception.cli "$@"
