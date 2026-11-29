#!/usr/bin/env bash
# Host-only lifecycle control; does not create/change any Docker container.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$root/scripts/perception/env.sh"
unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH LD_PRELOAD
cd "$root"
if [[ $# == 0 ]]; then set -- start; fi
exec "$PERCEPTION_PYTHON" "$root/scripts/perception/manage_worker.py" "$@"
