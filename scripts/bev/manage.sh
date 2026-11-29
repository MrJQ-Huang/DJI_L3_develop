#!/usr/bin/env bash
# GUI uses only file IPC. Only the host can create the isolated service container.
set -euo pipefail
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
unset PYTHONPATH PYTHONHOME LD_PRELOAD
exec python3 "$project_root/scripts/bev/manage.py" "${@:-status}"
