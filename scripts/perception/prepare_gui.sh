#!/usr/bin/env bash
# Host entry point; never launches the GUI or creates/reconfigures its container.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
unset PYTHONPATH PYTHONHOME
exec python3 "$root/scripts/perception/gui_deployment.py" "$@"
