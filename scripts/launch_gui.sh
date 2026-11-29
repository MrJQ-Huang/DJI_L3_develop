#!/usr/bin/env bash
# Compatibility entry in this worktree; never launch through the original agps.
set -euo pipefail
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f /.dockerenv ]]; then
  [[ "${1:-}" != --desktop ]] || shift
  exec "$project_root/run.sh" gui "$@"
fi
exec bash "$project_root/scripts/start_perception.sh" gui "$@"
