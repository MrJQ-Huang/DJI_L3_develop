#!/usr/bin/env bash
# Launch the unified DJI M400 + Zenmuse L3 Ground Control Console.
# Automatically ensures local userspace tailscaled is running if installed.
set -euo pipefail
umask 077

repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)

if [[ -x "$repo_dir/scripts/ensure_local_tailscale.sh" ]]; then
    "$repo_dir/scripts/ensure_local_tailscale.sh" >/dev/null 2>&1 || true
fi

py="$repo_dir/.venv/bin/python"
if [[ ! -x "$py" ]]; then
    py="python3"
fi

exec "$py" "$repo_dir/pc_viewer/l3_console.py" "$@"
