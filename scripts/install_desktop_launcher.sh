#!/usr/bin/env bash
# Compatibility entry in this worktree; original workspace is untouched.
set -euo pipefail
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$project_root/scripts/install_perception_launcher.sh" "$@"
