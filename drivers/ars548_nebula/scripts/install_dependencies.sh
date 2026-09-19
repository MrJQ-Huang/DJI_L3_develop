#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
set -u

if ! command -v rosdep >/dev/null 2>&1; then
  echo "rosdep is required: sudo apt install python3-rosdep" >&2
  exit 1
fi

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update
rosdep install --from-paths "$workspace/src" --ignore-src --rosdistro humble -r -y

echo "ARS548 Nebula dependencies are installed."
