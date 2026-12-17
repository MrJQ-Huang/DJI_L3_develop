#!/usr/bin/env bash
# Launch X30 (.106) Onboard Air-Ground Joint Perception Master (X30 + AMOV Wi-Fi) + Local ROS 2 RViz2.
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

set +u
source /opt/ros/humble/setup.bash
set -u

export DISPLAY="${DISPLAY:-:0}"
if [[ -z "${XAUTHORITY:-}" && -r "/run/user/$(id -u)/gdm/Xauthority" ]]; then
  export XAUTHORITY="/run/user/$(id -u)/gdm/Xauthority"
fi
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"

chmod +x "$PROJECT_DIR/scripts/x30_joint_ros2_bridge.py"

# Ensure no stale local bridge or remote perception session holds AMOV's .capture.lock
pkill -f "[x]30_ros2_bridge.py" 2>/dev/null || true
pkill -f "[x]30_joint_ros2_bridge.py" 2>/dev/null || true
ssh -o ConnectTimeout=3 x30-perception "pkill -f '[x]30_joint_perception.py' 2>/dev/null || true; pkill -f '[x]30_onboard_perception.py' 2>/dev/null || true" || true

BRIDGE_PID=""
cleanup() {
  if [[ -n "$BRIDGE_PID" ]] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
    kill "$BRIDGE_PID" 2>/dev/null || true
    wait "$BRIDGE_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

echo "[start_joint_rviz2] Starting X30 (.106) Joint Air-Ground Master + ROS 2 Bridge ..."
/usr/bin/python3 "$PROJECT_DIR/scripts/x30_joint_ros2_bridge.py" "$@" &
BRIDGE_PID=$!

sleep 1.8
echo "[start_joint_rviz2] Opening RViz2 with $PROJECT_DIR/configs/x30_amov_joint.rviz ..."
rviz2 -d "$PROJECT_DIR/configs/x30_amov_joint.rviz"
