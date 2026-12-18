#!/usr/bin/env bash
# Launch X30 onboard pedestrian detection (running on X30 .106) + URDF RobotModel + ROS 2 RViz2 viewer.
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

chmod +x "$PROJECT_DIR/scripts/x30_ros2_bridge.py"

pkill -f "[x]30_ros2_bridge.py" 2>/dev/null || true
pkill -f "[x]30_joint_ros2_bridge.py" 2>/dev/null || true
pkill -f "[r]obot_state_publisher" 2>/dev/null || true
ssh -o ConnectTimeout=3 x30-perception "pkill -f '[x]30_joint_perception.py' 2>/dev/null || true; pkill -f '[x]30_onboard_perception.py' 2>/dev/null || true" || true

BRIDGE_PID=""
cleanup() {
  if [[ -n "$BRIDGE_PID" ]] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
    kill "$BRIDGE_PID" 2>/dev/null || true
    wait "$BRIDGE_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

echo "[start_x30_rviz2] Starting X30 Onboard Pedestrian Detection + URDF Model + ROS 2 Bridge ..."
/usr/bin/python3 "$PROJECT_DIR/scripts/x30_ros2_bridge.py" "$@" &
BRIDGE_PID=$!

sleep 1.5
echo "[start_x30_rviz2] Opening RViz2 with $PROJECT_DIR/configs/x30_lidar.rviz ..."
rviz2 -d "$PROJECT_DIR/configs/x30_lidar.rviz"
