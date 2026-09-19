#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
setup="$workspace/install/setup.bash"
params="$workspace/src/nebula_bev_tools/config/corner_reflector.yaml"

if [[ ! -f "$setup" ]]; then
  echo "Workspace is not built. Run: $workspace/scripts/build.sh" >&2
  exit 1
fi

"$workspace/scripts/check_network.sh"

set +u
source /opt/ros/humble/setup.bash
source "$setup"
set -u

cleanup() {
  [[ -n "${driver_pid:-}" ]] && kill "$driver_pid" 2>/dev/null || true
  [[ -n "${detector_pid:-}" ]] && kill "$detector_pid" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

ros2 launch nebula_continental continental_launch_all_hw.xml \
  sensor_model:=ARS548 launch_hw:=true &
driver_pid=$!

sleep 2
ros2 run nebula_bev_tools corner_reflector_node --ros-args \
  --params-file "$params" &
detector_pid=$!

echo "ARS548 driver PID: $driver_pid"
echo "Corner-reflector detector PID: $detector_pid"
echo "Press Ctrl+C to stop both processes."

wait -n "$driver_pid" "$detector_pid"
