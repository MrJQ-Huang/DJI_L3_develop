#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
setup="$workspace/install/setup.bash"
params="$workspace/src/nebula_bev_tools/config/corner_reflector.yaml"
saved_params="$workspace/config/corner_reflector.local.yaml"
detector_args=(--ros-args --params-file "$params")
if [[ -f "$saved_params" ]]; then
  detector_args+=(--params-file "$saved_params")
  echo "Loading saved corner-reflector filters: $saved_params"
fi
sensor_ip="${ARS548_SENSOR_IP:-10.13.1.113}"
host_ip="${ARS548_HOST_IP:-}"
driver_binary="$workspace/install/nebula_continental/lib/nebula_continental/continental_ars548_ros_wrapper_node"
lock_path="${XDG_RUNTIME_DIR:-/tmp}/air_ground_perception_ars548.lock"

exec 9>"$lock_path"
if ! flock -n 9; then
  echo "ARS548 stack is already running (lock: $lock_path)." >&2
  exit 2
fi

if [[ ! -f "$setup" ]]; then
  echo "Workspace is not built. Run: $workspace/scripts/build.sh" >&2
  exit 1
fi

existing_driver_pids="$(pgrep -f -- "$driver_binary" || true)"
if [[ -n "$existing_driver_pids" ]]; then
  echo "An ARS548 Nebula driver is already running: $existing_driver_pids" >&2
  echo "Stop the existing process before starting another ARS548 stack." >&2
  exit 2
fi

if [[ -z "$host_ip" ]]; then
  route_line="$(ip -4 route get "$sensor_ip" 2>/dev/null || true)"
  host_ip="$(awk '{
    for (i = 1; i < NF; i++) {
      if ($i == "src") {
        print $(i + 1)
        exit
      }
    }
  }' <<<"$route_line")"
fi

if [[ -z "$host_ip" ]]; then
  echo "Could not determine the ARS548 host address for $sensor_ip." >&2
  exit 1
fi

export ARS548_HOST_IP="$host_ip"
"$workspace/scripts/check_network.sh"

set +u
export ROS_LOG_DIR="${ROS_LOG_DIR:-$workspace/log/ros-${UID}}"
mkdir -p -- "$ROS_LOG_DIR"
source /opt/ros/humble/setup.bash
source "$setup"
set -u

cleanup() {
  local status=$?
  trap - EXIT INT TERM
  # Signal both groups first so shutdown is concurrent and finishes inside the
  # GUI supervisor's timeout. Then force only groups that remain.
  for pid in "${detector_pid:-}" "${driver_pid:-}"; do
    [[ -n "$pid" ]] && kill -TERM -- "-$pid" 2>/dev/null || true
  done
  sleep 0.5
  for pid in "${detector_pid:-}" "${driver_pid:-}"; do
    if [[ -n "$pid" ]] && kill -0 -- "-$pid" 2>/dev/null; then
      kill -KILL -- "-$pid" 2>/dev/null || true
    fi
  done
  wait 2>/dev/null || true
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Close the stack lock in children. Otherwise an adopted/orphaned ROS process
# can keep the lock forever after this supervisor has exited.
setsid bash -c 'exec 9>&-; exec ros2 launch nebula_continental continental_launch_all_hw.xml "$@"' bash \
  sensor_model:=ARS548 launch_hw:=true \
  host_ip:="$host_ip" sensor_ip:="$sensor_ip" &
driver_pid=$!

sleep 2
if ! kill -0 "$driver_pid" 2>/dev/null; then
  if wait "$driver_pid"; then
    status=0
  else
    status=$?
  fi
  echo "ARS548 driver exited during startup with code $status." >&2
  exit "$status"
fi

setsid bash -c 'exec 9>&-; exec ros2 run nebula_bev_tools corner_reflector_node "$@"' bash \
  "${detector_args[@]}" &
detector_pid=$!

echo "ARS548 driver PID: $driver_pid"
echo "Corner-reflector detector PID: $detector_pid"
echo "Press Ctrl+C to stop both processes."

# Avoid a blocking wait: bash defers TERM traps while waiting for a child,
# causing the GUI's supervisor timeout to kill this script before cleanup.
finished_pid=""
while [[ -z "$finished_pid" ]]; do
  if ! kill -0 "$driver_pid" 2>/dev/null; then
    finished_pid="$driver_pid"
  elif ! kill -0 "$detector_pid" 2>/dev/null; then
    finished_pid="$detector_pid"
  else
    sleep 0.2
  fi
done

if wait "$finished_pid"; then status=0; else status=$?; fi
if [[ "$finished_pid" == "$driver_pid" ]]; then
  echo "ARS548 driver stopped first with code $status." >&2
else
  echo "Corner-reflector detector stopped first with code $status." >&2
fi
exit "$status"
