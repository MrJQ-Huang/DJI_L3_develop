#!/usr/bin/env bash
set -eo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
mkdir -p "$here/log"
export ROS_LOG_DIR="$here/log"

exec 9>"$here/.capture.lock"
if ! flock --nonblock 9; then
  printf '%s\n' 'A P450 sensor stream is already active.' >&2
  exit 1
fi

source /opt/ros/humble/setup.bash
source /home/amov/p450_experiment/install/setup.bash
export ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1 RCUTILS_LOGGING_USE_STDOUT=0
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}/usr/local/lib"

livox_prefix=$(ros2 pkg prefix livox_ros_driver2)
lidar_config=/home/amov/p450_experiment/src/p450_experiment/config/mid360_config/MID360s_config.json
children=()

cleanup() {
  for child in "${children[@]}"; do
    kill -TERM -- "-$child" 2>/dev/null || true
  done
  # Bound shutdown of the C++ mapping worker and any SDK children.
  for attempt in {1..30}; do
    alive=0
    for child in "${children[@]}"; do
      if kill -0 -- "-$child" 2>/dev/null; then alive=1; fi
    done
    (( alive )) || break
    sleep 0.1
  done
  for child in "${children[@]}"; do
    kill -KILL -- "-$child" 2>/dev/null || true
    wait "$child" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' HUP TERM

lidar_args=(-r /livox/lidar:=/p450_capture/lidar -p xfer_format:=0)
if [[ ${P450_WITH_LIO:-0} == 1 ]]; then
  lidar_args=(-p xfer_format:=1)
  fast_lio_prefix=$(ros2 pkg prefix fast_lio)
fi
setsid "$livox_prefix/lib/livox_ros_driver2/livox_ros_driver2_node" --ros-args \
  -r __node:=p450_mid360s "${lidar_args[@]}" -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 \
  -p output_data_type:=0 -p frame_id:=livox_frame -p "user_config_path:=$lidar_config" \
  -p lvx_file_path:=/home/livox/livox_test.lvx -p cmdline_input_bd_code:=livox0000000001 >&2 9>&- &
children+=("$!")

setsid ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=p450_capture camera_name:=d435i \
  enable_color:=true rgb_camera.color_profile:=640x480x15 \
  enable_depth:=false enable_infra1:=false enable_infra2:=false \
  enable_gyro:=false enable_accel:=false pointcloud.enable:=false >&2 9>&- &
children+=("$!")

if (( $# == 0 )); then
  set -- /usr/bin/python3 "$here/bridge.py" send
fi
exec 8<&0
setsid "$@" <&8 8<&- 9>&- &
children+=("$!")
exec 8<&-

required=("${children[@]}")
if [[ ${P450_WITH_LIO:-0} == 1 ]]; then
  setsid "$fast_lio_prefix/lib/fast_lio/fastlio_mapping" --ros-args \
    --params-file "$P450_LIO_CONFIG" -r __node:=p450_fastlio >&2 9>&- &
  children+=("$!")
fi
wait -n "${required[@]}"
