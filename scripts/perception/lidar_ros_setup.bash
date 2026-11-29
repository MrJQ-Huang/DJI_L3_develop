# Sourced by the page's existing RosbagController for probe, record and play.
# Numeric GUI users may have HOME=/; change only this child's environment.
source /opt/ros/humble/setup.bash || return
lidar_ros_repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$lidar_ros_repo/data/perception/ros-log-${UID}}"
mkdir -p -- "$ROS_LOG_DIR" || return
unset lidar_ros_repo
