#!/usr/bin/env bash
set -e

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
source "$here/rviz_ws/install/local_setup.bash"
mkdir -p "$here/logs"
export P450_PERCEPTION_HOME="$here" ROS_LOG_DIR="$here/logs"
export ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$here/../p450_sensor_view${PYTHONPATH:+:$PYTHONPATH}"
exec rviz2 -d "$here/p450_perception.rviz"
