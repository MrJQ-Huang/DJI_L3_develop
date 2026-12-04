#!/usr/bin/env bash
set -eo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
mkdir -p "$here/log"
export ROS_LOG_DIR="$here/log"
export ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1
exec /usr/bin/python3 "$here/bridge.py" view
