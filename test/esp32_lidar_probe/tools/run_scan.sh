#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
if [[ "${1:-}" == --shared-ros ]]; then
    shift
    task_root="${ROBOT_MICROROS_ROOT:-$HOME/robot_microros}"
    export FASTRTPS_DEFAULT_PROFILES_FILE="$task_root/fastdds-loopback.xml"
    export ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=0
else
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=82
fi
exec python3 -B "$@"
