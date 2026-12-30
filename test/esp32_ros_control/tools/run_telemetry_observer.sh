#!/usr/bin/env bash
set -euo pipefail
task_root="${ROBOT_MICROROS_ROOT:-$HOME/robot_microros}"
task_scripts="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
set +u
source /opt/ros/humble/setup.bash
set -u
export FASTRTPS_DEFAULT_PROFILES_FILE="$task_root/fastdds-loopback.xml"
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
exec /usr/bin/python3 "$task_scripts/observe_telemetry.py" "$@"
