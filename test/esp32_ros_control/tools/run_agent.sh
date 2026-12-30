#!/usr/bin/env bash
set -euo pipefail
task_root="${ROBOT_MICROROS_ROOT:-$HOME/robot_microros}"
task_port="${1:-8888}"
if ! [[ "$task_port" =~ ^[0-9]+$ ]] || ((task_port < 1 || task_port > 65535)); then
  printf '%s\n' 'Expected a UDP port within 1..65535' >&2
  exit 2
fi
if [[ -n "$(ss -H -lun "sport = :$task_port")" ]]; then
  printf 'UDP %s is already in use\n' "$task_port" >&2
  exit 2
fi
set +u
source /opt/ros/humble/setup.bash
source "$task_root/agent_ws/install/local_setup.bash"
set -u
export LD_LIBRARY_PATH="$task_root/agent_deps/lib:${LD_LIBRARY_PATH:-}"
export FASTRTPS_DEFAULT_PROFILES_FILE="${ROBOT_AGENT_FASTDDS_PROFILE:-$task_root/fastdds-loopback.xml}"
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
exec "$task_root/agent_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent" udp4 --port "$task_port" -v 4
