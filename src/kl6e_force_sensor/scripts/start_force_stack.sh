#!/usr/bin/env bash
# Start the sensor stack only; the robot and IgH service are managed externally.
set -eo pipefail
if [[ $(id -u) == 0 ]]; then
  echo '请以普通用户运行本脚本；采集权限使用一次性配置脚本设置。' >&2
  exit 1
fi
force_workspace=${FT_WORKSPACE_ROOT:-/home/ymzz/YMbot_ROS2}
cd "$force_workspace"
source /opt/ros/jazzy/setup.bash
source "$force_workspace/install/setup.bash"
force_overlay="$force_workspace/install/force_pipeline_integration/setup.bash"
if [[ -f "$force_overlay" ]]; then source "$force_overlay"; fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_LOG_DIR="${ROS_LOG_DIR:-$force_workspace/ft_pipeline_runs/ros}"
mkdir -p "$ROS_LOG_DIR"
exec ros2 launch kl6e_force_sensor force_pipeline.launch.py "$@"
