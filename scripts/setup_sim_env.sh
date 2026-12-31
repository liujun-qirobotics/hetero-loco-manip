#!/usr/bin/env bash
if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
  echo '请执行 source scripts/setup_sim_env.sh' >&2
  exit 1
fi
setup_hetero_simulation() {
  local root setup
  root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)" || return 1
  export PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1 MANAGE_LIVOX_DRIVER=false
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-101}" SKILL_NAMESPACE=/
  export MAPS_DIR="$root/src/hetero_sim/config/home" ROS_LOG_DIR="$root/log/ros"
  mkdir -p "$ROS_LOG_DIR" || return 1
  for setup in /opt/ros/humble/setup.bash \
    "${LIVOX_INSTALL:-/opt/sdk_lidar/livox_ros_driver2/install}/local_setup.bash" \
    "${QINAV_WS:-/home/ub/xjy/QiNav_ws}/install/local_setup.bash" "$root/install/setup.bash"; do
    source "$setup" || return 1
  done
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID MAPS_DIR=$MAPS_DIR"
}
setup_hetero_simulation || return 1
unset -f setup_hetero_simulation
