#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source install/setup.bash
prefix="$(ros2 pkg prefix hetero_sim)"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/log/ros}"
exec "$prefix/lib/hetero_sim/parking_server" "$prefix/share/hetero_sim/model/flat.xml" "$@"
