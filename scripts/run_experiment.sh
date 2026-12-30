#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
prefix="$(ros2 pkg prefix hetero_sim)"
mkdir -p results
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/log/ros}"
mode="${1:-handoff}"
shift || true
exec "$prefix/lib/hetero_sim/phase_one" "$prefix/share/hetero_sim" "$mode" "results/${mode}-$(date +%s%N).csv" "$@"
