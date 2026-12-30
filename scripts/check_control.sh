#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$((100 + $$ % 100)) ROS_LOG_DIR="$PWD/log/ros"
scripts/run_control.sh --ros-args -r __ns:=/test_$$ -r /cmd_vel:=/test_$$/cmd_vel &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
python3 scripts/check_control.py /test_$$ "$@"
