#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
viewer=false
grasp=false
if [[ ${1:-} == --grasp ]]; then grasp=true; shift; fi
if [[ ${1:-} == --viewer ]]; then viewer=true; shift; fi
if (( $# )); then echo "Usage: $0 [--grasp] [--viewer]" >&2; exit 2; fi
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$((100 + $$ % 100)) ROS_LOG_DIR="$PWD/log/ros"
scripts/run_control.sh --ros-args -p grasp:="$grasp" -p viewer:="$viewer" -r __ns:=/test_$$ -r /cmd_vel:=/test_$$/cmd_vel &
pid=$!
scripts/run_parking.sh --ros-args -r __ns:=/test_$$ &
server=$!
trap 'kill -INT "$pid" "$server" 2>/dev/null || true; wait "$pid" "$server" || true' EXIT
mkdir -p results
out=$(mktemp -d -p results parking-XXXXXXXX)
echo "$out"
python3 scripts/check_parking.py /test_$$ "$out/parking.json" "$grasp"
if [[ "$grasp" == true ]]; then python3 scripts/check_grasp_motion.py "$out/parking.json"; fi
