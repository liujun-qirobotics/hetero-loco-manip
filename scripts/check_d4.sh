#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
viewer=true
laps=3
preview=1
while (( $# )); do
  case "$1" in
    --laps) laps="${2:-}"; [[ $laps =~ ^[1-6]$ ]] || { echo "Expected 1 to 6 laps" >&2; exit 2; }; shift 2 ;;
    --no-preview) preview=0; shift ;;
    --headless) viewer=false; shift ;;
    *) echo "Usage: $0 [--laps 1..6] [--no-preview] [--headless]" >&2; exit 2 ;;
  esac
done
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$((100 + $$ % 100)) ROS_LOG_DIR="$PWD/log/ros"
mkdir -p results
out=$(mktemp -d -p results d4-XXXXXXXX)
echo "D4 results: $PWD/$out"
ns=/d4_$$
scripts/run_control.sh --ros-args -p controller:=guide -p viewer:="$viewer" -r __ns:="$ns" -r /cmd_vel:="$ns/cmd_vel" &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
python3 scripts/check_d4.py "$ns" "$out" "$laps" "$preview"
