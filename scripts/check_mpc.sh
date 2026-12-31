#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
controller=rl
viewer=false
while (( $# )); do
  case "$1" in
    --viewer) viewer=true; shift ;;
    --controller)
      controller="${2:-}"
      [[ $controller == rl || $controller == guide ]] || { echo "Expected rl or guide" >&2; exit 2; }
      shift 2 ;;
    *) break ;;
  esac
done
if (( $# )); then echo "Usage: $0 [--controller rl|guide] [--viewer]" >&2; exit 2; fi
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$((100 + $$ % 100)) ROS_LOG_DIR="$PWD/log/ros"
scripts/run_control.sh --ros-args -p controller:="$controller" -p viewer:="$viewer" -r __ns:=/test_$$ -r /cmd_vel:=/test_$$/cmd_vel &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
mkdir -p results
out=$(mktemp -d -p results mpc-XXXXXXXX)
echo "$out"
python3 scripts/check_mpc.py /test_$$ "$out/trace.csv"
