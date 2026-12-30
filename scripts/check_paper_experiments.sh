#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/log/ros}"
prefix="$(ros2 pkg prefix hetero_sim)"
mkdir -p results
out="$(mktemp -d -p results paper-XXXXXXXX)"
echo "$out"
failed=0
for condition in disturbance:0.0 helix:-0.15 helix:0.0 helix:0.15; do
  task="${condition%:*}"
  mount="${condition#*:}"
  for method in nominal homogeneous heterogeneous; do
    key="$task-$mount-$method"
    status=0
    "$prefix/lib/hetero_sim/phase_one" "$prefix/share/hetero_sim" "$task" "$out/$key.csv" --ros-args -p mount_x_m:="$mount" -p residual_model:="$method" >"$out/$key.log" 2>&1 || status=$?
    printf '%s,%s\n' "$key" "$status" >> "$out/status.csv"
    tail -2 "$out/$key.log"
    if (( status != 0 )); then failed=2; fi
  done
done
exit "$failed"
