#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
prefix="$(ros2 pkg prefix hetero_sim)"
mkdir -p results
out="$(mktemp -d -p results response-XXXXXXXX)"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/log/ros}"
echo "$out"
for posture in folded extended; do
  extended=false
  if [[ $posture == extended ]]; then extended=true; fi
  for axis in 0 1 2; do
    magnitude=0.2
    if [[ $axis == 2 ]]; then magnitude=0.4; fi
    for step in "$magnitude" "-$magnitude"; do
      "$prefix/lib/hetero_sim/phase_one" "$prefix/share/hetero_sim" response "$out/$posture-$axis-$step.csv" \
        --ros-args -p extended:="$extended" -p axis:="$axis" -p amplitude:="$step"
    done
  done
done
python3 scripts/summarize_response.py "$out"
