#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
prefix="$(ros2 pkg prefix hetero_sim)"
exe="$prefix/lib/hetero_sim/phase_one"
share="$prefix/share/hetero_sim"
mkdir -p results
out="$(mktemp -d -p results scales-XXXXXXXX)"
echo "$out"
export ROS_LOG_DIR="$PWD/log/ros"
cp "$share/config/paper_nominal.yaml" docs/baselines/nominal.yaml "$out/"
for extended in false true; do
  for axis in 0 1 2; do
    magnitude=0.2
    if [[ $axis == 2 ]]; then magnitude=0.4; fi
    for step in "$magnitude" "-$magnitude"; do
      "$exe" "$share" response "$out/step-$extended-$axis-$step.csv" --ros-args \
        -p scene:=flat -p record_transitions:=true -p extended:="$extended" -p axis:="$axis" -p amplitude:="$step"
    done
  done
done
status=0
"$exe" "$share" helix "$out/home.csv" --ros-args --params-file "$out/nominal.yaml" -p record_transitions:=true || status=$?
if [[ $status != 0 && $status != 2 ]]; then exit "$status"; fi
python3 scripts/analyze_scales.py "$out"
build/hetero_sim/check_features "$out/learning_scales.yaml" "$out/home.csv.transitions.csv" | tee "$out/rff.txt"
