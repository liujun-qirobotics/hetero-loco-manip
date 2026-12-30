#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
p=$(ros2 pkg prefix hetero_sim)
mkdir -p results
out=$(mktemp -d -p results walk-stop-XXXXXXXX)
echo "$out"
export ROS_LOG_DIR="$PWD/log/ros"
cp "$p/share/hetero_sim/config/paper_nominal.yaml" docs/baselines/learning_scales_v1.yaml "$out/"
sha256sum "$p/lib/hetero_sim/phase_one" > "$out/binary.sha256"
for arm in false true; do
  for v in -0.2 0.2; do
    echo "extended=$arm vx=$v"
    "$p/lib/hetero_sim/phase_one" "$p/share/hetero_sim" walk_stop "$out/$arm-$v.csv" \
      --ros-args -p scene:=flat -p viewer:=false -p extended:="$arm" -p amplitude:="$v"
  done
done
python3 scripts/check_walk_stop.py "$out"
