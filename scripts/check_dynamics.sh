#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
mkdir -p results
out=$(mktemp -d -p results dynamics-XXXXXXXX)
echo "$out"
share="$(ros2 pkg prefix hetero_sim)/share/hetero_sim"
cp "$share/config/paper_nominal.yaml" "$out/"
./scripts/check_control.sh "$out/stance.csv" | tee "$out/control.log"
build/hetero_sim/whole_body_test "$out/paper_nominal.yaml" "$share/model/robot.xml" "$out/stance.csv" | tee "$out/dynamics.log"
