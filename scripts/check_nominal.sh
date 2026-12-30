#!/usr/bin/env bash
set -eo pipefail
if (( $# )); then echo "Usage: $0" >&2; exit 2; fi
cd "$(dirname "$0")/.."
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
prefix="$(ros2 pkg prefix hetero_sim)"
exe="$prefix/lib/hetero_sim/phase_one"
share="$prefix/share/hetero_sim"
mkdir -p results
out="$(mktemp -d -p results nominal-XXXXXXXX)"
echo "$out"
export ROS_LOG_DIR="$PWD/log/ros"
cp docs/baselines/nominal.yaml "$share/config/paper_nominal.yaml" "$out/"
sha256sum "$exe" > "$out/binary.sha256"
(cd "$share"; find model config policy -type f -print0 | sort -z | xargs -0 sha256sum) > "$out/assets.sha256"
sha256sum src/hetero_sim/src/* patches/* docs/baselines/nominal.yaml > "$out/source.sha256"
"$exe" "$share" helix "$out/nominal.csv" --ros-args --params-file "$out/nominal.yaml" | tee "$out/nominal.log"
python3 scripts/check_nominal.py "$out/nominal.csv"
