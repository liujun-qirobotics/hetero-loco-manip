#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ $# != 1 ]]; then echo "Usage: $0 results/walk-stop-XXXXXXXX" >&2; exit 1; fi
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
out=$(mktemp -d -p results walk-replay-XXXXXXXX)
echo "$out"
cp "$1/learning_scales_v1.yaml" "$out/"
sha256sum build/hetero_sim/rho_replay "$1"/*-*.csv.transitions.csv >"$out/inputs.sha256"
for arm in false true; do
  for speed in -0.2 0.2; do
    id="$arm-$speed"
    for k in 1 4 16; do
      build/hetero_sim/rho_replay "$out/learning_scales_v1.yaml" "$1/$id.csv.transitions.csv" "$k" "$out/$id-$k.dat" --gamma
    done
  done
done
OPENBLAS_NUM_THREADS=1 python3 scripts/check_walk_replay.py "$1" "$out"
