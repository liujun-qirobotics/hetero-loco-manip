#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
src=${1:-results/prediction-inputs-IfQqBxjG}
test -s "$src/mixed.csv.candidates.csv" || { echo "Provide a 3E-7a prediction-inputs directory" >&2; exit 1; }
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
out=$(mktemp -d -p results feature-scales-XXXXXXXX)
echo "$out"
sha256sum "$src"/{mixed.csv.{candidates,transitions,forecast}.csv,learning_scales_v1.yaml,basis.csv} > "$out/inputs.sha256"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 scripts/check_feature_scales.py "$src" "$out" select
sha256sum "$out/selection.json" > "$out/selection.sha256"
python3 scripts/check_feature_scales.py "$src" "$out" validate
sha256sum -c "$out/selection.sha256" "$out/inputs.sha256"
