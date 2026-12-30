#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ $# != 2 ]]; then echo "Usage: $0 results/rho-causes-XXXXXXXX results/walk-stop-XXXXXXXX" >&2; exit 1; fi
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
out=$(mktemp -d -p results attribution-XXXXXXXX)
echo "$out"
cmp "$1/learning_scales_v1.yaml" "$2/learning_scales_v1.yaml"
cp "$1/learning_scales_v1.yaml" "$out/"
for id in mixed1 mixed4 mixed16 walk; do
  k=${id#mixed}
  src="$1/$id.csv.partial.csv"
  if [[ $id == mixed16 ]]; then src="$1/$id.csv.transitions.csv"; fi
  if [[ $id == walk ]]; then k=1; src="$2/true--0.2.csv.transitions.csv"; fi
  sha256sum "$src" >>"$out/inputs.sha256"
  build/hetero_sim/rho_replay "$out/learning_scales_v1.yaml" "$src" "$k" "$out/$id.dat" --attribution
done
OPENBLAS_NUM_THREADS=1 python3 scripts/check_attribution.py "$1" "$2" "$out"
