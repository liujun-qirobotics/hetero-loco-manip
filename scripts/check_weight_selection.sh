#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
p=$(ros2 pkg prefix hetero_sim)
mkdir -p results
out=$(mktemp -d -p results weight-selection-XXXXXXXX)
echo "$out"
cp docs/baselines/{mixed.yaml,nominal.yaml,learning_scales_v1.yaml} "$p/share/hetero_sim/config/paper_nominal.yaml" "$out/"
sha256sum "$p/lib/hetero_sim/phase_one" > "$out/binary.sha256"
run_trial() {
  local stage=$1 mode=$2 weight=$3 k=1 tune=false rc=0
  local file="$out/$stage-$mode-$weight"
  if [[ $stage == select ]]; then tune=true; fi
  if [[ $mode == nominal ]]; then k=4; fi
  "$p/lib/hetero_sim/phase_one" "$p/share/hetero_sim" helix "$file.csv" --ros-args \
    --params-file "$out/nominal.yaml" --params-file "$out/mixed.yaml" -p residual_model:="$mode" \
    -p selection_path:="$tune" -p base_delta_weight:="$weight" -p uncertainty_beta:=1.0 \
    -p shadow_noise_factor:="$k" -p shadow_scales:="$out/learning_scales_v1.yaml" >"$file.log" 2>&1 || rc=$?
  echo "$rc" >"$file.status"
  echo "$stage $mode $weight $rc"
}
for w in 0.001 0.0025 0.005 0.01 0.02; do
  for mode in nominal mixed; do run_trial select "$mode" "$w" & done
done
wait
python3 scripts/check_weight_selection.py "$out" select
sha256sum "$out/selection.json" >"$out/selection.sha256"
for w in $(python3 -c 'import json,sys;print(*sorted(set(json.load(open(sys.argv[1]))["chosen"].values())))' "$out/selection.json"); do
  for mode in nominal mixed; do run_trial helix "$mode" "$w" & done
done
wait
sha256sum -c "$out/selection.sha256"
python3 scripts/check_weight_selection.py "$out" helix
python3 scripts/plot_weight_selection.py "$out"
