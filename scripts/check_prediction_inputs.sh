#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
sha256sum -c docs/baselines/selection.sha256
p=$(ros2 pkg prefix hetero_sim)
mkdir -p results
out=$(mktemp -d -p results prediction-inputs-XXXXXXXX)
echo "$out"
cp docs/baselines/{mixed.yaml,nominal.yaml,learning_scales_v1.yaml,selection.json} "$p/share/hetero_sim/config/paper_nominal.yaml" "$out/"
weight=$(python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["chosen"]["mixed"])' "$out/selection.json")
"$p/lib/hetero_sim/phase_one" "$p/share/hetero_sim" helix "$out/mixed.csv" --ros-args \
  --params-file "$out/nominal.yaml" --params-file "$out/mixed.yaml" -p residual_model:=mixed \
  -p scene:=flat -p helix_laps:=6 -p base_delta_weight:="$weight" -p uncertainty_beta:=1.0 \
  -p capture_diagnostics:=true -p capture_candidates:=true -p shadow_noise_factor:=1 \
  -p shadow_scales:="$out/learning_scales_v1.yaml" >"$out/mixed.log" 2>&1
build/hetero_sim/prediction_inputs "$out"
OPENBLAS_NUM_THREADS=1 python3 scripts/check_prediction_inputs.py "$out"
