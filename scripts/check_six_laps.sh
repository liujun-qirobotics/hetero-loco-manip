#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
p=$(ros2 pkg prefix hetero_sim)
mkdir -p results
out=$(mktemp -d -p results six-laps-XXXXXXXX)
echo "$out"
src=${1:-docs/baselines}
sha256sum -c "$src/selection.sha256"
cp "$src"/{mixed.yaml,nominal.yaml,learning_scales_v1.yaml,selection.json} "$out/"
if [[ -f "$src/paper_nominal.yaml" ]]; then cmp "$src/paper_nominal.yaml" "$p/share/hetero_sim/config/paper_nominal.yaml"; fi
cp "$p/share/hetero_sim"/{config/paper_nominal.yaml,model/flat.xml} "$out/"
sha256sum "$p/lib/hetero_sim/phase_one" >"$out/binary.sha256"
for mode in nominal mixed; do
  k=1
  if [[ $mode == nominal ]]; then k=4; fi
  weight=$(python3 -c 'import sys,json; print(json.load(open(sys.argv[1]))["chosen"][sys.argv[2]])' "$out/selection.json" "$mode")
  (
    rc=0
    "$p/lib/hetero_sim/phase_one" "$p/share/hetero_sim" helix "$out/$mode.csv" --ros-args \
      --params-file "$out/nominal.yaml" --params-file "$out/mixed.yaml" -p residual_model:="$mode" \
      -p scene:=flat -p helix_laps:=6 -p base_delta_weight:="$weight" -p uncertainty_beta:=1.0 \
      -p shadow_noise_factor:="$k" -p shadow_scales:="$out/learning_scales_v1.yaml" >"$out/$mode.log" 2>&1 || rc=$?
    echo "$rc" >"$out/$mode.status"
    cat "$out/$mode.log"
  ) &
done
wait
for mode in nominal mixed; do
  file="$out/$mode.csv.transitions.csv"
  build/hetero_sim/rho_replay "$out/learning_scales_v1.yaml" "$file" 1 "$out/$mode.dat" --gamma
done
python3 scripts/check_six_laps.py "$out"
