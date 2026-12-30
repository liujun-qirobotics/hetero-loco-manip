#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
p=$(ros2 pkg prefix hetero_sim)
mkdir -p results
out=$(mktemp -d -p results rho-causes-XXXXXXXX)
echo "$out"
cp docs/baselines/{mixed.yaml,nominal.yaml,learning_scales_v1.yaml} "$out/"
for name in nominal mixed1 mixed4 mixed16; do
  mode=mixed
  k=${name#mixed}
  if [[ $name == nominal ]]; then mode=nominal; k=4; fi
  rc=0
  "$p/lib/hetero_sim/phase_one" "$p/share/hetero_sim" helix "$out/$name.csv" --ros-args \
    --params-file "$out/nominal.yaml" --params-file "$out/mixed.yaml" -p residual_model:="$mode" \
    -p uncertainty_beta:=1.0 -p shadow_noise_factor:="$k" -p shadow_scales:="$out/learning_scales_v1.yaml" >"$out/$name.log" 2>&1 || rc=$?
  echo "$name $rc"
  file="$out/$name.csv.transitions.csv"
  if [[ $rc == 1 ]] && grep -q 'out-of-range initial state' "$out/$name.log"; then
    file="$out/$name.csv.partial.csv"
  elif [[ $rc != 0 && $rc != 2 ]]; then cat "$out/$name.log"; exit 1; fi
  for f in 1 4 16; do
    build/hetero_sim/rho_replay "$out/learning_scales_v1.yaml" "$file" "$f" "$out/$name-$f.dat"
  done
done
OPENBLAS_NUM_THREADS=1 python3 scripts/check_rho_causes.py "$out"
