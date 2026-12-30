#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
p=$(ros2 pkg prefix hetero_sim)
mkdir -p results
out=$(mktemp -d -p results command-delta-XXXXXXXX)
echo "$out"
cp docs/baselines/{mixed.yaml,nominal.yaml,learning_scales_v1.yaml} "$p/share/hetero_sim/config/paper_nominal.yaml" "$out/"
sha256sum "$p/lib/hetero_sim/phase_one" > "$out/binary.sha256"
echo 'case,mode,factor,weight' >"$out/cases.csv"
for weight in 0.0 0.005; do
  for id in nominal mixed1 mixed4 mixed16; do
    mode=mixed
    k=${id#mixed}
    if [[ $id == nominal ]]; then mode=nominal; k=4; fi
    name=$id-$weight
    echo "$name,$mode,$k,$weight" >>"$out/cases.csv"
    (
      rc=0
      "$p/lib/hetero_sim/phase_one" "$p/share/hetero_sim" helix "$out/$name.csv" --ros-args \
        --params-file "$out/nominal.yaml" --params-file "$out/mixed.yaml" -p residual_model:="$mode" \
        -p base_delta_weight:="$weight" -p uncertainty_beta:=1.0 -p shadow_noise_factor:="$k" \
        -p shadow_scales:="$out/learning_scales_v1.yaml" >"$out/$name.log" 2>&1 || rc=$?
      echo "$rc" >"$out/$name.status"
      echo "$name $rc"
    ) &
  done
  wait
done
python3 scripts/check_command_delta.py "$out"
