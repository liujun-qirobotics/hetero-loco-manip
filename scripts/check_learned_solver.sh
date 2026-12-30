#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
prefix="$(ros2 pkg prefix hetero_sim)"
mkdir -p results
out="$(mktemp -d -p results solver-XXXXXXXX)"
echo "$out"
export ROS_LOG_DIR="$PWD/log/ros"
cp docs/baselines/{nominal.yaml,nominal.json,learning_scales_v1.yaml} "$prefix/share/hetero_sim/config/paper_nominal.yaml" "$out/"
cases=(nominal:4 learned:4)
if [[ ${1:-} == --sweep ]]; then
  cases=(nominal:4 learned1:1 learned4:4 learned16:16)
elif [[ $# != 0 ]]; then
  echo "Usage: $0 [--sweep]" >&2
  exit 1
fi
echo "case,mode,factor,beta" > "$out/cases.csv"
sha256sum "$prefix/lib/hetero_sim/phase_one" > "$out/binary.sha256"
for entry in "${cases[@]}"; do
  id=${entry%:*}
  factor=${entry#*:}
  mode=learned
  if [[ $id == nominal ]]; then mode=nominal; fi
  echo "$id,$mode,$factor,1.0" >> "$out/cases.csv"
  echo "$id"
  status=0
  "$prefix/lib/hetero_sim/phase_one" "$prefix/share/hetero_sim" helix "$out/$id.csv" \
    --ros-args --params-file "$out/nominal.yaml" -p residual_model:="$mode" \
    -p uncertainty_beta:=1.0 -p shadow_noise_factor:="$factor" -p shadow_scales:="$out/learning_scales_v1.yaml" >"$out/$id.log" 2>&1 || status=$?
  echo "$status" > "$out/$id.status"
  cat "$out/$id.log"
  if [[ $status != 0 && $status != 2 ]]; then echo "Incomplete run: $id" >&2; fi
done
if [[ ${1:-} == --sweep ]]; then python3 scripts/verify_solver_replay.py "$out" | tee "$out/replay.log"; fi
python3 scripts/check_learned_solver.py "$out"
