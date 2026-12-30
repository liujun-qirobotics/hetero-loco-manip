#!/usr/bin/env bash
set -eo pipefail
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
record=false
if [[ ${1:-} == --record ]]; then record=true; fi
shadow_args=()
if [[ ${1:-} == --shadow ]]; then
  record=true
  cp docs/baselines/learning_scales_v1.yaml "$out/"
  echo "run,factor" > "$out/factors.csv"
fi
for n in 1 2 3; do
  if [[ ${1:-} == --shadow ]]; then
    factor=$((4**(n-1)))
    echo "$n,$factor" >> "$out/factors.csv"
    shadow_args=(-p shadow_noise_factor:="$factor" -p shadow_scales:="$out/learning_scales_v1.yaml")
  fi
  status=0
  "$exe" "$share" helix "$out/$n.csv" --ros-args --params-file "$out/nominal.yaml" -p record_transitions:="$record" "${shadow_args[@]}" > "$out/$n.log" || status=$?
  cat "$out/$n.log"
  echo "$status" > "$out/$n.status"
  if [[ $status != 0 && $status != 2 ]]; then exit "$status"; fi
  if [[ ${1:-} == --shadow ]]; then
    build/hetero_sim/online_learner_test "$out/learning_scales_v1.yaml" "$out/$n.csv.transitions.csv" "$out/$n.offline.csv" "$factor"
  fi
done
python3 scripts/check_nominal.py "$out"
if [[ $record == true ]]; then
  python3 scripts/check_transitions.py "$out"
  build/hetero_sim/residual_gp_test docs/baselines/learning_scales_v1.yaml "$out/1.csv.transitions.csv" "$out/learnability.csv" | tee "$out/gp_check.txt"
  build/hetero_sim/online_learner_test docs/baselines/learning_scales_v1.yaml "$out/1.csv.transitions.csv" "$out/recursive.csv" | tee "$out/recursive_check.txt"
  python3 scripts/summarize_recursive.py "$out"
fi
if [[ ${1:-} == --shadow ]]; then
  python3 scripts/check_shadow.py "$out"
  build/hetero_sim/rff_jacobian_test "$out/learning_scales_v1.yaml" "$out/1.csv.transitions.csv" | tee "$out/rff_jacobian.txt"
  build/hetero_sim/gp_linearization_test "$out/learning_scales_v1.yaml" "$out/1.csv.transitions.csv" | tee "$out/gp_linearization.txt"
  build/hetero_sim/gate_linearization_test "$out/learning_scales_v1.yaml" "$out/1.csv.transitions.csv" | tee "$out/gate_linearization.txt"
  build/hetero_sim/learned_linearization_test "$out/learning_scales_v1.yaml" "$out/paper_nominal.yaml" "$out/1.csv.transitions.csv" | tee "$out/learned_linearization.txt"
  build/hetero_sim/check_learned "$out" "$share/model/robot.xml"
  python3 scripts/summarize_prediction.py "$out"
fi
