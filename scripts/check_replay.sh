#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
./scripts/build.sh
source install/setup.bash
ctest --test-dir build/hetero_sim --output-on-failure
prefix="$(ros2 pkg prefix hetero_sim)"
mkdir -p results
out="$(mktemp -d -p results replay-XXXXXXXX)"
echo "$out"
export ROS_LOG_DIR="$PWD/log/ros"
cp docs/baselines/{learning_scales_v1,nominal}.yaml "$prefix/share/hetero_sim/config/paper_nominal.yaml" "$out/"
run_trial() {
  local id="$1" mode="$2" status=0
  shift 2
  "$prefix/lib/hetero_sim/phase_one" "$prefix/share/hetero_sim" "$mode" "$out/$id.csv" \
    --ros-args --params-file "$out/nominal.yaml" -p record_transitions:=true "$@" >"$out/$id.log" || status=$?
  echo "$status" > "$out/$id.status"
  if [[ $status != 0 && $status != 2 ]]; then exit "$status"; fi
  test -s "$out/$id.csv.transitions.csv"
}
run_trial quiet disturbance -p apply_disturbance:=false
run_trial push disturbance
run_trial moving helix -p scene:=flat -p mount_x_m:=0.05
run_trial home helix
build/hetero_sim/replay_learning "$out"
python3 scripts/summarize_replay.py "$out"
