#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$((100+$$%100)) ROS_LOG_DIR="$PWD/log/ros" SKILL_NAMESPACE=/skills_$$
export CASE="${1:-normal}"
blue=true
force=5.0
case "$CASE" in
  normal|carry) ;;
  qinav|home) export SKILL_NAMESPACE=/ ;;
  no-vision) blue=false ;;
  miss) force=0.0 ;;
  *) echo "Usage: $0 [normal|carry|home|qinav|no-vision|miss]" >&2; exit 2 ;;
esac
mkdir -p results
out=$(mktemp -d -p results skills-XXXXXXXX)
echo "$out"
args=(--ros-args -r __ns:="$SKILL_NAMESPACE")
cmd_topic="$SKILL_NAMESPACE/cmd_vel"
if [[ "$SKILL_NAMESPACE" == / ]]; then cmd_topic=/cmd_vel; fi
pids=()
cleanup(){
  if [[ -n "$navpid" ]]; then kill -INT -- "-$navpid" 2>/dev/null || true; fi
  kill -INT "${pids[@]}" 2>/dev/null || true
  sleep .4
  if [[ -n "$navpid" ]]; then kill -TERM -- "-$navpid" 2>/dev/null || true; fi
  kill -TERM "${pids[@]}" 2>/dev/null || true
  wait || true
}
trap cleanup EXIT
residential=false
if [[ "$CASE" == home ]]; then
  residential=true
  setsid scripts/run_home_nav.sh "$out" >"$out/nav.log" 2>&1 & navpid=$!
fi
scripts/run_vision.sh "${args[@]}" >"$out/vision.log" 2>&1 & pids+=($!)
scripts/run_control.sh "${args[@]}" -r /cmd_vel:="$cmd_topic" -p viewer:="${VIEWER:-false}" -p grasp:=true -p residential:="$residential" -p wrist:=true -p blue_target:="$blue" -p grip_limit:="$force" >"$out/sim.log" 2>&1 & pids+=($!)
scripts/run_parking.sh "${args[@]}" >"$out/parking.log" 2>&1 & pids+=($!)
transport=false
if [[ "$CASE" == carry || "$CASE" == home ]]; then transport=true; fi
scripts/run_skills.sh --ros-args -p transport:="$transport" >"$out/skills.log" 2>&1 & pids+=($!)
if [[ "$CASE" == home ]]; then
  qi="${QINAV_WS:-/home/ub/xjy/QiNav_ws}/install/qi_nav_msgs"
  PYTHONPATH="$qi/local/lib/python3.10/dist-packages:$PYTHONPATH" LD_LIBRARY_PATH="$qi/lib:$LD_LIBRARY_PATH" python3 -B scripts/check_home.py | tee "$out/actions.log"
elif [[ "$CASE" == qinav ]]; then
  python3 -B scripts/check_qinav.py | tee "$out/actions.log"
else
  python3 scripts/check_skills.py | tee "$out/actions.log"
fi
