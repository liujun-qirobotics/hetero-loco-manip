#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/setup_sim_env.sh
viewer=true
controller=guide
gamepad=true
teleop=false
objects=true
while (($#)); do
  case "$1" in
    --controller) controller="${2:-}"; if [[ -z "$controller" ]]; then echo "Expected rl or guide" >&2; exit 2; fi; shift ;;
    --headless) viewer=false ;;
    --no-gamepad) gamepad=false ;;
    --teleop-only) teleop=true ;;
    --blue-can) objects=false ;;
    --help|-h) echo "Usage: $0 [--controller rl|guide] [--teleop-only] [--no-gamepad] [--headless] [--blue-can] [-p name:=value ...]"; exit 0 ;;
    *) break ;;
  esac
  shift
done
case "$controller" in
  rl) ;;
  guide) echo "Guide D3-5 | teleop-only=$teleop" ;;
  *) echo "Unknown controller: $controller (rl|guide)" >&2; exit 2 ;;
esac
if $teleop && ! $gamepad; then echo "teleop-only requires gamepad" >&2; exit 2; fi
logs=$(mktemp -d "$PWD/log/home-XXXXXXXX")
echo "仿真日志 $logs"
pids=()
cleanup() {
  trap - INT TERM
  kill -TERM "${pids[@]}" 2>/dev/null || true
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
start() {
  local name=$1
  shift
  "$@" >"$logs/$name.log" 2>&1 &
  pids+=("$!")
}
sensors=false
if ! $teleop; then
  sensors=true
  start parking scripts/run_parking.sh --ros-args -p controller:="$controller"
  start vision scripts/run_vision.sh
  start skills scripts/run_skills.sh --ros-args -p transport:=true -p deploy_objects:="$objects"
fi
if $gamepad; then
  prefix=$(ros2 pkg prefix hetero_sim)
  echo "Gamepad ${GAMEPAD_DEVICE:-/dev/input/js0} | LB+Y WBC | LB+A Hold | LB+X Stand"
  guide_pitch=false
  if [[ $controller == guide ]]; then guide_pitch=true; echo "D-pad down/up: nose down/up | left/right: level"; fi
  start gamepad "$prefix/lib/hetero_sim/gamepad_node" --ros-args \
    -p guide_pitch:="$guide_pitch" -p teleop_only:="$teleop" -p config:="$PWD/src/hetero_sim/config/teleop.yaml" -p device:="${GAMEPAD_DEVICE:-/dev/input/js0}"
fi
start simulation scripts/run_control.sh --ros-args -p viewer:="$viewer" -p residential:=true \
  -p grasp:=true -p wrist:="$sensors" -p blue_target:=true -p navigation.enabled:="$sensors" \
  -p teleop_only:="$teleop" -p deploy_objects:="$objects" "$@" -p controller:="$controller"
wait -n "${pids[@]}" || { tail -n 8 "$logs"/*.log >&2; exit 1; }
