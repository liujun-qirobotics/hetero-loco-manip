#!/usr/bin/env bash
set -eo pipefail
mode="${1:-handoff}"
shift || true
exec "$(dirname "$0")/run_experiment.sh" "$mode" --ros-args -p viewer:=true "$@"
