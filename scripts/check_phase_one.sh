#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
for mode in walk walk_extended walk_arm stance handoff handoff; do
  scripts/run_experiment.sh "$mode"
done
