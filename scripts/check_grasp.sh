#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
exec scripts/check_parking.sh --grasp "$@"
