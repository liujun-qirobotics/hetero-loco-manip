#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source install/setup.bash
exec python3 scripts/skill_server.py "${SKILL_NAMESPACE:-/}" "$@"
