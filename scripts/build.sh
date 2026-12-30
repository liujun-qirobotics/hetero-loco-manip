#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
if [[ ! -f .deps/install/setup.bash ]]; then scripts/build_ocs2.sh; fi
source .deps/install/setup.bash
export MUJOCO_ROOT="${MUJOCO_ROOT:-/home/ub/sdk/mujoco-3.3.7}"
export ORT_ROOT="${ORT_ROOT:-/home/ub/wbc/LeggedManip_Deploy/third_party/installed/ort}"
colcon build --base-paths src --packages-up-to hetero_sim --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
