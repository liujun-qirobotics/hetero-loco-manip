#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
root="$PWD/.deps"
repo="$root/ocs2_ros2"
revision=4c1866770d8ae25d8d6901560eb808aa0583d236
mkdir -p "$root"
touch "$root/COLCON_IGNORE"
if [[ ! -d "$repo/.git" ]]; then
  git init -q "$repo"
  git -C "$repo" fetch --depth 1 https://github.com/legubiao/ocs2_ros2.git "$revision"
  git -C "$repo" checkout -q --detach FETCH_HEAD
fi
[[ "$(git -C "$repo" rev-parse HEAD)" == "$revision" ]] || { echo "Unexpected OCS2 revision" >&2; exit 1; }
patch_file="$PWD/patches/ocs2-hard-inequalities.patch"
if ! git -C "$repo" apply --reverse --check "$patch_file" 2>/dev/null; then
  git -C "$repo" apply "$patch_file"
fi
cd "$root"
export CMAKE_BUILD_PARALLEL_LEVEL="${OCS2_JOBS:-6}"
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
colcon build --base-paths "$repo/core" "$repo/mpc" --packages-up-to ocs2_sqp --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
