#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source install/setup.bash
out="$1"
python3 scripts/home_nav.py --params >"$out/nav.yaml"
python3 scripts/home_nav.py &
/opt/ros/humble/lib/nav2_map_server/map_server --ros-args -p yaml_filename:="$PWD/src/hetero_sim/config/home/f1_mujoco.yaml" &
/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args -r __node:=residential_map_manager -p autostart:=true -p node_names:="['map_server']" &
exec ros2 launch nav2_bringup navigation_launch.py use_sim_time:=false use_composition:=False params_file:="$PWD/$out/nav.yaml"
