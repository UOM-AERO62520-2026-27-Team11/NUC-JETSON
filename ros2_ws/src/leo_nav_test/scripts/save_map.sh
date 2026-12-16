#!/usr/bin/env bash
# Save the current slam_toolbox map (test 2 / test 3 evidence).
#
#   ros2 run leo_nav_test save_map.sh <name> [dir]
#
# Writes, in [dir] (default ~/leo_nav_test_results/maps):
#   <name>.pgm + <name>.yaml        occupancy grid (open with any image viewer / map_server)
#   <name>.posegraph + <name>.data  slam_toolbox pose graph (can be reloaded later)
# Run it on the machine where slam_toolbox runs (laptop in sim, NUC on the rover).

set -euo pipefail
name=${1:?usage: save_map.sh <name> [dir]}
dir=${2:-$HOME/leo_nav_test_results/maps}
mkdir -p "$dir"
base="$dir/$name"

echo "Saving occupancy grid -> $base.pgm/.yaml"
ros2 run nav2_map_server map_saver_cli -f "$base" --ros-args \
  -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0

echo "Saving pose graph -> $base.posegraph/.data"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$base'}" >/dev/null && echo "done"

ls -l "$base".*
