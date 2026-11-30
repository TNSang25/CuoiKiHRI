#!/usr/bin/env bash
# Save the map SLAM is building (run.bash localization:=slam): bash scripts/real/save_map.bash [name]
# -> src/real_robot/social_nav_real/maps/<name>.yaml/.pgm (+ slam_toolbox pose graph);
#    use it with: bash scripts/real/run.bash map:=<name>
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.bash" >/dev/null
name="${1:-room}"
target="$SIM_WORKSPACE/src/real_robot/social_nav_real/maps/$name"
ros2 run nav2_map_server map_saver_cli -f "$target" -t "/$TB4_NAMESPACE/map" --fmt pgm \
  --ros-args -p save_map_timeout:=20.0
timeout 20 ros2 service call "/$TB4_NAMESPACE/slam_toolbox/serialize_map" slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$target'}" >/dev/null 2>&1 || echo 'Note: pose graph not saved (map files are fine).'
echo "Saved $target.yaml"
echo "Navigate: bash scripts/real/run.bash map:=$name"
