#!/usr/bin/env bash
# Real robot, PC side: bash scripts/real/run.bash [localization:=amcl|slam|odom] [map:=room] [...]
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.bash"
cd "$SIM_WORKSPACE"
ros2 daemon stop >/dev/null 2>&1 || true   # the daemon keeps old discovery settings
exec ros2 launch social_nav_real real_robot.launch.py "namespace:=$TB4_NAMESPACE" "$@"
