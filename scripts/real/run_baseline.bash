#!/usr/bin/env bash
# Real robot, traditional Nav2 baseline (no leg_tracker, people = plain LiDAR obstacles):
#   bash scripts/real/run_baseline.bash [map:=room] [max_speed:=0.2] [...]
# Compare with the social version: bash scripts/real/run.bash (same map, goals and speed).
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.bash"
cd "$SIM_WORKSPACE"
ros2 daemon stop >/dev/null 2>&1 || true   # the daemon keeps old discovery settings
exec ros2 launch social_nav_real nav2_baseline.launch.py "namespace:=$TB4_NAMESPACE" "$@"
