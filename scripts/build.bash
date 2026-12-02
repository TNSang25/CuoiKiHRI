#!/usr/bin/env bash
set -eo pipefail
export SIM_SKIP_OVERLAY=1
source "$(dirname -- "${BASH_SOURCE[0]}")/env.bash"
unset SIM_SKIP_OVERLAY
cd "$SIM_WORKSPACE"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
export MAKEFLAGS="${MAKEFLAGS:--j2}"
# robot/hri is the Pi workspace (COLCON_IGNORE); its cmd_vel_mux (speed limits + scan collision
# guard) is also built here so the simulation drives the robot through the same gate.
colcon build --symlink-install --base-paths src robot/hri/src/hri_control --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF "$@"
