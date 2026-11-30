#!/usr/bin/env bash
# Simulation: bash scripts/sim/run.bash [world:=level1..level5] [social:=false] [gui:=false] ...
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../env.bash"
cd "$SIM_WORKSPACE"
if [[ ! -f install/social_nav_sim/share/social_nav_sim/package.xml ]]; then
  echo 'Build the workspace first: bash scripts/build.bash' >&2
  exit 1
fi
exec ros2 launch social_nav_sim simulation.launch.py "$@"
