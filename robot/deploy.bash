#!/usr/bin/env bash
# Copy robot/hri to the Pi, build it there and restart the hri-robot service.
#   bash robot/deploy.bash [ubuntu@10.11.101.38]
# Asks for the Pi password (or uses your SSH key). Keeps the Pi's build/ install/ maps/.
set -eo pipefail
target="${1:-ubuntu@${TB4_ROBOT_IP:-10.11.101.38}}"
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
tar czf - -C "$here" --exclude=build --exclude=install --exclude=log hri |
  ssh "$target" 'tar xzf - -C ~ && cd ~/hri && source /opt/ros/humble/setup.bash &&
    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release &&
    sudo systemctl restart hri-robot && systemctl is-active hri-robot'
