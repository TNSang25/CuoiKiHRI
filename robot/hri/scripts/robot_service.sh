#!/usr/bin/env bash
# Manage the hri hardware service on the Pi.
#   bash scripts/robot_service.sh install    # switch from tb4-hardware/turtlebot4 to hri-robot
#   bash scripts/robot_service.sh uninstall  # back to tb4-hardware.service (old workspace)
#   bash scripts/robot_service.sh status|logs|restart
set -euo pipefail
ws="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
unit=hri-robot.service
case "${1:-status}" in
  install)
    [[ -f "$ws/install/hri_bringup/share/hri_bringup/launch/robot.launch.py" ]] ||
      { echo "Build first: cd $ws && colcon build --symlink-install" >&2; exit 1; }
    sudo cp "$ws/systemd/$unit" /etc/systemd/system/$unit
    sudo systemctl daemon-reload
    for old in tb4-hardware.service turtlebot4.service; do
      if systemctl list-unit-files "$old" >/dev/null 2>&1; then
        sudo systemctl disable --now "$old" 2>/dev/null || true
      fi
    done
    sudo systemctl enable --now $unit
    systemctl --no-pager status $unit | head -5 ;;
  uninstall)
    sudo systemctl disable --now $unit || true
    sudo rm -f /etc/systemd/system/$unit && sudo systemctl daemon-reload
    if systemctl list-unit-files tb4-hardware.service >/dev/null 2>&1; then
      sudo systemctl enable --now tb4-hardware.service
    fi ;;
  status)  systemctl --no-pager status $unit ;;
  logs)    journalctl -u $unit -n 100 --no-pager ;;
  restart) sudo systemctl restart $unit ;;
  *) sed -n 2,5p "$0"; exit 2 ;;
esac
