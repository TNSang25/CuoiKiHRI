#!/usr/bin/env bash
# Keyboard teleop running on the Pi (goes through cmd_vel_mux, priority over Nav2; 'e' = E-STOP).
#   bash scripts/real/teleop.bash        (asks for the Pi password unless an SSH key is set up)
set -eo pipefail
ip="${TB4_ROBOT_IP:-10.11.101.38}"
ns="${TB4_NAMESPACE:-robot1}"
exec ssh -t "ubuntu@$ip" "source ~/hri/scripts/env.sh >/dev/null && ros2 run hri_control teleop_keyboard --ros-args -r __ns:=/$ns"
