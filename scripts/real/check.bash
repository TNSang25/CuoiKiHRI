#!/usr/bin/env bash
# Connection / pipeline check for the real robot: bash scripts/real/check.bash [--seconds 20]
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.bash"
echo "Robot ${TB4_ROBOT_IP} /${TB4_NAMESPACE}, ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, discovery=${ROS_DISCOVERY_SERVER:-multicast}"
ping -c 2 -W 2 "$TB4_ROBOT_IP" >/dev/null && echo '[ OK ] ping' || { echo '[FAIL] ping'; exit 1; }
ros2 daemon stop >/dev/null 2>&1 || true
exec ros2 run social_nav_real check_robot --namespace "$TB4_NAMESPACE" "$@"
