# Source in every terminal:  source ~/hri/scripts/env.sh
#   On the Pi : uses /etc/turtlebot4/setup.bash (namespace, discovery server, RMW).
#   On a PC   : source ~/hri/scripts/env.sh <ROBOT_IP> [/robot1]
HRI_WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f /etc/turtlebot4/setup.bash && -z "${1:-}" ]]; then
  source /etc/turtlebot4/setup.bash            # robot (Pi)
else
  if [[ -z "${1:-}" ]]; then
    echo "usage on PC: source ${BASH_SOURCE[0]} <ROBOT_IP> [/robot1]" >&2
    return 1 2>/dev/null || exit 1
  fi
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export ROS_DOMAIN_ID=0
  export ROS_DISCOVERY_SERVER="$1:11811;"      # discovery server running on the Pi
  export ROBOT_NAMESPACE="${2:-/robot1}"
  unset ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE
fi
export ROS_SUPER_CLIENT=True                   # let ros2 CLI see the whole graph
[[ -f "$HRI_WS/install/setup.bash" ]] && source "$HRI_WS/install/setup.bash"
NS="${ROBOT_NAMESPACE:-}"
echo "hri: RMW=$RMW_IMPLEMENTATION DISCOVERY=$ROS_DISCOVERY_SERVER NS=${NS:-<none>}"
