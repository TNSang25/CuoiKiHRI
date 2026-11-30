#!/usr/bin/env bash
# Source to talk to the real TurtleBot 4 instead of the simulation domain.
# The Pi (robot/hri, turtlebot4-setup) runs a Fast DDS discovery server on :11811, domain 0.
#   TB4_ROBOT_IP (10.11.101.38)  TB4_ROS_DOMAIN_ID (0)  TB4_NAMESPACE (robot1)
#   TB4_DISCOVERY=server|simple
export SIM_ROS_DOMAIN_ID="${TB4_ROS_DOMAIN_ID:-0}"
source "$(dirname -- "${BASH_SOURCE[0]}")/../env.bash"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
export TB4_ROBOT_IP="${TB4_ROBOT_IP:-10.11.101.38}"
export TB4_NAMESPACE="${TB4_NAMESPACE:-robot1}"
# Longer service-reply blocking time so Nav2 lifecycle calls survive Wi-Fi discovery.
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$SIM_WORKSPACE/src/real_robot/social_nav_real/config/fastdds_pc.xml}"
if [[ "${TB4_DISCOVERY:-server}" == server ]]; then
  export ROS_DISCOVERY_SERVER="${TB4_ROBOT_IP}:11811;"
  export ROS_SUPER_CLIENT=True   # see the whole graph (ros2 CLI, rqt_graph)
else
  unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
fi
