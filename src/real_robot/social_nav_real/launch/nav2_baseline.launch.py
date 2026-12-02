"""Traditional Nav2 on the real TurtleBot 4, the baseline to compare with social navigation.

Same robot profile (social_nav_bringup.robot_profile), map, AMCL, MPPI tuning, behavior tree
and speed limits as real_robot.launch.py, minus everything people-specific:
  - no leg_tracker (no /people, no scan_filtered),
  - costmaps read the raw /<ns>/scan: people are ordinary LiDAR obstacles,
  - no SocialLayer, DynamicHumanCritic, SocialSpeedCritic or CrossBehindCritic.
So any difference between the two runs comes from the social components only.

    ros2 launch social_nav_real nav2_baseline.launch.py [map:=room] [max_speed:=0.2]
    (or bash scripts/real/run_baseline.bash)
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from social_nav_bringup.robot_profile import ARGUMENTS

# Arguments passed through unchanged to real_robot.launch.py (same defaults there).
FORWARDED = {
    'namespace': ('robot1', 'Robot namespace used by the Pi bringup'),
    'localization': ('amcl', 'amcl | slam | odom'),
    'map': ('room', 'Map name in social_nav_real/maps or a YAML path'),
    'initial_pose': ('0.0,0.0,0.0', 'AMCL initial pose x,y,yaw'),
    'rviz': ('true', 'Open RViz'),
    **{name: ARGUMENTS[name] for name in ('max_speed', 'inflation_radius', 'cost_scaling_factor')},
}


def generate_launch_description():
    real_robot = Path(get_package_share_directory('social_nav_real')) / 'launch' / 'real_robot.launch.py'
    arguments = {name: LaunchConfiguration(name) for name in FORWARDED}
    arguments.update({'people': 'none', 'social': 'false'})
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=text)
         for name, (default, text) in FORWARDED.items()]
        + [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(real_robot)),
                                    launch_arguments=arguments.items())])
