"""Nav2 navigation servers for TurtleBot 4 (needs SLAM or localization running).

Velocity path: controller/behaviors -> cmd_vel_nav -> velocity_smoother
-> cmd_vel_nav_smoothed -> cmd_vel_mux (limits + collision guard) -> cmd_vel.

    ros2 launch hri_bringup nav2.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

NODES = [
    # (package, executable, name, extra remappings)
    ('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_smoother', 'smoother_server', 'smoother_server', []),
    ('nav2_planner', 'planner_server', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', []),
    ('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower', []),
    ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
     [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_nav_smoothed')]),
]


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    ns = arg('namespace').strip('/')
    sim = arg('use_sim_time') == 'true'
    params = RewrittenYaml(source_file=arg('nav2_params'), root_key=ns,
                           param_rewrites={}, convert_types=True)
    base_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    actions = [
        Node(package=pkg, executable=exe, name=name, namespace=ns, output='screen',
             respawn=True, respawn_delay=2.0,
             parameters=[params, {'use_sim_time': sim}],
             remappings=base_remaps + remaps)
        for pkg, exe, name, remaps in NODES
    ]
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', namespace=ns, output='screen',
        parameters=[{'use_sim_time': sim, 'autostart': True, 'bond_timeout': 10.0,
                     'node_names': [n[2] for n in NODES]}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=os.environ.get('ROBOT_NAMESPACE', '')),
        DeclareLaunchArgument('nav2_params',
                              default_value=os.path.join(share('hri_bringup'), 'config', 'nav2.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
