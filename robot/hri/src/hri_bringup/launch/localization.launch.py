"""AMCL localization on a saved map (map_server + amcl + lifecycle manager).

    ros2 launch hri_bringup localization.launch.py map:=$HOME/hri/maps/room.yaml
    ros2 launch hri_bringup localization.launch.py map:=... nav2:=true

Set the initial pose with RViz "2D Pose Estimate" (topic <ns>/initialpose) or
`send_goal ... --init X Y YAW`.
"""
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    ns = arg('namespace').strip('/')
    map_yaml = os.path.abspath(os.path.expanduser(arg('map')))
    if not os.path.isfile(map_yaml):
        raise RuntimeError(f'map:= must point to an existing map .yaml (got "{map_yaml}")')
    sim = arg('use_sim_time') == 'true'
    params = RewrittenYaml(source_file=arg('localization_params'), root_key=ns,
                           param_rewrites={'yaml_filename': map_yaml}, convert_types=True)
    remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    actions = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             namespace=ns, output='screen', parameters=[params, {'use_sim_time': sim}],
             remappings=remaps),
        Node(package='nav2_amcl', executable='amcl', name='amcl', namespace=ns, output='screen',
             parameters=[params, {'use_sim_time': sim}], remappings=remaps),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', namespace=ns, output='screen',
             parameters=[{'use_sim_time': sim, 'autostart': True, 'bond_timeout': 10.0,
                          'node_names': ['map_server', 'amcl']}]),
    ]
    if arg('nav2') == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('hri_bringup'), 'launch', 'nav2.launch.py')),
            launch_arguments={'namespace': ns, 'use_sim_time': arg('use_sim_time')}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=os.environ.get('ROBOT_NAMESPACE', '')),
        DeclareLaunchArgument('map', description='Full path to the map .yaml'),
        DeclareLaunchArgument('localization_params', default_value=os.path.join(
            share('hri_bringup'), 'config', 'localization.yaml')),
        DeclareLaunchArgument('nav2', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
