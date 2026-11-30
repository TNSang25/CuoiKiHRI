"""Online SLAM (slam_toolbox, async) for TurtleBot 4. Runs on the Pi or a PC.

    ros2 launch hri_bringup slam.launch.py                 # mapping, drive with teleop
    ros2 launch hri_bringup slam.launch.py nav2:=true      # + Nav2 goals while mapping
    ros2 run hri_control save_map ~/hri/maps/room --ros-args -r __ns:=/robot1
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
    params = RewrittenYaml(source_file=arg('slam_params'), root_key=ns,
                           param_rewrites={}, convert_types=True)
    overrides = {'use_sim_time': arg('use_sim_time') == 'true'}
    if arg('map_file'):  # continue mapping from a serialized pose graph (no .posegraph suffix)
        overrides.update({'map_file_name': arg('map_file'), 'map_start_at_dock': True})
    actions = [Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node' if arg('sync') == 'true' else 'async_slam_toolbox_node',
        name='slam_toolbox', namespace=ns, output='screen',
        parameters=[params, overrides],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), ('/scan', 'scan'),
                    ('/map', 'map'), ('/map_metadata', 'map_metadata')])]
    if arg('nav2') == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('hri_bringup'), 'launch', 'nav2.launch.py')),
            launch_arguments={'namespace': ns, 'use_sim_time': arg('use_sim_time')}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=os.environ.get('ROBOT_NAMESPACE', '')),
        DeclareLaunchArgument('slam_params',
                              default_value=os.path.join(share('hri_bringup'), 'config', 'slam.yaml')),
        DeclareLaunchArgument('sync', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('nav2', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('map_file', default_value='',
                              description='Pose graph to continue from (path without extension)'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
