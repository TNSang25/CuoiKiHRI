"""RViz on the PC, namespaced TF for one TurtleBot 4.

    ros2 launch hri_bringup rviz.launch.py namespace:=/robot1
"""
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    ns = LaunchConfiguration('namespace').perform(context).strip('/')
    prefix = '/' + ns if ns else ''
    src = os.path.join(share('hri_bringup'), 'rviz', 'hri.rviz')
    # The .rviz file uses "/robot1" topics; rewrite them for the chosen namespace.
    with open(src) as f:
        content = f.read().replace('/robot1/', prefix + '/')
    out = f'/tmp/hri_{ns or "root"}.rviz'
    with open(out, 'w') as f:
        f.write(content)
    return [Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                 arguments=['-d', out],
                 remappings=[('/tf', prefix + '/tf'), ('/tf_static', prefix + '/tf_static'),
                             ('/goal_pose', prefix + '/goal_pose'),
                             ('/initialpose', prefix + '/initialpose'),
                             ('/clicked_point', prefix + '/clicked_point')])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=os.environ.get('ROBOT_NAMESPACE', '')),
        OpaqueFunction(function=setup),
    ])
