"""TurtleBot 4 hardware on the Raspberry Pi + the cmd_vel safety mux.

    ros2 launch hri_bringup robot.launch.py            # namespace from $ROBOT_NAMESPACE
    ros2 launch hri_bringup robot.launch.py camera:=true joy:=true

Starts: turtlebot4_node (HMI/buttons/display), turtlebot4_base_node (standard),
create3_republisher, RPLIDAR, robot_state_publisher, wheel joint states,
cmd_vel_mux (the only publisher on <ns>/cmd_vel), optional OAK-D and joystick.
"""
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    ns = arg('namespace').strip('/')
    model = arg('model')
    bringup = share('hri_bringup')
    tb4_params = RewrittenYaml(
        source_file=os.path.join(share('turtlebot4_bringup'), 'config', 'turtlebot4.yaml'),
        root_key=ns, param_rewrites={}, convert_types=True)
    create3_ns = arg('create3_namespace') or ('/' + ns + '/_do_not_use' if ns else '/_do_not_use')
    xacro_file = os.path.join(share('turtlebot4_description'), 'urdf', model, 'turtlebot4.urdf.xacro')

    actions = [
        PushRosNamespace(ns),
        SetRemap('/tf', 'tf'),
        SetRemap('/tf_static', 'tf_static'),
        Node(package='turtlebot4_node', executable='turtlebot4_node', name='turtlebot4_node',
             parameters=[tb4_params, {'model': model,
                                      'power_saver': arg('power_saver') == 'true'}],
             output='screen'),
        Node(package='create3_republisher', executable='create3_republisher',
             name='create3_repub', output='screen',
             parameters=[os.path.join(bringup, 'config', 'create3_republisher.yaml'),
                         {'robot_namespace': create3_ns}]),
        Node(package='rplidar_ros', executable='rplidar_composition', name='rplidar_composition',
             output='screen',
             parameters=[{'serial_port': arg('lidar_port'), 'serial_baudrate': 115200,
                          'frame_id': 'rplidar_link', 'inverted': False,
                          'angle_compensate': True, 'auto_standby': True}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': ParameterValue(
                 Command(['xacro ', xacro_file, ' gazebo:=ignition namespace:=', ns]),
                 value_type=str)}]),
        Node(package='hri_control', executable='wheel_joint_states',
             name='joint_state_publisher', output='screen'),
        Node(package='hri_control', executable='cmd_vel_mux', name='cmd_vel_mux',
             output='screen',
             parameters=[os.path.join(bringup, 'config', 'cmd_vel_mux.yaml')]),
    ]
    if model == 'standard':
        actions.append(Node(package='turtlebot4_base', executable='turtlebot4_base_node',
                            name='turtlebot4_base_node', parameters=[tb4_params],
                            output='screen'))
    if arg('camera') == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share('turtlebot4_bringup'), 'launch', 'oakd.launch.py')),
            launch_arguments={'camera': 'oakd_pro' if model == 'standard' else 'oakd_lite'}.items()))
    if arg('joy') == 'true':
        # teleop_twist_joy output goes through the mux like everything else.
        actions.append(SetRemap('cmd_vel', 'cmd_vel_joy'))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share('turtlebot4_bringup'), 'launch', 'joy_teleop.launch.py')),
            launch_arguments={'namespace': ns}.items()))
    # GroupAction scopes the namespace/remaps to this launch file.
    return [GroupAction(actions)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=os.environ.get('ROBOT_NAMESPACE', ''),
                              description='Robot namespace, e.g. /robot1'),
        DeclareLaunchArgument('model', default_value='standard', choices=['standard', 'lite']),
        DeclareLaunchArgument('camera', default_value='false', choices=['true', 'false'],
                              description='Start the OAK-D camera'),
        DeclareLaunchArgument('joy', default_value='false', choices=['true', 'false'],
                              description='Start the TurtleBot 4 controller teleop'),
        DeclareLaunchArgument('power_saver', default_value='false', choices=['true', 'false'],
                              description='Stop lidar/camera while docked'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/RPLIDAR'),
        DeclareLaunchArgument('create3_namespace', default_value='',
                              description='Create 3 namespace (default <ns>/_do_not_use)'),
        OpaqueFunction(function=setup),
    ])
