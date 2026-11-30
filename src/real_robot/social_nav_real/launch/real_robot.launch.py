"""PC side of social navigation on the real TurtleBot 4.

The Pi runs robot/hri (hri-robot service): Create 3, RPLIDAR, robot_state_publisher and
cmd_vel_mux in namespace /<namespace>, TF on /<namespace>/tf. This launch runs everything else
on the PC in the same namespace:

  scan ─► leg_tracker ─► people, scan_filtered ─► costmaps + social critics
  scan ─► slam_toolbox | map_server + amcl | static map->odom      (localization:=...)
  Nav2: controller/behavior_server ─► cmd_vel_nav ─► velocity_smoother ─► cmd_vel_nav_smoothed
        ─► cmd_vel_mux on the Pi (limits + collision guard) ─► cmd_vel ─► Create 3

The navigation parameters start from social_nav_bringup/config/nav2_turtlebot4.yaml (the
simulation tuning) and are adapted here for the real robot, Wi-Fi and the RPLIDAR.
Use scripts/real/run.bash (sets the DDS discovery environment).
"""
from pathlib import Path
import os
import uuid

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

ROBOT_RADIUS = 0.175          # TurtleBot 4 (Create 3 base)
MAX_HARDWARE_SPEED = 0.306    # m/s
TOPIC_KEYS = ('topic', 'people_topic', 'odom_topic', 'scan_topic')


def namespaced(node, ns):
    """Wall clock and absolute /<ns>/ topics everywhere in a Nav2 parameter tree.

    Absolute names are required: costmap layers resolve relative topics inside the costmap
    node's namespace (/<ns>/local_costmap/scan instead of /<ns>/scan).
    """
    if isinstance(node, dict):
        for key, value in node.items():
            if key == 'use_sim_time':
                node[key] = False
            elif key in TOPIC_KEYS and isinstance(value, str):
                node[key] = f'/{ns}/{value.lstrip("/")}'
            else:
                namespaced(value, ns)
    elif isinstance(node, list):
        for value in node:
            namespaced(value, ns)
    return node


def resolve_map(value):
    """A map YAML path, or the name of a map in social_nav_real/maps (source tree first, so maps
    saved by scripts/real/save_map.bash work without rebuilding)."""
    path = Path(value).expanduser()
    if path.suffix == '.yaml' or len(path.parts) > 1:
        if not path.is_file():
            raise FileNotFoundError(f'Map not found: {path}')
        return path.resolve()
    workspace = Path(os.environ.get('SIM_WORKSPACE', '.'))
    for folder in (workspace / 'src/real_robot/social_nav_real/maps',
                   Path(get_package_share_directory('social_nav_real')) / 'maps'):
        if (folder / f'{value}.yaml').is_file():
            return (folder / f'{value}.yaml').resolve()
    raise FileNotFoundError(f'No map named {value!r} in social_nav_real/maps')


def tune_for_real_robot(nav, arg, ns, real):
    """Adapt the simulation Nav2 parameters (0.65 m/s, perfect sensing) to the real robot."""
    max_speed = float(arg('max_speed'))
    social = arg('social').lower() in ('true', '1', 'yes')
    controller = nav['controller_server']['ros__parameters']
    follow = controller['FollowPath']

    # Motion: MPPI sampled vx_std 0.3 / wz_std 0.4 for 0.65 m/s; at 0.2 m/s that noise is wider
    # than the speed range and the command jumped between samples (jerky, turning back and forth).
    follow.update({'vx_max': max_speed, 'vx_min': -0.05, 'wz_max': 0.8,
                   'vx_std': round(max(0.08, 0.5 * max_speed), 3), 'wz_std': 0.3,
                   'temperature': 0.25, 'retry_attempt_limit': 3,
                   'transform_tolerance': 0.5})       # scans/TF arrive 50-150 ms late over Wi-Fi
    follow['SocialSpeedCritic']['max_speed'] = max_speed
    for name in ('DynamicHumanCritic', 'SocialSpeedCritic', 'PassingSideCritic'):
        follow[name]['enabled'] = social
    # Waiting for people at 0.2 m/s must not count as "Failed to make progress".
    controller['progress_checker'].update({'required_movement_radius': 0.15,
                                           'movement_time_allowance': 30.0})
    controller['failure_tolerance'] = 1.0
    nav['behavior_server']['ros__parameters']['transform_tolerance'] = 0.5
    nav['bt_navigator']['ros__parameters'].update({
        'transform_tolerance': 0.5,
        # Recoveries clear the costmaps and wait: no Spin/BackUp next to people.
        'default_nav_to_pose_bt_xml': str(real / 'config' / 'navigate_to_pose.xml')})
    nav['velocity_smoother'] = {'ros__parameters': {
        'use_sim_time': False, 'smoothing_frequency': 20.0, 'scale_velocities': False,
        'feedback': 'OPEN_LOOP', 'max_velocity': [max_speed, 0.0, 0.8],
        'min_velocity': [-0.05, 0.0, -0.8], 'max_accel': [0.25, 0.0, 1.0],
        'max_decel': [-0.4, 0.0, -1.2], 'odom_topic': 'odom', 'odom_duration': 0.1,
        'deadband_velocity': [0.0, 0.0, 0.0], 'velocity_timeout': 1.0}}

    # Gaussian around people (social_layer and DynamicHumanCritic share the shape):
    #   sigma_front = max(front_gain * v, min_sigma), widened by sigma_growth per second ahead.
    # social_scale shrinks the simulation size (1.0) for a room and a slow robot.
    scale = float(arg('social_scale'))
    if not 0.1 <= scale <= 1.5:
        raise ValueError('social_scale must be in [0.1, 1.5]')
    costmaps = ('local_costmap', 'global_costmap')
    shapes = [follow['DynamicHumanCritic']] + [
        nav[c][c]['ros__parameters']['social_layer'] for c in costmaps]
    for shape in shapes:
        shape['min_sigma'] = round(shape['min_sigma'] * scale, 3)
        shape['front_gain'] = round(shape['front_gain'] * scale, 3)
        shape['sigma_growth'] = round(0.2 * scale, 3)
        shape['still_speed'] = 0.25   # tracked speed of a standing person jitters ~0.1-0.2 m/s
    local_social = nav['local_costmap']['local_costmap']['ros__parameters']['social_layer']
    local_social['lethal_radius'] = float(arg('social_lethal_radius'))
    local_social['robot_clear_radius'] = min(local_social['robot_clear_radius'],
                                             local_social['lethal_radius'])

    # Safety zone around walls (inflation); a steeper cost_scaling_factor thins it.
    inflation_radius = float(arg('inflation_radius'))
    if not ROBOT_RADIUS < inflation_radius <= 1.0:
        raise ValueError(f'inflation_radius must be in ({ROBOT_RADIUS}, 1.0] m')
    for costmap in costmaps:
        params = nav[costmap][costmap]['ros__parameters']
        params['transform_tolerance'] = 0.5
        params['social_layer']['enabled'] = social
        params['inflation_layer'].update({'inflation_radius': inflation_radius,
                                          'cost_scaling_factor': float(arg('cost_scaling_factor'))})
        # People found by the leg tracker are removed from the scan the obstacle layers see.
        params['obstacle_layer']['scan'].update({
            'topic': f'/{ns}/scan_filtered', 'inf_is_valid': True,
            'raytrace_max_range': 6.0, 'obstacle_max_range': 5.5})
    if arg('localization') == 'odom':  # no map: rolling global costmap around the robot
        global_params = nav['global_costmap']['global_costmap']['ros__parameters']
        global_params['plugins'] = [p for p in global_params['plugins'] if p != 'static_layer']
        global_params.update({'rolling_window': True, 'width': 12, 'height': 12,
                              'track_unknown_space': False})
    return nav


def localization_nodes(arg, wall):
    localization = arg('localization')
    if localization == 'slam':
        defaults = Path(get_package_share_directory('slam_toolbox')) / 'config' / 'mapper_params_online_async.yaml'
        return [Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
            output='screen', parameters=[str(defaults), {
                **wall, 'odom_frame': 'odom', 'map_frame': 'map', 'base_frame': 'base_link',
                'scan_topic': 'scan', 'map_name': 'map', 'max_laser_range': 8.0,
                'resolution': 0.05, 'map_update_interval': 2.0, 'minimum_travel_distance': 0.2,
                'minimum_travel_heading': 0.2}])]
    if localization == 'amcl':
        x, y, yaw = (float(v) for v in arg('initial_pose').split(','))
        return [
            Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                 parameters=[{**wall, 'yaml_filename': str(resolve_map(arg('map')))}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                 parameters=[{**wall, 'base_frame_id': 'base_link', 'odom_frame_id': 'odom',
                              'global_frame_id': 'map', 'scan_topic': 'scan',
                              'robot_model_type': 'nav2_amcl::DifferentialMotionModel',
                              'laser_max_range': 8.0, 'max_beams': 60,
                              'min_particles': 500, 'max_particles': 2000,
                              'transform_tolerance': 1.0,           # Wi-Fi lag
                              'update_min_d': 0.1, 'update_min_a': 0.1,  # small corrections
                              'alpha1': 0.15, 'alpha2': 0.15, 'alpha3': 0.15, 'alpha4': 0.15,
                              'set_initial_pose': True,
                              'initial_pose': {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw}}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization', output='screen',
                 parameters=[{**wall, 'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        ]
    if localization == 'odom':
        return [Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',
                     output='log', arguments=['--frame-id', 'map', '--child-frame-id', 'odom'])]
    raise ValueError(f'localization must be slam, amcl or odom, not {localization}')


def launch_real_robot(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    common = Path(get_package_share_directory('social_nav_bringup'))
    real = Path(get_package_share_directory('social_nav_real'))
    ns = arg('namespace').strip('/')
    if not ns:
        raise ValueError('namespace must not be empty (the Pi publishes under /robotN)')
    if not 0.0 < float(arg('max_speed')) <= MAX_HARDWARE_SPEED:
        raise ValueError(f'max_speed must be in (0, {MAX_HARDWARE_SPEED}] m/s')
    run_directory = Path(arg('runtime_dir')).resolve() / 'real_robot' / uuid.uuid4().hex[:8]
    run_directory.mkdir(parents=True, exist_ok=True)
    wall = {'use_sim_time': False}

    nav_source = Path(arg('nav_params')) if arg('nav_params') else common / 'config' / 'nav2_turtlebot4.yaml'
    nav = tune_for_real_robot(namespaced(yaml.safe_load(nav_source.read_text()), ns), arg, ns, real)
    nav_params = run_directory / 'nav2_params.yaml'
    # Keys carry the namespace to match /<ns>/controller_server etc.
    nav_params.write_text(yaml.safe_dump({ns: nav}, sort_keys=False))
    nav_params = str(nav_params)

    leg_tracker = Node(package='people_tracker', executable='leg_tracker', name='leg_tracker',
                       output='screen',
                       parameters=[arg('leg_tracker_params') or str(real / 'config' / 'leg_tracker.yaml'),
                                   wall])

    nav_enabled = IfCondition(LaunchConfiguration('navigation'))
    nav_nodes = ['controller_server', 'velocity_smoother', 'planner_server', 'behavior_server',
                 'bt_navigator']
    navigation = [
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[nav_params], remappings=[('cmd_vel', 'cmd_vel_nav')], condition=nav_enabled),
        # cmd_vel_nav_smoothed is the "nav" input of cmd_vel_mux on the Pi.
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             output='screen', parameters=[nav_params],
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_nav_smoothed')],
             condition=nav_enabled),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
             parameters=[nav_params], condition=nav_enabled),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[nav_params], remappings=[('cmd_vel', 'cmd_vel_nav')],
             condition=nav_enabled),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[nav_params], condition=nav_enabled),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen', condition=nav_enabled,
             parameters=[{**wall, 'autostart': True, 'node_names': nav_nodes, 'bond_timeout': 10.0}]),
    ]

    # Shared RViz layout with every absolute topic moved under /<ns>.
    rviz_config = run_directory / 'real_robot.rviz'
    rviz_config.write_text(''.join(
        line.replace('Value: /', f'Value: /{ns}/', 1) if line.lstrip().startswith('Value: /') else line
        for line in (common / 'rviz' / 'social_nav.rviz').read_text().splitlines(keepends=True)))
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                arguments=['-d', str(rviz_config)], parameters=[wall],
                condition=IfCondition(LaunchConfiguration('rviz')))

    return [GroupAction([
        PushRosNamespace(ns),
        # The Pi publishes TF on /<ns>/tf; every PC node must read and write the same topics.
        SetRemap('/tf', f'/{ns}/tf'),
        SetRemap('/tf_static', f'/{ns}/tf_static'),
        *localization_nodes(arg, wall), leg_tracker, *navigation, rviz,
    ])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot1',
                              description='Robot namespace used by the Pi bringup'),
        DeclareLaunchArgument('localization', default_value='amcl', choices=['slam', 'amcl', 'odom'],
                              description='amcl: known map; slam: build a map while driving; '
                                          'odom: no map, identity map->odom'),
        DeclareLaunchArgument('map', default_value='room',
                              description='localization:=amcl map: a YAML path or a name in '
                                          'social_nav_real/maps'),
        DeclareLaunchArgument('initial_pose', default_value='0.0,0.0,0.0',
                              description='AMCL initial pose x,y,yaw in the map'),
        DeclareLaunchArgument('navigation', default_value='true', description='Run Nav2'),
        DeclareLaunchArgument('social', default_value='true',
                              description='false: plain MPPI baseline (people are only obstacles)'),
        DeclareLaunchArgument('max_speed', default_value='0.2',
                              description=f'Forward speed limit [m/s], at most {MAX_HARDWARE_SPEED}'),
        DeclareLaunchArgument('social_scale', default_value='0.6',
                              description='Size of the Gaussian around people vs. simulation (1.0)'),
        DeclareLaunchArgument('social_lethal_radius', default_value='0.35',
                              description='Lethal core around each person, local costmap [m] (sim 0.45)'),
        DeclareLaunchArgument('inflation_radius', default_value='0.35',
                              description='Safety zone around walls [m] (sim 0.6)'),
        DeclareLaunchArgument('cost_scaling_factor', default_value='6.0',
                              description='Wall cost decay; higher = thinner zone (sim 4.0)'),
        DeclareLaunchArgument('leg_tracker_params', default_value='',
                              description='Leg tracker YAML (default: config/leg_tracker.yaml)'),
        DeclareLaunchArgument('nav_params', default_value='',
                              description='Base Nav2 params (default: social_nav_bringup)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument('runtime_dir', default_value=os.environ.get('SIM_RUNTIME_DIR', '.runtime')),
        OpaqueFunction(function=launch_real_robot),
    ])
