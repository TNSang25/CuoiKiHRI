"""Launch a social-navigation level: people, TurtleBot 4, Nav2, people perception and RViz."""
from pathlib import Path
import os
import re
import subprocess
import sys
import uuid
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from social_nav_bringup import robot_profile
from social_nav_bringup.robot_profile import ROBOT_RADIUS

SIM_DEFAULTS = {'max_speed': '0.5'}   # overrides of the shared profile defaults



def turtlebot4_model(urdf, x, y, yaw, run_directory):
    """Convert the TurtleBot 4 URDF to an SDF <model name="robot"> placed at the level start."""
    def to_file(match):
        return f'file://{get_package_share_directory(match.group(1))}/'
    gazebo_urdf = run_directory / 'turtlebot4.urdf'
    gazebo_urdf.write_text(re.sub(r'package://([A-Za-z0-9_]+)/', to_file, urdf))
    sdf = subprocess.run(['gz', 'sdf', '-p', str(gazebo_urdf)], check=True,
                         capture_output=True, text=True).stdout
    model = ET.fromstring(sdf).find('model')
    model.set('name', 'robot')
    pose = model.find('pose') if model.find('pose') is not None else ET.SubElement(model, 'pose')
    pose.text = f'{x} {y} 0.0 0 0 {yaw}'
    return model


ABLATION_COMPONENTS = ('social_layer', 'DynamicHumanCritic', 'SocialSpeedCritic', 'CrossBehindCritic')
# social_mppi: the proposed method. Baselines on the same robot, perception and profile:
#   mppi      plain MPPI, people are ordinary obstacles in the raw scan
#   proxemic  plain MPPI + proxemic costmap layer (Lu, Hershberger & Smart 2014): a velocity-
#             elongated Gaussian at each person's current position, no prediction, no critics
#   orca      ORCA among tracked people (van den Berg et al. 2011), social_nav_baselines
#   teb       TEB (Roesmann et al.) with people as dynamic obstacles (constant velocity)
#   mp_teb    MP-TEB (Canh, HoangVan & Chong, ICCAS 2024): TEB + Social GAN predictions of people
#             + priority-side term (patched TEB in src/third_party)
METHODS = ('social_mppi', 'mppi', 'proxemic', 'orca', 'teb', 'mp_teb')


def configure_method(nav, method, max_speed):
    """Turn the social_mppi parameters (already profiled) into a baseline's parameters."""
    if method == 'social_mppi':
        return
    follow = nav['controller_server']['ros__parameters']['FollowPath']
    for critic in ('DynamicHumanCritic', 'SocialSpeedCritic', 'CrossBehindCritic'):
        follow[critic]['enabled'] = False
    local = nav['local_costmap']['local_costmap']['ros__parameters']
    for costmap in ('local_costmap', 'global_costmap'):
        nav[costmap][costmap]['ros__parameters']['social_layer']['enabled'] = False
    if method in ('mppi', 'proxemic'):
        # People stay in the obstacle layers as lidar points.
        for costmap in ('local_costmap', 'global_costmap'):
            nav[costmap][costmap]['ros__parameters']['obstacle_layer']['scan']['topic'] = '/scan'
    if method == 'proxemic':
        layer = local['social_layer']
        layer.update({'enabled': True, 'prediction_horizon': 0.0, 'lethal_radius': 0.0,
                      'robot_clear_radius': 0.0})
    if method == 'orca':
        # People come from /people (the obstacle layers keep the people-free scan); the costmap
        # only guards against walls and furniture.
        nav['controller_server']['ros__parameters']['FollowPath'] = {
            'plugin': 'social_nav_baselines::OrcaController', 'max_speed': max_speed,
            'max_angular': follow['wz_max'], 'robot_radius': ROBOT_RADIUS, 'safety_margin': 0.1,
            'time_horizon': 2.0, 'responsibility': 0.5, 'lookahead': 0.6, 'people_topic': '/people'}
    if method in ('teb', 'mp_teb'):
        # People arrive as dynamic obstacles on /obstacles (people_obstacles); the costmap keeps
        # the people-free scan for walls and furniture. Limits match the shared profile.
        smoother = nav['velocity_smoother']['ros__parameters']
        nav['controller_server']['ros__parameters']['FollowPath'] = {
            'plugin': 'teb_local_planner::TebLocalPlannerROS',
            'odom_topic': 'odom', 'map_frame': 'odom',
            'max_vel_x': max_speed, 'max_vel_x_backwards': 0.05, 'max_vel_theta': follow['wz_max'],
            'acc_lim_x': smoother['max_accel'][0], 'acc_lim_theta': smoother['max_accel'][2],
            'footprint_model.type': 'circular', 'footprint_model.radius': ROBOT_RADIUS,
            'min_obstacle_dist': 0.1, 'inflation_dist': 0.35,
            'include_costmap_obstacles': True, 'include_dynamic_obstacles': True,
            'dynamic_obstacle_inflation_dist': 0.6, 'costmap_converter_plugin': '',
            'max_global_plan_lookahead_dist': 3.0, 'free_goal_vel': False,
            'weight_priority_side': 10.0 if method == 'mp_teb' else 0.0,
            'priority_side_distance': 2.0}


def disable_components(nav, names):
    """Ablation: switch off individual social components (comma-separated names)."""
    follow = nav['controller_server']['ros__parameters']['FollowPath']
    for name in filter(None, (n.strip() for n in names.split(','))):
        if name not in ABLATION_COMPONENTS:
            raise ValueError(f'disable: unknown component {name!r}; use {", ".join(ABLATION_COMPONENTS)}')
        if name == 'social_layer':
            for costmap in ('local_costmap', 'global_costmap'):
                nav[costmap][costmap]['ros__parameters']['social_layer']['enabled'] = False
        else:
            follow[name]['enabled'] = False


def apply_overrides(nav, text):
    """`a.b.c=value;...` paths into the Nav2 parameter tree (`ros__parameters` is implied after
    the node name), e.g. FollowPath on the controller: controller_server.FollowPath.vx_std=0.4.
    Values are parsed as YAML. Used for parameter sweeps."""
    for item in filter(None, (part.strip() for part in text.split(';'))):
        path, value = item.split('=', 1)
        keys = path.strip().split('.')
        node = nav[keys[0]]
        if keys[0] in ('local_costmap', 'global_costmap'):
            node = node[keys[0]]
        node = node['ros__parameters']
        for key in keys[1:-1]:
            node = node[key]
        if keys[-1] not in node:
            raise KeyError(f'nav_overrides: unknown parameter {path}')
        node[keys[-1]] = yaml.safe_load(value)


def launch_simulation(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    assets = Path(get_package_share_directory('social_nav_levels'))
    bringup = Path(get_package_share_directory('social_nav_bringup'))
    description = Path(get_package_share_directory('tb4_classic_description'))
    world_name = arg('world')
    scenario = Path(arg('scenario')) if arg('scenario') else assets / 'scenarios' / f'agents_{world_name}.yaml'
    scenario_data = yaml.safe_load(scenario.read_text())
    configuration = scenario_data['agent_loader']['ros__parameters']
    level = (scenario_data.get('level') or {}).get('ros__parameters', {})
    robot_x, robot_y, robot_yaw = (list(level.get('robot_start', [])) + [0.0, 0.0, 0.0])[:3]
    agents = configuration['agents']
    if not agents:
        raise ValueError('The scenario must contain at least one agent')
    ids = [configuration[name]['id'] for name in agents]
    if len(ids) != len(set(ids)):
        raise ValueError('Agent IDs must be unique')
    tree_directory = Path(arg('behavior_tree_directory')) if arg('behavior_tree_directory') else assets / 'behavior_trees'
    base_name = configuration['yaml_base_name']
    for agent_id in ids:
        tree_file = tree_directory / f'{base_name}__agent_{agent_id}_bt.xml'
        if not tree_file.is_file():
            raise FileNotFoundError(f'Missing behavior tree: {tree_file}')
    humans_yield = arg('humans_yield').lower() in ('true', '1', 'yes')

    # ---------------------------------------------------------------- world with the robot inside
    runtime = Path(arg('runtime_dir')).resolve()
    run_directory = runtime / 'worlds' / uuid.uuid4().hex[:8]
    run_directory.mkdir(parents=True, exist_ok=True)
    generated = run_directory / 'generatedWorld.world'
    world_file = Path(arg('world_file')) if arg('world_file') else assets / 'worlds' / f'{world_name}.world'
    world_tree = ET.parse(world_file)
    world = world_tree.getroot().find('world')
    world.find('physics/max_step_size').text = '0.005'
    world.find('physics/real_time_update_rate').text = '200'
    robot_urdf = (description / 'urdf' / 'turtlebot4_classic.urdf').read_text()
    world.append(turtlebot4_model(robot_urdf, robot_x, robot_y, robot_yaw, run_directory))
    base_world = run_directory / f'{world_name}.world'
    world_tree.write(base_world, encoding='utf-8', xml_declaration=True)

    # ---------------------------------------------------------------- people
    # People sense static obstacles through Gazebo models; ignore the floor, each other's
    # collision bodies (they already avoid each other socially) and, unless they yield,
    # the robot: then only the robot is responsible for avoiding them.
    ignored = ['ground_plane'] + [f'{name}_body' for name in agents] + ([] if humans_yield else ['robot'])
    loader = Node(package='human_agents', executable='agent_loader', name='agent_loader',
                  output='screen', parameters=[str(scenario)])
    generator = Node(
        package='human_gazebo', executable='world_generator', output='screen',
        parameters=[{
            'base_world': str(base_world), 'robot_name': 'robot', 'robot_radius': ROBOT_RADIUS,
            'use_gazebo_obs': True, 'use_collision': True, 'update_rate': 20.0,
            'global_frame_to_publish': 'map', 'use_navgoal_to_start': False,
            'ignore_models': ' '.join(ignored),
        }])
    controller = Node(
        package='human_agents', executable='agent_controller', output='screen',
        parameters=[{'use_sim_time': True, 'behavior_tree_directory': str(tree_directory),
                     'stuck_goal_timeout': float(arg('stuck_goal_timeout')),
                     'humans_yield_to_robot': humans_yield}])
    server = ExecuteProcess(
        cmd=['gzserver', '--verbose', str(generated),
             '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'],
        output='screen')
    client = ExecuteProcess(cmd=['gzclient'], output='screen',
                            condition=IfCondition(LaunchConfiguration('gui')))
    wait_script = Path(get_package_prefix('social_nav_sim')) / 'lib/social_nav_sim/wait_world'
    ready = ExecuteProcess(cmd=[sys.executable, str(wait_script), str(generated), str(len(agents))],
                           output='screen')

    # ---------------------------------------------------------------- robot + navigation
    robot_state = Node(package='robot_state_publisher', executable='robot_state_publisher',
                       output='log', parameters=[{'robot_description': robot_urdf, 'use_sim_time': True}])
    # Ground-truth odometry is expressed in the Gazebo world frame, which is the map frame.
    map_to_odom = Node(package='tf2_ros', executable='static_transform_publisher', output='log',
                       arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
                       parameters=[{'use_sim_time': True}])
    map_file = assets / 'maps' / f'{world_name}.yaml'
    map_server = Node(package='nav2_map_server', executable='map_server', name='map_server',
                      output='screen', parameters=[{'yaml_filename': str(map_file), 'use_sim_time': True}])
    map_lifecycle = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                         name='map_lifecycle', output='screen',
                         parameters=[{'autostart': True, 'node_names': ['map_server'], 'use_sim_time': True}])
    nav_enabled = IfCondition(LaunchConfiguration('navigation'))
    social = robot_profile.is_true(arg('social'))
    nav_source = Path(arg('nav_params')) if arg('nav_params') else bringup / 'config' / 'nav2_turtlebot4.yaml'
    # Same TurtleBot 4 profile as the real robot (speed, MPPI sampling, smoother, personal-space
    # size, inflation, recoveries). Methods that handle people as moving agents read the
    # people-free scan (people removed by the leg tracker or, with ground truth, the adapter);
    # plain MPPI and the proxemic baseline keep people as ordinary obstacles in the raw scan.
    people_source = arg('people_source')
    nav_config = robot_profile.apply(
        yaml.safe_load(nav_source.read_text()), arg, use_sim_time=True, scan_topic='/scan',
        people_free_scan='/scan_filtered')   # leg tracker or ground-truth adapter
    disable_components(nav_config, arg('disable'))
    method = arg('method')
    if method not in METHODS:
        raise ValueError(f'method must be one of {", ".join(METHODS)}, not {method}')
    if not social and method == 'social_mppi':
        method = 'mppi'   # social:=false is the plain MPPI baseline
    configure_method(nav_config, method, float(arg('max_speed')))
    apply_overrides(nav_config, arg('nav_overrides'))
    # Single source of /people for the navigation stack: simulator ground truth or the
    # LiDAR leg tracker (same message, so the social layer and critic are unchanged).
    if people_source == 'leg_tracker':
        people_adapter = Node(package='people_tracker', executable='leg_tracker', output='log',
                              parameters=[str(robot_profile.config_path('leg_tracker.yaml')),
                                          {'use_sim_time': True}])
    elif people_source == 'ground_truth':
        # Same outputs as the leg tracker (/people, /scan_filtered) from the simulator's people.
        people_adapter = Node(package='people_tracker', executable='people_adapter', output='log',
                              parameters=[{'use_sim_time': True}])
    else:
        raise ValueError(f'people_source must be ground_truth or leg_tracker, not {people_source}')
    nav_nodes = ['controller_server', 'velocity_smoother', 'planner_server', 'behavior_server',
                 'bt_navigator']
    teb_bridge = []
    if method in ('teb', 'mp_teb'):
        teb_bridge = [Node(package='social_nav_baselines', executable='people_obstacles', output='log',
                           parameters=[{'use_sim_time': True,
                                        'mode': 'sgan' if method == 'mp_teb' else 'constant_velocity'}])]
    nav_params = str(run_directory / 'nav2_params.yaml')
    Path(nav_params).write_text(yaml.safe_dump(nav_config, sort_keys=False))
    # The real robot's velocity gate (robot/hri cmd_vel_mux on the Pi): speed limits and the
    # scan collision guard that slows and stops the base in front of close obstacles.
    mux_config = Path(os.environ.get('SIM_WORKSPACE', '.')) / 'robot/hri/src/hri_bringup/config/cmd_vel_mux.yaml'
    if not mux_config.is_file():
        raise FileNotFoundError(f'cmd_vel_mux parameters not found: {mux_config} (source scripts/env.bash)')
    navigation = [
        # Same chain as the real robot: controller -> cmd_vel_nav -> velocity smoother
        # (acceleration limits) -> cmd_vel_nav_smoothed -> cmd_vel_mux (guard) -> cmd_vel.
        Node(package='nav2_controller', executable='controller_server', output='log',
             parameters=[nav_params], remappings=[('cmd_vel', 'cmd_vel_nav')], condition=nav_enabled),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             output='log', parameters=[nav_params],
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_nav_smoothed')],
             condition=nav_enabled),
        Node(package='hri_control', executable='cmd_vel_mux', name='cmd_vel_mux', output='log',
             parameters=[str(mux_config), {'use_sim_time': True,
                                           'max_linear': max(float(arg('max_speed')), 0.3)}],
             condition=nav_enabled),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='log',
             parameters=[nav_params], condition=nav_enabled),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', output='log',
             parameters=[nav_params], remappings=[('cmd_vel', 'cmd_vel_nav')], condition=nav_enabled),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='log',
             parameters=[nav_params], condition=nav_enabled),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen', condition=nav_enabled,
             parameters=[{'autostart': True, 'node_names': nav_nodes, 'use_sim_time': True,
                          'bond_timeout': 10.0}]),
    ]
    mission = Node(
        package='social_nav_sim', executable='robot_mission', output='screen',
        arguments=['--scenario', str(scenario), '--level', world_name,
                   '--robot-radius', str(ROBOT_RADIUS), '--humans-yield', str(humans_yield).lower(),
                   '--method', method,
                   '--mission-timeout', arg('mission_timeout'), '--people-source', people_source,
                   '--start-delay', arg('start_delay')]
                  + (['--profile', '--controller-frequency',
                      str(nav_config['controller_server']['ros__parameters']['controller_frequency'])]
                     if robot_profile.is_true(arg('profile')) else [])
                  + (['--output', arg('result_file')] if arg('result_file') else []),
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('auto_start')) if arg('navigation').lower() == 'true'
        else IfCondition('false'))

    # ---------------------------------------------------------------- visualisation
    rviz_enabled = IfCondition(LaunchConfiguration('rviz'))
    markers = Node(package='social_nav_sim', executable='human_markers', output='screen',
                   arguments=['--scenario', str(scenario), '--robot-radius', str(ROBOT_RADIUS)],
                   condition=rviz_enabled)
    map_meta = yaml.safe_load(map_file.read_text())
    map_header = (assets / 'maps' / map_meta['image']).read_bytes().split(b'\n', 3)
    map_w, map_h = (int(v) for v in map_header[2].split())
    centre_x = map_meta['origin'][0] + map_w * map_meta['resolution'] / 2
    centre_y = map_meta['origin'][1] + map_h * map_meta['resolution'] / 2
    rviz_config = run_directory / 'simulation.rviz'
    rviz_config.write_text((bringup / 'rviz/social_nav.rviz').read_text()
                           .replace('      X: 0\n', f'      X: {centre_x:.2f}\n', 1)
                           .replace('      Y: 0\n', f'      Y: {centre_y:.2f}\n', 1))
    rviz = Node(package='rviz2', executable='rviz2', output='log', condition=rviz_enabled,
                arguments=['-d', str(rviz_config)], parameters=[{'use_sim_time': True}])

    def start_gazebo(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='World generation failed'))]
        return [server, client, *navigation, mission]

    return [
        RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=start_gazebo)),
        RegisterEventHandler(OnProcessExit(target_action=server,
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo server stopped'))])),
        RegisterEventHandler(OnProcessExit(target_action=client,
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo window closed'))])),
        RegisterEventHandler(OnProcessExit(target_action=controller,
            on_exit=[EmitEvent(event=Shutdown(reason='People controller stopped'))])),
        loader, generator, controller, ready, robot_state, map_to_odom, people_adapter, *teb_bridge,
        map_server, map_lifecycle, markers, rviz,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='level1',
                              choices=[f'level{n}' for n in range(1, 7)],
                              description='Social navigation level 1 (easy) .. 5 (hard)'),
        DeclareLaunchArgument('scenario', default_value='', description='Optional scenario YAML path'),
        DeclareLaunchArgument('world_file', default_value='',
                              description='Optional Gazebo world replacing the level world (same layout)'),
        DeclareLaunchArgument('behavior_tree_directory', default_value=''),
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo client'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz with map, people and robot'),
        DeclareLaunchArgument('navigation', default_value='true', description='Run Nav2 for the TurtleBot 4'),
        DeclareLaunchArgument('auto_start', default_value='true',
                              description='Send the level GOAL to Nav2 automatically and log the run'),
        DeclareLaunchArgument('nav_params', default_value='', description='Optional Nav2 params YAML'),
        # TurtleBot 4 profile shared with the real robot (max_speed, social, social_scale, ...).
        # The simulated robot may exceed the real base's 0.306 m/s.
        *[DeclareLaunchArgument(name, default_value=SIM_DEFAULTS.get(name, default), description=text)
          for name, (default, text) in robot_profile.ARGUMENTS.items()],
        DeclareLaunchArgument('method', default_value='social_mppi', choices=list(METHODS),
                              description='social_mppi (proposed) or a baseline: mppi, proxemic, orca, teb, mp_teb'),
        DeclareLaunchArgument('disable', default_value='',
                              description='Ablation: comma-separated components to switch off: '
                                          + ', '.join(ABLATION_COMPONENTS)),
        DeclareLaunchArgument('nav_overrides', default_value='',
                              description='Parameter sweep: "node.path.param=value;..." '
                                          '(e.g. controller_server.FollowPath.vx_std=0.4)'),
        DeclareLaunchArgument('profile', default_value='false',
                              description='robot_mission also measures controller rate, /people '
                                          'latency and CPU (run one simulation at a time)'),
        DeclareLaunchArgument('start_delay', default_value='3.0',
                              description='Wall seconds between Nav2 ready and sending the goal'),
        DeclareLaunchArgument('result_file', default_value='',
                              description='robot_mission result JSON (default: $SIM_RESULTS_DIR)'),
        DeclareLaunchArgument('mission_timeout', default_value='300',
                              description='Simulated-run limit for robot_mission [s]'),
        DeclareLaunchArgument('people_source', default_value='leg_tracker',
                              choices=['ground_truth', 'leg_tracker'],
                              description='Where /people comes from: simulator or LiDAR leg tracker'),
        DeclareLaunchArgument('humans_yield', default_value='false',
                              description='true: people also step aside for the robot; '
                                          'false: only the robot avoids (people ignore it)'),
        DeclareLaunchArgument('stuck_goal_timeout', default_value='8.0',
                              description='Seconds without progress before a person skips a goal'),
        DeclareLaunchArgument('runtime_dir', default_value=os.environ.get('SIM_RUNTIME_DIR', '.runtime')),
        OpaqueFunction(function=launch_simulation),
    ])
