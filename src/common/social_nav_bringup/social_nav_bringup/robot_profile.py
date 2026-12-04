"""TurtleBot 4 navigation profile shared by the simulation and the real robot.

nav2_turtlebot4.yaml holds the method (MPPI + social layer + social critics). `apply` adapts
it to the TurtleBot 4 as driven on the real robot: low speed, gentle acceleration, smaller
personal space, thin wall inflation and recoveries that never move the robot. The simulation
applies the same profile so both run the same algorithm with the same parameters.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

ROBOT_RADIUS = 0.175          # TurtleBot 4 (Create 3 base)
MAX_HARDWARE_SPEED = 0.306    # m/s

# Launch-argument defaults (name: (default, description)), declared by both launch files.
ARGUMENTS = {
    'max_speed': ('0.2', f'Forward speed limit [m/s], at most {MAX_HARDWARE_SPEED} on the robot'),
    'social': ('true', 'false: plain MPPI baseline (people are only obstacles)'),
    'social_scale': ('0.6', 'Size of the Gaussian around people (1.0 = nav2_turtlebot4.yaml)'),
    'social_lethal_radius': ('0.35', 'Lethal core around each person, local costmap [m]'),
    'inflation_radius': ('0.35', 'Safety zone around walls [m]'),
    'cost_scaling_factor': ('6.0', 'Wall cost decay; higher = thinner zone'),
    'predictive_replan': ('true', 'Global planner avoids the predicted path of each person '
                                  '(re-plans behind crossing people); false: people-blind global path'),
    'replan_rate': ('10.0', 'Global path re-planning rate [Hz] (Nav2 default 1 Hz)'),
}

# Global replanning around predicted people (predictive_replan): the band each walking person
# will sweep in the next PREDICTION_HORIZON seconds gets a soft core of half-width
# PREDICTION_CORE_RADIUS, so NavFn routes behind a crossing person instead of across their way.
# (A lethal 4 s band was tried and did worse in simulation: it often left no path at all.)
PREDICTION_HORIZON = 3.0       # s
PREDICTION_CORE_RADIUS = 0.4   # m
MAX_GLOBAL_COSTMAP_RATE = 10.0  # Hz; the global costmap follows replan_rate up to this


def behavior_tree(rate):
    """navigate_to_pose.xml with the global path re-planned at `rate` Hz (a generated copy)."""
    import tempfile
    source = config_path('navigate_to_pose.xml').read_text()
    marker = '<RateController hz="4.0">'
    if marker not in source:
        raise ValueError(f'navigate_to_pose.xml must contain {marker}')
    folder = Path(tempfile.gettempdir()) / 'social_nav_bt'
    folder.mkdir(parents=True, exist_ok=True)
    target = folder / f'navigate_to_pose_{rate:g}hz.xml'
    target.write_text(source.replace(marker, f'<RateController hz="{rate:g}">'))
    return target


def config_path(name):
    """A file in social_nav_bringup/config."""
    return Path(get_package_share_directory('social_nav_bringup')) / 'config' / name


def is_true(value):
    return str(value).lower() in ('true', '1', 'yes')


def apply(nav, arg, scan_topic, use_sim_time, people_free_scan=None):
    """Adapt the Nav2 parameter tree `nav` in place and return it.

    `arg(name)` returns a launch argument (string). The obstacle layers read `people_free_scan`
    (the leg tracker's scan with tracked people removed) only when the social components are on,
    since they then handle people with position and velocity; the baseline (social:=false) reads
    the raw `scan_topic`, so people stay ordinary lidar obstacles instead of becoming invisible.
    """
    max_speed = float(arg('max_speed'))
    social = is_true(arg('social'))
    controller = nav['controller_server']['ros__parameters']
    follow = controller['FollowPath']

    # Turn rate and acceleration limits were tuned on the robot (<= 0.306 m/s). A faster
    # simulated robot needs proportionally harder braking and faster turns, or it cannot dodge
    # a person in time (0.4 m/s^2 takes 1.25 s to stop from 0.5 m/s).
    boost = max(1.0, max_speed / MAX_HARDWARE_SPEED)
    wz_max = round(0.8 * boost, 2)
    accel, decel = round(0.25 * boost, 2), round(0.4 * boost, 2)

    # Motion: MPPI sampled vx_std 0.3 / wz_std 0.4 for 0.65 m/s; at 0.2 m/s that noise is wider
    # than the speed range and the command jumped between samples (jerky, turning back and forth).
    follow.update({'vx_max': max_speed, 'vx_min': -0.05, 'wz_max': wz_max,
                   'vx_std': round(max(0.08, 0.5 * max_speed), 3), 'wz_std': 0.3,
                   'temperature': 0.25, 'retry_attempt_limit': 3,
                   'transform_tolerance': 0.5})       # scans/TF arrive 50-150 ms late over Wi-Fi
    # MPPI only sees prune_distance of the global path. Shorter than its rollouts (horizon x
    # speed) and the path-following critics make it slow down until the rollouts end on the
    # path: 1.7 m capped a 0.5 m/s robot at ~1.7 / 4.5 = 0.38 m/s.
    horizon = follow['time_steps'] * follow['model_dt']
    follow['prune_distance'] = round(max(1.7, 1.3 * horizon * max_speed), 2)
    follow['SocialSpeedCritic']['max_speed'] = max_speed
    for name in ('DynamicHumanCritic', 'SocialSpeedCritic', 'CrossBehindCritic'):
        follow[name]['enabled'] = social
    # Waiting for people at 0.2 m/s must not count as "Failed to make progress".
    controller['progress_checker'].update({'required_movement_radius': 0.15,
                                           'movement_time_allowance': 30.0})
    controller['failure_tolerance'] = 1.0
    nav['behavior_server']['ros__parameters']['transform_tolerance'] = 0.5
    replan_rate = float(arg('replan_rate'))
    if not 0.5 <= replan_rate <= 20.0:
        raise ValueError('replan_rate must be in [0.5, 20] Hz')
    nav['bt_navigator']['ros__parameters'].update({
        'transform_tolerance': 0.5,
        # Recoveries clear the costmaps and wait: no Spin/BackUp next to people. The global path
        # is re-planned at replan_rate so it follows the people's predicted paths at once.
        'default_nav_to_pose_bt_xml': str(behavior_tree(replan_rate))})
    nav['planner_server']['ros__parameters']['expected_planner_frequency'] = replan_rate
    nav['velocity_smoother'] = {'ros__parameters': {
        'use_sim_time': use_sim_time, 'smoothing_frequency': 20.0, 'scale_velocities': False,
        'feedback': 'OPEN_LOOP', 'max_velocity': [max_speed, 0.0, wz_max],
        'min_velocity': [-0.05, 0.0, -wz_max], 'max_accel': [accel, 0.0, round(1.0 * boost, 2)],
        'max_decel': [-decel, 0.0, round(-1.2 * boost, 2)], 'odom_topic': 'odom', 'odom_duration': 0.1,
        'deadband_velocity': [0.0, 0.0, 0.0], 'velocity_timeout': 1.0}}

    # Gaussian around people (social_layer and DynamicHumanCritic share the shape):
    #   sigma_front = max(front_gain * v, min_sigma), widened by sigma_growth per second ahead.
    # social_scale shrinks the nav2_turtlebot4.yaml size (1.0) for a room and a slow robot.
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
        # social:=false switches the layer off; otherwise nav2_turtlebot4.yaml decides (on in
        # the global costmap, off in the local one where the critics handle people).
        params['social_layer']['enabled'] = social and params['social_layer']['enabled']
        params['inflation_layer'].update({'inflation_radius': inflation_radius,
                                          'cost_scaling_factor': float(arg('cost_scaling_factor'))})
        params['obstacle_layer']['scan'].update({
            'topic': people_free_scan if social and people_free_scan else scan_topic,
            'inf_is_valid': True,
            'raytrace_max_range': 6.0, 'obstacle_max_range': 5.5})

    # Predictive global replanning. The global costmap has no people otherwise (its scan has the
    # tracked people removed), so NavFn planned straight through a crossing or standing person and
    # MPPI had to fight the path critics to go around (cutting in front, or jittering in place).
    if social and is_true(arg('predictive_replan')):
        global_params = nav['global_costmap']['global_costmap']['ros__parameters']
        if 'social_layer' not in global_params['plugins']:
            plugins = global_params['plugins']
            plugins.insert(plugins.index('inflation_layer'), 'social_layer')
        # A new prediction reaches the planner within one costmap + one planning period.
        global_params['update_frequency'] = min(replan_rate, MAX_GLOBAL_COSTMAP_RATE)
        global_params['social_layer'].update({
            'enabled': True,
            'prediction_horizon': PREDICTION_HORIZON, 'prediction_step': 0.25,
            # A core around every predicted position: a band in front of a walking person, a disc
            # around a standing one. Soft (252 < inscribed 253): very expensive but never a wall,
            # so the planner cannot be boxed in when a person stands next to the robot or goal.
            'lethal_on_prediction': True, 'lethal_radius': PREDICTION_CORE_RADIUS,
            'core_cost': 252.0, 'robot_clear_radius': 0.0})
    return nav
