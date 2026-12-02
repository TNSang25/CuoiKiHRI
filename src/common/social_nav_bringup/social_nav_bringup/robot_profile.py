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
}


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
    follow['SocialSpeedCritic']['max_speed'] = max_speed
    for name in ('DynamicHumanCritic', 'SocialSpeedCritic', 'CrossBehindCritic'):
        follow[name]['enabled'] = social
    # Waiting for people at 0.2 m/s must not count as "Failed to make progress".
    controller['progress_checker'].update({'required_movement_radius': 0.15,
                                           'movement_time_allowance': 30.0})
    controller['failure_tolerance'] = 1.0
    nav['behavior_server']['ros__parameters']['transform_tolerance'] = 0.5
    nav['bt_navigator']['ros__parameters'].update({
        'transform_tolerance': 0.5,
        # Recoveries clear the costmaps and wait: no Spin/BackUp next to people.
        'default_nav_to_pose_bt_xml': str(config_path('navigate_to_pose.xml'))})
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
        params['social_layer']['enabled'] = social
        params['inflation_layer'].update({'inflation_radius': inflation_radius,
                                          'cost_scaling_factor': float(arg('cost_scaling_factor'))})
        params['obstacle_layer']['scan'].update({
            'topic': people_free_scan if social and people_free_scan else scan_topic,
            'inf_is_valid': True,
            'raytrace_max_range': 6.0, 'obstacle_max_range': 5.5})
    return nav
