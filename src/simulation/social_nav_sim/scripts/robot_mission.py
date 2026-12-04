#!/usr/bin/env python3
"""Drive the robot from the level's START to its GOAL with Nav2 and summarise the run.

Sends one NavigateToPose goal once Nav2 is up and writes a JSON summary (to --output, or to
$SIM_RESULTS_DIR): success, time, path length, closest approach to a person, personal-space
intrusions, collisions, stops, mean accelerations, the distance at which the robot started to
avoid, the accuracy of /people against the simulator, and the trajectories of robot and people.
All times are simulated time (the node runs with use_sim_time).
"""
import argparse
import json
import statistics
import math
import os
import time
from datetime import datetime
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

from social_nav_msgs.msg import Agents, People

PERSONAL_SPACE = 1.2   # m between robot and person centres (Hall's personal distance)
TRACK_RANGE = 6.0      # people farther from the robot are not scored [m]
TRACK_BINS = (2.0, 3.5, 6.0)  # recall / error are also reported per robot-person distance bin
TRACK_MATCH = 0.5      # a track within this distance of a person detects that person [m]
TRAJECTORY_PERIOD = 0.2  # s between trajectory samples


# Navigation-stack processes whose CPU is measured (/proc names are cut to 15 characters):
# perception (leg_tracker; people_obstacles feeds MP-TEB), local control, global planning
# (social layer + replanning), the behaviour tree that triggers replanning, and the smoother.
PROFILED = ('leg_tracker', 'people_obstacles', 'controller_serv', 'planner_server',
            'bt_navigator', 'velocity_smoot')


def cpu_times(names):
    """CPU seconds (user + system) used so far by the first process with each name.

    Only meaningful when one simulation runs at a time (profiling runs use one worker).
    """
    tick = os.sysconf('SC_CLK_TCK')
    found = {}
    for stat in Path('/proc').glob('[0-9]*/stat'):
        try:
            text = stat.read_text()
        except OSError:
            continue
        name = text[text.index('(') + 1:text.rindex(')')]
        if name in names and name not in found:
            fields = text[text.rindex(')') + 2:].split()
            found[name] = (int(fields[11]) + int(fields[12])) / tick
    return found


class Mission(Node):
    def __init__(self, args, level):
        super().__init__('robot_mission')
        self.args, self.level = args, level
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.pose = None
        self.path_length = 0.0
        self.min_clearance = math.inf
        self.min_centre_distance = math.inf
        self.collisions = 0
        self.robot_moving_collisions = 0   # contacts while the robot itself was moving
        self.robot_vel = (0.0, 0.0)
        # Smoothness: velocity samples every >= 0.1 s of sim time while running.
        self.last_sample = None           # (t, v, w)
        self.abs_lin_acc, self.abs_ang_acc, self.acc_samples = 0.0, 0.0, 0
        self.stops, self.was_moving, self.stopped_since = 0, False, None
        self.humans_xy = []
        self.avoid_onset_distance = None  # distance to nearest person when first leaving the line
        self.intrusion_time = 0.0
        self.in_collision = set()
        self.running = False
        self.last_human_stamp = None
        self.humans = None
        self.contacts = []
        self.trajectory = []
        # /people (leg tracker or ground-truth adapter) against the simulator's people.
        self.track = {'frames': 0, 'gt': 0, 'matched': 0, 'false': 0, 'pos_se': 0.0, 'vel_se': 0.0}
        self.track_bins = [{'gt': 0, 'matched': 0, 'pos_se': 0.0, 'vel_se': 0.0} for _ in TRACK_BINS]
        self.create_subscription(Odometry, 'odom', self.on_odom, 20)
        self.create_subscription(Agents, 'human_states', self.on_humans, 10)
        self.create_subscription(People, 'people', self.on_people, 10)
        # Runtime profile (--profile): controller command periods and /people latency (wall time),
        # CPU of the controller and the leg tracker.
        self.periods, self.people_periods, self.people_latency = [], [], []
        self.last_cmd = self.last_people = None
        if args.profile:
            self.create_subscription(Twist, 'cmd_vel_nav', self.on_cmd, 10)

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.running and self.pose is not None:
            self.path_length += math.dist(self.pose, (p.x, p.y))
        self.pose = (p.x, p.y)
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        v = msg.twist.twist.linear.x   # body frame (diff drive)
        self.robot_vel = (v * math.cos(yaw), v * math.sin(yaw))
        if self.running:
            self.track_smoothness(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, v,
                                  msg.twist.twist.angular.z)

    def track_smoothness(self, t, v, w):
        if self.last_sample is None or t - self.last_sample[0] >= 0.1:
            if self.last_sample is not None:
                dt = t - self.last_sample[0]
                self.abs_lin_acc += abs(v - self.last_sample[1]) / dt
                self.abs_ang_acc += abs(w - self.last_sample[2]) / dt
                self.acc_samples += 1
            self.last_sample = (t, v, w)
        # A stop = slowing below 0.05 m/s for >= 0.3 s after having moved, then moving on.
        if abs(v) > 0.1:
            if self.stopped_since is not None and t - self.stopped_since >= 0.3:
                self.stops += 1
            self.was_moving, self.stopped_since = True, None
        elif abs(v) < 0.05 and self.was_moving and self.stopped_since is None:
            self.stopped_since = t
        # First time the robot leaves the straight START->GOAL line by > 0.15 m.
        if self.avoid_onset_distance is None and self.humans_xy:
            (sx, sy), (gx, gy) = self.level['robot_start'][:2], self.level['robot_goal'][:2]
            length = math.hypot(gx - sx, gy - sy)
            lateral = abs((gx - sx) * (self.pose[1] - sy) - (gy - sy) * (self.pose[0] - sx)) / max(length, 1e-6)
            if lateral > 0.15:
                self.avoid_onset_distance = min(math.dist(self.pose, h) for h in self.humans_xy)

    def on_cmd(self, _msg):
        now = time.monotonic()
        if self.running and self.last_cmd is not None:
            self.periods.append(now - self.last_cmd)
        self.last_cmd = now

    def on_people(self, msg):
        if self.args.profile and self.running:
            now = time.monotonic()
            if self.last_people is not None:
                self.people_periods.append(now - self.last_people)
            self.last_people = now
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if stamp > 0:   # scan time -> /people received, in simulated time
                self.people_latency.append(self.sim_now() - stamp)
        if not self.running or self.humans is None or self.pose is None:
            return
        tracks = list(msg.people)
        used = set()
        self.track['frames'] += 1
        for a in self.humans.agents:
            gx, gy = a.position.position.x, a.position.position.y
            distance = math.dist((gx, gy), self.pose)
            if distance > TRACK_RANGE:
                continue
            b = self.track_bins[next(i for i, edge in enumerate(TRACK_BINS) if distance <= edge)]
            b['gt'] += 1
            best, best_d = None, TRACK_MATCH
            for i, t in enumerate(tracks):
                d = math.dist((t.position.x, t.position.y), (gx, gy))
                if i not in used and d < best_d:
                    best, best_d = i, d
            self.track['gt'] += 1
            if best is not None:
                used.add(best)
                t = tracks[best]
                self.track['matched'] += 1
                self.track['pos_se'] += best_d ** 2
                vel_se = (t.velocity.x - a.velocity.linear.x) ** 2 + (t.velocity.y - a.velocity.linear.y) ** 2
                self.track['vel_se'] += vel_se
                b['matched'] += 1
                b['pos_se'] += best_d ** 2
                b['vel_se'] += vel_se
        self.track['false'] += len(tracks) - len(used)

    def runtime_summary(self, cpu_start, wall, sim_duration):
        def pct(values, q):
            return sorted(values)[min(len(values) - 1, int(q * len(values)))] if values else None
        cpu_end = cpu_times(cpu_start.keys())
        period = 1.0 / self.args.controller_frequency
        out = {
            'real_time_factor': round(sim_duration / max(wall, 1e-6), 3),
            'controller_rate_hz': round(1.0 / statistics.mean(self.periods), 2) if self.periods else None,
            'controller_period_p95_ms': round(1000 * pct(self.periods, 0.95), 1) if self.periods else None,
            'controller_missed_pct': (round(100 * sum(p > 1.5 * period for p in self.periods)
                                            / len(self.periods), 2) if self.periods else None),
            'people_rate_hz': (round(1.0 / statistics.mean(self.people_periods), 2)
                               if self.people_periods else None),
            'people_latency_ms': (round(1000 * statistics.mean(self.people_latency), 1)
                                  if self.people_latency else None),
            'people_latency_p95_ms': (round(1000 * pct(self.people_latency, 0.95), 1)
                                      if self.people_latency else None),
        }
        total = 0.0
        for name, start in cpu_start.items():
            if name in cpu_end:
                used = 100 * (cpu_end[name] - start) / max(wall, 1e-6)
                out[f'cpu_{name}_pct'] = round(used, 1)
                total += used
        if cpu_start:
            # % of one core; the whole navigation stack, without the simulator and the mission node.
            out['cpu_stack_pct'] = round(total, 1)
        return out

    def tracking_summary(self):
        k, m = self.track, max(self.track['matched'], 1)
        return {'recall': round(k['matched'] / max(k['gt'], 1), 3),
                'false_tracks_per_frame': round(k['false'] / max(k['frames'], 1), 3),
                'position_rmse_m': round(math.sqrt(k['pos_se'] / m), 3),
                'velocity_rmse_mps': round(math.sqrt(k['vel_se'] / m), 3),
                'frames': k['frames'],
                'bins': {f'{lo:g}-{hi:g}': {
                    'samples': b['gt'], 'recall': round(b['matched'] / b['gt'], 3) if b['gt'] else None,
                    'position_rmse_m': round(math.sqrt(b['pos_se'] / b['matched']), 3) if b['matched'] else None,
                    'velocity_rmse_mps': round(math.sqrt(b['vel_se'] / b['matched']), 3) if b['matched'] else None}
                    for lo, hi, b in zip((0.0,) + TRACK_BINS[:-1], TRACK_BINS, self.track_bins)}}

    def on_humans(self, msg):
        now = self.sim_now()
        dt = 0.0 if self.last_human_stamp is None else max(0.0, now - self.last_human_stamp)
        self.last_human_stamp = now
        self.humans = msg
        self.humans_xy = [(a.position.position.x, a.position.position.y) for a in msg.agents]
        if not self.running or self.pose is None:
            return
        if not self.trajectory or now - self.trajectory[-1]['t'] >= TRAJECTORY_PERIOD:
            self.trajectory.append({
                't': round(now, 2), 'robot': [round(self.pose[0], 3), round(self.pose[1], 3)],
                'v': round(math.hypot(*self.robot_vel), 3),
                'people': {str(a.id): [round(a.position.position.x, 3), round(a.position.position.y, 3)]
                           for a in msg.agents}})
        intruded = False
        for agent in msg.agents:
            centre = math.dist(self.pose, (agent.position.position.x, agent.position.position.y))
            clearance = centre - agent.radius - self.args.robot_radius
            self.min_centre_distance = min(self.min_centre_distance, centre)
            self.min_clearance = min(self.min_clearance, clearance)
            intruded |= centre < PERSONAL_SPACE
            if clearance <= 0.0 and agent.id not in self.in_collision:
                self.collisions += 1
                # A robot that had stopped (< 0.1 m/s) was walked into; otherwise it took part.
                if math.hypot(*self.robot_vel) >= 0.1:
                    self.robot_moving_collisions += 1
                self.in_collision.add(agent.id)
                self.contacts.append({'t': round(now, 2), 'person': agent.id,
                                      'robot': [round(self.pose[0], 3), round(self.pose[1], 3)],
                                      'robot_speed': round(math.hypot(*self.robot_vel), 3)})
                self.get_logger().warn(
                    f'Contact with person {agent.id} at robot ({self.pose[0]:.2f}, {self.pose[1]:.2f}), '
                    f'person ({agent.position.position.x:.2f}, {agent.position.position.y:.2f}), '
                    f'robot speed {math.hypot(*self.robot_vel):.2f} m/s')
            elif clearance > 0.05:
                self.in_collision.discard(agent.id)
        if intruded:
            self.intrusion_time += dt

    def goal_pose(self):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        x, y = self.level['robot_goal'][:2]
        sx, sy = self.level['robot_start'][:2]
        yaw = math.atan2(y - sy, x - sx)
        goal.pose.position.x, goal.pose.position.y = float(x), float(y)
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return goal

    def run(self):
        log = self.get_logger()
        log.info('Waiting for Nav2 (navigate_to_pose)...')
        if not self.nav.wait_for_server(timeout_sec=self.args.nav_timeout):
            log.error('Nav2 did not come up')
            return 1
        deadline = time.monotonic() + self.args.start_delay
        while time.monotonic() < deadline:  # let costmaps fill with the first scans
            rclpy.spin_once(self, timeout_sec=0.1)
        goal = self.goal_pose()
        log.info(f'Sending goal ({goal.pose.position.x:.2f}, {goal.pose.position.y:.2f})')
        # The action server appears before bt_navigator is activated and rejects goals until then.
        give_up = time.monotonic() + self.args.nav_timeout
        while True:
            send = self.nav.send_goal_async(NavigateToPose.Goal(pose=goal))
            # Bounded wait: a lost request/response must lead to a resend, not a hang.
            rclpy.spin_until_future_complete(self, send, timeout_sec=5.0)
            handle = send.result()
            if handle and handle.accepted:
                break
            if time.monotonic() > give_up:
                log.error('Goal rejected: Nav2 never became active')
                return 1
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.1)
        started = self.get_clock().now()
        wall_started = time.monotonic()
        cpu_start = cpu_times(PROFILED) if self.args.profile else {}
        self.running = True
        result_future = handle.get_result_async()
        # mission_timeout is simulated time; the wall-clock guard only catches a stalled simulator.
        wall_guard = time.monotonic() + 4 * self.args.mission_timeout
        while (not result_future.done() and time.monotonic() < wall_guard
               and (self.get_clock().now() - started).nanoseconds * 1e-9 < self.args.mission_timeout):
            rclpy.spin_once(self, timeout_sec=0.1)
        if not result_future.done():
            handle.cancel_goal_async()
            status = 'timeout'
        else:
            status = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_ABORTED: 'aborted',
                      GoalStatus.STATUS_CANCELED: 'canceled'}.get(result_future.result().status, 'unknown')
        self.running = False
        duration = (self.get_clock().now() - started).nanoseconds / 1e9
        wall = time.monotonic() - wall_started
        remaining = math.dist(self.pose, self.level['robot_goal'][:2]) if self.pose else None
        summary = {
            'level': self.args.level, 'method': self.args.method, 'people_source': self.args.people_source,
            'status': status, 'success': status == 'succeeded',
            'time_s': round(duration, 2), 'path_length_m': round(self.path_length, 2),
            'distance_to_goal_m': round(remaining, 2) if remaining is not None else None,
            'min_clearance_to_person_m': round(self.min_clearance, 3) if math.isfinite(self.min_clearance) else None,
            'min_centre_distance_m': round(self.min_centre_distance, 3) if math.isfinite(self.min_centre_distance) else None,
            'personal_space_intrusion_s': round(self.intrusion_time, 2),
            'collisions': self.collisions,
            'robot_moving_collisions': self.robot_moving_collisions,
            'stops': self.stops,
            'mean_abs_lin_acc': round(self.abs_lin_acc / max(self.acc_samples, 1), 3),
            'mean_abs_ang_acc': round(self.abs_ang_acc / max(self.acc_samples, 1), 3),
            'avoid_onset_distance_m': (round(self.avoid_onset_distance, 2)
                                       if self.avoid_onset_distance is not None else None),
            'humans_yield_to_robot': self.args.humans_yield,
            'tracking': self.tracking_summary(),
            'runtime': self.runtime_summary(cpu_start, wall, duration) if self.args.profile else None,
            'contacts': self.contacts,
        }
        if self.args.output:
            out = Path(self.args.output)
        else:
            out_dir = Path(os.environ.get('SIM_RESULTS_DIR', '.runtime/results'))
            out = out_dir / f'mission_{self.args.level}_{self.args.method}_{datetime.now():%Y%m%d_%H%M%S}.json'
        out.parent.mkdir(parents=True, exist_ok=True)
        log.info(f'Mission {status}: {json.dumps(summary)} -> {out}')
        summary['trajectory'] = self.trajectory
        tmp = out.with_suffix('.tmp')
        tmp.write_text(json.dumps(summary) + '\n')
        tmp.replace(out)   # atomic: a reader never sees a half-written file
        return 0 if summary['success'] else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', required=True)
    parser.add_argument('--level', required=True)
    parser.add_argument('--robot-radius', type=float, default=0.175)
    parser.add_argument('--start-delay', type=float, default=3.0, help='Wall seconds before sending the goal')
    parser.add_argument('--nav-timeout', type=float, default=120.0)
    parser.add_argument('--mission-timeout', type=float, default=300.0)
    parser.add_argument('--humans-yield', default='false')
    parser.add_argument('--method', default='unknown')
    parser.add_argument('--people-source', default='ground_truth')
    parser.add_argument('--output', default='', help='Result JSON path (default: $SIM_RESULTS_DIR)')
    parser.add_argument('--profile', action='store_true', help='Measure controller rate, latency, CPU')
    parser.add_argument('--controller-frequency', type=float, default=15.0)
    args, ros_args = parser.parse_known_args()
    with open(args.scenario) as handle:
        level = yaml.safe_load(handle)['level']['ros__parameters']
    rclpy.init(args=ros_args)
    node = Mission(args, level)
    try:
        code = node.run()
    except KeyboardInterrupt:
        code = 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
