#!/usr/bin/env python3
"""Check that the PC sees the real TurtleBot 4 and that the pipeline is connected.

Waits a few seconds, then reports for /<ns>/...:
  scan / odom rate, odom->base_link and base_link->lidar TF, clock offset PC - Pi,
  and who publishes / subscribes each topic of the velocity and perception pipeline.
Exit code 0 only if the robot side (scan, odom, TF, cmd_vel_mux) is ready.
"""
import argparse
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


class Probe(Node):
    def __init__(self, ns):
        super().__init__('robot_probe')
        self.ns = ns
        self.counts = {'scan': 0, 'odom': 0}
        self.offsets = []
        self.frames = set()
        self.create_subscription(LaserScan, f'/{ns}/scan', lambda m: self.seen('scan', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, f'/{ns}/odom', lambda m: self.seen('odom', m), qos_profile_sensor_data)
        self.create_subscription(TFMessage, f'/{ns}/tf', self.on_tf, 50)
        self.create_subscription(TFMessage, f'/{ns}/tf_static', self.on_tf,
                                 QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def seen(self, name, msg):
        self.counts[name] += 1
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.offsets.append(time.time() - stamp)

    def on_tf(self, msg):
        for t in msg.transforms:
            self.frames.add((t.header.frame_id, t.child_frame_id))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--namespace', default='robot1')
    parser.add_argument('--seconds', type=float, default=8.0)
    args = parser.parse_args()
    ns = args.namespace.strip('/')
    rclpy.init()
    node = Probe(ns)
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    ok = True

    def report(good, text):
        nonlocal ok
        ok &= good
        print(('[ OK ] ' if good else '[FAIL] ') + text)

    for name in ('scan', 'odom'):
        rate = node.counts[name] / args.seconds
        report(rate > 1.0, f'/{ns}/{name}: {rate:.1f} Hz')
    tf_pairs = {child: parent for parent, child in node.frames}
    report(tf_pairs.get('base_link') == 'odom', f'TF odom -> base_link on /{ns}/tf')
    parents = {child: parent for parent, child in node.frames}
    chain, frame = ['rplidar_link'], 'rplidar_link'
    while frame in parents and len(chain) < 20:
        frame = parents[frame]
        chain.append(frame)
    report('base_link' in chain, f'TF base_link -> rplidar_link via /{ns}/tf_static: {" <- ".join(chain)} '
           '(missing: restart the Pi bringup after an IP change)')
    if node.offsets:
        offset = sorted(node.offsets)[len(node.offsets) // 2]
        report(abs(offset) < 0.25, f'clock offset PC - Pi (incl. latency): {offset * 1000:+.0f} ms '
               '(sync with chrony if large)')
    else:
        report(False, 'clock offset: no stamped message received')

    def endpoints(topic):
        pubs = [f'{i.node_namespace.rstrip("/")}/{i.node_name}' for i in node.get_publishers_info_by_topic(topic)]
        subs = [f'{i.node_namespace.rstrip("/")}/{i.node_name}' for i in node.get_subscriptions_info_by_topic(topic)]
        return pubs, subs

    print('\nVelocity / perception pipeline (publishers -> subscribers):')
    for topic in ('cmd_vel_nav', 'cmd_vel_nav_smoothed', 'cmd_vel_teleop', 'cmd_vel',
                  'people', 'scan_filtered', 'map'):
        full = f'/{ns}/{topic}'
        pubs, subs = endpoints(full)
        print(f'  {full:28s} {pubs or "-"} -> {subs or "-"}')
    _, mux = endpoints(f'/{ns}/cmd_vel_nav_smoothed')
    report(bool(mux), f'cmd_vel_mux on the Pi listens to /{ns}/cmd_vel_nav_smoothed '
           '(missing: start hri-robot on the Pi)')
    pubs, _ = endpoints(f'/{ns}/cmd_vel')
    report(len(pubs) == 1, f'exactly one publisher on /{ns}/cmd_vel ({len(pubs)})')

    node.destroy_node()
    rclpy.shutdown()
    print('\nRobot connected.' if ok else '\nSome checks failed (see above).')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
