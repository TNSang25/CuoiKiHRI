#!/usr/bin/env python3
"""Tracked people (/people) -> TEB dynamic obstacles (/obstacles, costmap_converter ObstacleArrayMsg).

  mode:=constant_velocity  each person is a circle with its tracked velocity (TEB baseline: TEB
                           extrapolates it with a constant velocity)
  mode:=sgan               MP-TEB (Canh, HoangVan & Chong, ICCAS 2024): each person's future
                           trajectory is predicted by Social GAN (Gupta et al., CVPR 2018) from
                           its last 8 positions sampled every 0.5 s (12 steps = 6 s ahead, model
                           hotel_12 as in the authors' code); the mean of `num_samples` samples is
                           sent as a circle whose polygon points are (x, y, z = time [s]),
                           which the patched TEB follows (PredictedCircularObstacle). People
                           without 8 positions of history fall back to a constant velocity.
"""
import math
import sys
from collections import deque
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from costmap_converter_msgs.msg import ObstacleArrayMsg, ObstacleMsg
from geometry_msgs.msg import Point32
from rclpy.node import Node

from social_nav_msgs.msg import People

OBS_STEP = 0.5    # Social GAN sampling period [s]
OBS_LEN = 8       # observed positions


class PeopleObstacles(Node):
    def __init__(self):
        super().__init__('people_obstacles')
        self.mode = self.declare_parameter('mode', 'constant_velocity').value
        self.radius = self.declare_parameter('radius', 0.3).value
        self.num_samples = self.declare_parameter('num_samples', 20).value
        self.history = {}      # id -> deque of (t, x, y) sampled every OBS_STEP
        self.predictions = {}  # id -> [(t_rel, x, y)] from the last Social GAN call
        self.last_predict = -math.inf
        if self.mode == 'sgan':
            self.load_sgan()
        elif self.mode != 'constant_velocity':
            raise ValueError(f'mode must be constant_velocity or sgan, not {self.mode}')
        self.pub = self.create_publisher(ObstacleArrayMsg, 'obstacles', 10)
        self.create_subscription(People, 'people', self.on_people, 10)
        self.get_logger().info(f'people -> obstacles ({self.mode})')

    def load_sgan(self):
        import torch
        folder = Path(get_package_share_directory('social_nav_baselines')) / 'sgan'
        sys.path.insert(0, str(folder))
        from models import TrajectoryGenerator   # Social GAN reference implementation (MIT)
        checkpoint = torch.load(folder / 'hotel_12_model.pt', map_location='cpu')
        a = checkpoint['args']
        self.pred_len = a['pred_len']
        self.generator = TrajectoryGenerator(
            obs_len=a['obs_len'], pred_len=a['pred_len'], embedding_dim=a['embedding_dim'],
            encoder_h_dim=a['encoder_h_dim_g'], decoder_h_dim=a['decoder_h_dim_g'], mlp_dim=a['mlp_dim'],
            num_layers=a['num_layers'], noise_dim=a['noise_dim'], noise_type=a['noise_type'],
            noise_mix_type=a['noise_mix_type'], pooling_type=a['pooling_type'],
            pool_every_timestep=a['pool_every_timestep'], dropout=a['dropout'],
            bottleneck_dim=a['bottleneck_dim'], neighborhood_size=a['neighborhood_size'],
            grid_size=a['grid_size'], batch_norm=a['batch_norm'])
        self.generator.load_state_dict(checkpoint['g_state'])
        self.generator.train()   # as in the reference sampling code (noise + batch-norm statistics)
        self.torch = torch

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def predict(self, now):
        """Social GAN on every person with a full history (one scene, so people interact)."""
        torch = self.torch
        ids = [pid for pid, h in self.history.items() if len(h) == OBS_LEN]
        if not ids:
            self.predictions = {}
            return
        obs = torch.tensor([[[p[1], p[2]] for p in self.history[pid]] for pid in ids],
                           dtype=torch.float32).permute(1, 0, 2)          # (obs_len, people, 2)
        obs_rel = torch.zeros_like(obs)
        obs_rel[1:] = obs[1:] - obs[:-1]
        seq = torch.tensor([[0, len(ids)]], dtype=torch.int)
        with torch.no_grad():
            samples = []
            for _ in range(self.num_samples):
                rel = self.generator(obs, obs_rel, seq)                   # (pred_len, people, 2)
                samples.append(torch.cumsum(rel, dim=0) + obs[-1])
            mean = torch.stack(samples).mean(dim=0)
        # Prediction step k is (k + 1) * OBS_STEP after the newest history sample.
        newest = self.history[ids[0]][-1][0]
        self.predictions = {
            pid: [((k + 1) * OBS_STEP + newest - now, float(mean[k, i, 0]), float(mean[k, i, 1]))
                  for k in range(self.pred_len)]
            for i, pid in enumerate(ids)}

    def on_people(self, msg):
        now = self.now()
        current = {}
        for p in msg.people:
            current[p.name] = p
            if self.mode == 'sgan':
                h = self.history.setdefault(p.name, deque(maxlen=OBS_LEN))
                if not h or now - h[-1][0] >= OBS_STEP - 1e-3:
                    h.append((now, p.position.x, p.position.y))
        for pid in list(self.history):
            if pid not in current:
                del self.history[pid]
        if self.mode == 'sgan' and now - self.last_predict >= OBS_STEP:
            self.last_predict = now
            self.predict(now)

        out = ObstacleArrayMsg()
        out.header = msg.header
        for i, (pid, p) in enumerate(current.items()):
            o = ObstacleMsg()
            o.header = msg.header
            o.id = i
            o.radius = self.radius
            o.orientation.w = 1.0
            o.velocities.twist.linear.x = p.velocity.x
            o.velocities.twist.linear.y = p.velocity.y
            o.polygon.points.append(Point32(x=p.position.x, y=p.position.y, z=0.0))
            for t, x, y in self.predictions.get(pid, []) if self.mode == 'sgan' else []:
                if t > 0.0:
                    o.polygon.points.append(Point32(x=x, y=y, z=t))
            out.obstacles.append(o)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = PeopleObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
