#!/usr/bin/env python3
"""Run the evaluation experiments headless, several simulations in parallel.

  source scripts/env.bash
  python3 scripts/sim/benchmark.py compare tracker sensitivity ablation   # all but runtime
  python3 scripts/sim/benchmark.py runtime --workers 1
  python3 scripts/sim/benchmark.py compare --levels 2 5 --runs 3

Experiments (configs x levels x runs):
  compare      proposed vs proxemic costmap, ORCA and MP-TEB, people from the simulator, L1-L5
  tracker      proposed with the LiDAR leg tracker, L1-L5 (vs compare/social: perfect perception)
  sensitivity  max_speed 0.3 / 0.65 and social_scale 0.3 / 1.0 around the defaults, L2 and L5
  ablation     proposed with one component switched off, L2-L5
  runtime      controller rate, /people latency and CPU with the leg tracker (use --workers 1)
Every config of a (level, run) gets the same random goal delay, so methods are compared on
paired runs. compare/sensitivity/ablation use the simulator's people within the LiDAR's line of sight.

Each run writes .runtime/experiments/<experiment>/<level>__<config>__<run>.json (robot_mission
output) and a log next to it. Existing results are skipped, so an interrupted batch can be
resumed. Workers use separate ROS domains and Gazebo ports. The goal is sent after a seeded
random delay so that repeated runs meet the people at different moments.
"""
import argparse
import concurrent.futures as futures
import json
import os
import random
import signal
import subprocess
import threading
import time
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[2]
OUT = Path(os.environ.get('SIM_RUNTIME_DIR', WORKSPACE / '.runtime')) / 'experiments'

# Algorithm experiments: exact positions of the people the LiDAR can see (line of sight), the
# same for every method.
GT = ['people_source:=ground_truth']

# Stacked candidate changes for the proposed method (scripts/sim/benchmark.py tune).
FAST = ['controller_server.FollowPath.vx_std=0.4', 'controller_server.FollowPath.PathFollowCritic.cost_weight=8.0',
        'controller_server.FollowPath.GoalCritic.cost_weight=8.0']
LAYER_NOW = ['local_costmap.social_layer.prediction_horizon=0.0',
             'global_costmap.social_layer.prediction_horizon=0.0']
LESS_WAIT = ['controller_server.FollowPath.DynamicHumanCritic.collision_horizon=2.5',
             'controller_server.FollowPath.DynamicHumanCritic.collision_weight=15.0',
             'controller_server.FollowPath.DynamicHumanCritic.decay_time=2.0']
SIDESTEP = ['controller_server.FollowPath.SocialSpeedCritic.slow_distance=0.6',
            'controller_server.FollowPath.SocialSpeedCritic.free_distance=1.5']
# MPPI only sees prune_distance of the global path; with a 4.5 s horizon at 0.5 m/s (2.25 m) a
# 1.7 m path made it slow down to ~1.7 / 4.5 = 0.38 m/s so its rollouts end on the path.
PRUNE = ['controller_server.FollowPath.prune_distance=3.0']
NO_LOCAL_SOC = ['local_costmap.social_layer.enabled=false']   # social costs only in the global costmap
VMAX = ['controller_server.FollowPath.vx_max=0.65']   # smoother and cmd_vel_mux keep 0.5 m/s
TUNE = {
    'vmax': VMAX,
    'vmax_fast': VMAX + FAST,
    'vmax_side': VMAX + LAYER_NOW + LESS_WAIT + SIDESTEP,
    'base': [],
    'fast': FAST,
    'fast_now': FAST + LAYER_NOW,
    'fast_now_wait': FAST + LAYER_NOW + LESS_WAIT,
    'fast_now_wait_side': FAST + LAYER_NOW + LESS_WAIT + SIDESTEP,
    'now_wait_side': LAYER_NOW + LESS_WAIT + SIDESTEP,
}

EXPERIMENTS = {
    'compare': {'levels': [1, 2, 3, 4, 5], 'runs': 5, 'configs': {
        'social': GT,
        'proxemic': GT + ['method:=proxemic'],
        'orca': GT + ['method:=orca'],
        'mp_teb': GT + ['method:=mp_teb']}},
    'tracker': {'levels': [1, 2, 3, 4, 5], 'runs': 5, 'configs': {
        'social': []}},   # LiDAR leg tracker; compared with compare/social (ground truth)
    'sensitivity': {'levels': [2, 5], 'runs': 3, 'configs': {
        'speed_0.3': GT + ['max_speed:=0.3'],
        'speed_0.65': GT + ['max_speed:=0.65'],
        'scale_0.3': GT + ['social_scale:=0.3'],
        'scale_1.0': GT + ['social_scale:=1.0']}},
    'ablation': {'levels': [2, 3, 4, 5], 'runs': 3, 'configs': {
        'no_social_layer': GT + ['disable:=social_layer'],
        'no_dynamic_human': GT + ['disable:=DynamicHumanCritic'],
        'no_social_speed': GT + ['disable:=SocialSpeedCritic'],
        'no_cross_behind': GT + ['disable:=CrossBehindCritic']}},
    # Parameter sweep for the proposed method on fresh seeds (runs 11-13, not the reported runs).
    'tune': {'levels': [2, 3, 4, 5], 'runs': 3, 'first_run': 11, 'configs': {
        name: GT + ([f'nav_overrides:={";".join(o)}'] if o else []) for name, o in TUNE.items()}},
    # Quick check of the chosen change on another fresh seed (run 21), one run per level.
    'check': {'levels': [1, 2, 3, 4, 5], 'runs': 1, 'first_run': 21, 'configs': {
        'base': GT,
        'vmax_nolocal': GT + [f'nav_overrides:={";".join(VMAX + NO_LOCAL_SOC)}'],
        'prune_nolocal': GT + [f'nav_overrides:={";".join(PRUNE + NO_LOCAL_SOC)}']}},
    # Full pipeline with the leg tracker; run alone with --workers 1 so CPU and timing are
    # measured on an otherwise idle machine.
    'runtime': {'levels': [1, 2, 3, 4, 5], 'runs': 1, 'configs': {
        name: extra + ['profile:=true'] for name, extra in {
            'social': [], 'proxemic': ['method:=proxemic'], 'orca': ['method:=orca'],
            'mp_teb': ['method:=mp_teb']}.items()}},
}


def jobs(names, levels, runs):
    for name in names:
        spec = EXPERIMENTS[name]
        for level in levels or spec['levels']:
            for config, extra in spec['configs'].items():
                first = spec.get('first_run', 1)
                for run in range(first, first + (runs or spec['runs'])):
                    yield name, level, config, extra, run


def run_job(job, slot, timeout):
    name, level, config, extra, run = job
    folder = OUT / name
    folder.mkdir(parents=True, exist_ok=True)
    result = folder / f'level{level}__{config}__{run}.json'
    if result.exists():
        return job, 'skipped'
    # Same delay for every config of a (level, run): configs are compared on paired runs.
    delay = 3.0 + random.Random(f'{level}/{run}').uniform(0.0, 3.0)
    env = dict(os.environ, ROS_DOMAIN_ID=str(70 + slot),
               GAZEBO_MASTER_URI=f'http://localhost:{11400 + slot}')
    cmd = ['ros2', 'launch', 'social_nav_sim', 'simulation.launch.py', f'world:=level{level}',
           'gui:=false', 'rviz:=false', f'result_file:={result}', f'start_delay:={delay:.2f}', *extra]
    with (folder / f'level{level}__{config}__{run}.log').open('w') as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        deadline = time.monotonic() + timeout
        try:
            while time.monotonic() < deadline and proc.poll() is None and not result.exists():
                time.sleep(2)
        finally:
            for sig, wait in ((signal.SIGINT, 20), (signal.SIGKILL, 10)):
                try:
                    os.killpg(proc.pid, sig)
                    proc.wait(timeout=wait)
                    break
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    continue
    if not result.exists():
        result.write_text(json.dumps({'status': 'no_result', 'success': False}) + '\n')
        return job, 'no_result'
    return job, json.loads(result.read_text()).get('status')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('experiments', nargs='+', choices=sorted(EXPERIMENTS))
    parser.add_argument('--levels', type=int, nargs='+', help='Override the levels of every experiment')
    parser.add_argument('--runs', type=int, help='Override the runs per config')
    parser.add_argument('--workers', type=int, default=3, help='Parallel simulations')
    parser.add_argument('--timeout', type=float, default=600.0, help='Wall seconds per run')
    args = parser.parse_args()
    todo = list(jobs(args.experiments, args.levels, args.runs))
    slots = list(range(args.workers))
    lock = threading.Lock()
    started = time.monotonic()

    def worker(job):
        with lock:
            slot = slots.pop()
        try:
            return run_job(job, slot, args.timeout)
        finally:
            with lock:
                slots.append(slot)

    print(f'{len(todo)} runs, {args.workers} in parallel -> {OUT}', flush=True)
    with futures.ThreadPoolExecutor(args.workers) as pool:
        for done, future in enumerate(futures.as_completed([pool.submit(worker, j) for j in todo]), 1):
            (name, level, config, _, run), status = future.result()
            minutes = (time.monotonic() - started) / 60
            print(f'[{done}/{len(todo)} {minutes:5.1f} min] {name} level{level} {config} #{run}: {status}',
                  flush=True)
    print('Summarise with: python3 scripts/sim/analyze.py')


if __name__ == '__main__':
    main()
