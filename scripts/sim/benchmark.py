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
                for run in range(1, (runs or spec['runs']) + 1):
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
