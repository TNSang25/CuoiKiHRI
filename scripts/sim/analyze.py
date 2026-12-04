#!/usr/bin/env python3
"""Summarise .runtime/experiments (scripts/sim/benchmark.py) into tables and a qualitative figure.

  python3 scripts/sim/analyze.py                 # Markdown to stdout, LaTeX + figure to docs/results

Metrics per (level, config): SR [%], SSR [%] (reached the goal without causing a collision), T [s], N_c (collisions caused by the moving robot, summed
over runs), d_min [m], T_ps [s], d_onset [m]. Continuous metrics are mean +- std over successful
runs; d_onset over the runs in which the robot deviated at all.
"""
import argparse
import json
import math
import os
import statistics
from pathlib import Path

import yaml

WORKSPACE = Path(__file__).resolve().parents[1].parent
RUNS = Path(os.environ.get('SIM_RUNTIME_DIR', WORKSPACE / '.runtime')) / 'experiments'
LEVELS_DIR = WORKSPACE / 'src/simulation/social_nav_levels'
METRICS = [('SR', 'SR (%)'), ('SSR', 'SSR (%)'), ('T', 'T (s)'), ('Nc', 'N_c'), ('dmin', 'd_min (m)'),
           ('Tps', 'T_ps (s)'), ('donset', 'd_onset (m)')]
LATEX_METRICS = {'SR': r'SR (\%)', 'SSR': r'SSR (\%)', 'T': r'$T$ (s)', 'Nc': r'$N_c$', 'dmin': r'$d_{\min}$ (m)',
                 'Tps': r'$T_{\text{ps}}$ (s)', 'donset': r'$d_{\text{onset}}$ (m)'}
MAIN_ORDER = ('proxemic', 'orca', 'mp_teb', 'social')   # compared methods (plain MPPI/TEB left out)
NAMES = {'social': 'Đề xuất', 'baseline': 'MPPI', 'social_gt': 'Người từ mô phỏng',
         'social_lt': 'Người từ leg tracker',
         'proxemic': 'Proxemic costmap', 'orca': 'ORCA', 'teb': 'TEB', 'mp_teb': 'MP-TEB',
         'speed_0.3': '$v_{\\max}=0.3$', 'speed_0.65': '$v_{\\max}=0.65$',
         'scale_0.3': 'social\\_scale $=0.3$', 'scale_1.0': 'social\\_scale $=1.0$',
         'default': 'Mặc định', 'full': 'Đầy đủ',
         'no_social_layer': '-- Social layer', 'no_dynamic_human': '-- DynamicHuman',
         'no_social_speed': '-- SocialSpeed', 'no_cross_behind': '-- CrossBehind'}


def load(experiment):
    runs = {}
    for f in sorted((RUNS / experiment).glob('*.json')):
        level, config, run = f.stem.split('__')
        runs.setdefault((level, config), []).append((int(run), json.loads(f.read_text())))
    return runs


def mean_std(values, digits=1):
    values = [v for v in values if v is not None]
    if not values:
        return '–'
    if len(values) == 1:
        return f'{values[0]:.{digits}f}'
    return f'{statistics.mean(values):.{digits}f} ± {statistics.stdev(values):.{digits}f}'


def summarise(results):
    ok = [r for r in results if r.get('success')]
    return {
        'n': len(results),
        'SR': f'{100 * len(ok) / max(len(results), 1):.0f}',
        'SSR': f'{100 * sum(1 for r in ok if not r.get("robot_moving_collisions")) / max(len(results), 1):.0f}',
        'T': mean_std([r.get('time_s') for r in ok]),
        'Nc': str(sum(r.get('robot_moving_collisions') or 0 for r in results)),
        'dmin': mean_std([r.get('min_clearance_to_person_m') for r in ok], 2),
        'Tps': mean_std([r.get('personal_space_intrusion_s') for r in ok]),
        'donset': mean_std([r.get('avoid_onset_distance_m') for r in ok], 2),
    }


def table(title, rows, columns, latex_path=None, caption=''):
    """rows: list of (level, config, summary dict); prints Markdown, optionally writes LaTeX."""
    print(f'\n### {title}\n')
    print('| Level | Cấu hình | ' + ' | '.join(label for key, label in columns) + ' |')
    print('|---|---|' + '---|' * len(columns))
    for level, config, s in rows:
        print(f'| {level} | {NAMES.get(config, config)} | ' + ' | '.join(s[k] for k, _ in columns) + ' |')
    if latex_path:
        lines = [r'\begin{table*}[t]', r'  \centering', f'  \\caption{{{caption}}}',
                 f'  \\label{{tab:{latex_path.stem}}}',
                 r'  \begin{tabular}{@{}ll' + 'c' * len(columns) + '@{}}', r'    \toprule',
                 '    Kịch bản & Cấu hình & ' + ' & '.join(LATEX_METRICS.get(k, label) for k, label in columns)
                 + r' \\', r'    \midrule']
        previous = None
        for level, config, s in rows:
            if previous is not None and level != previous:
                lines.append(r'    \midrule')
            cells = [s[k].replace('±', r'$\pm$') for k, _ in columns]
            lines.append(f'    {level.replace("level", "L") if level != previous else ""} & '
                         f'{NAMES.get(config, config)} & ' + ' & '.join(cells) + r' \\')
            previous = level
        lines += [r'    \bottomrule', r'  \end{tabular}', r'\end{table*}', '']
        latex_path.write_text('\n'.join(lines))


def first_runs(results, count):
    return [r for run, r in sorted(results) if run <= count]


def comparison(main, other, configs, reference, runs):
    """Rows for each level: the reference config of `main` (paired runs) then `configs`."""
    rows = []
    for level in sorted({lv for lv, _ in other}):
        ref = main.get((level, 'social'))
        if ref:
            rows.append((level, reference, summarise(first_runs(ref, runs))))
        for config in configs:
            if (level, config) in other:
                rows.append((level, config, summarise([r for _, r in other[(level, config)]])))
    return rows


def tracking_rows(main):
    rows = []
    for (level, config), results in sorted(main.items()):
        if config != 'social':
            continue
        t = [r['tracking'] for _, r in results if r.get('tracking')]
        if not t:
            continue
        rows.append((level, 'leg tracker', {
            'recall': mean_std([x['recall'] for x in t], 2),
            'false': mean_std([x['false_tracks_per_frame'] for x in t], 2),
            'pos': mean_std([x['position_rmse_m'] for x in t], 3),
            'vel': mean_std([x['velocity_rmse_mps'] for x in t], 3)}))
    return rows


def tracking_bin_rows(experiments):
    """Leg-tracker recall / RMSE per robot-person distance bin, over every run that has them."""
    bins = {}
    for runs in experiments:
        for (_, config), results in runs.items():
            if config not in ('social', 'baseline'):
                continue
            for _, r in results:
                for name, b in ((r.get('tracking') or {}).get('bins') or {}).items():
                    bins.setdefault(name, []).append(b)
    rows = []
    for name, values in sorted(bins.items(), key=lambda kv: float(kv[0].split('-')[0])):
        rows.append((f'{name} m', 'leg tracker', {
            'samples': str(sum(v['samples'] for v in values)),
            'recall': mean_std([v['recall'] for v in values], 2),
            'pos': mean_std([v['position_rmse_m'] for v in values], 3),
            'vel': mean_std([v['velocity_rmse_mps'] for v in values], 3)}))
    return rows


def runtime_rows(runtime):
    rows = []
    for config in MAIN_ORDER:
        r = [x['runtime'] for (_, c), res in runtime.items() if c == config for _, x in res if x.get('runtime')]
        if not r:
            continue
        rows.append(('L1–L5', config, {
            'rtf': mean_std([x['real_time_factor'] for x in r], 2),
            'rate': mean_std([x['controller_rate_hz'] for x in r], 1),
            'p95': mean_std([x['controller_period_p95_ms'] for x in r], 1),
            'missed': mean_std([x['controller_missed_pct'] for x in r], 2),
            'cpu_ctl': mean_std([x.get('cpu_controller_serv_pct') for x in r], 0),
            'cpu_plan': mean_std([x.get('cpu_planner_server_pct') for x in r], 0),
            'cpu_leg': mean_std([x.get('cpu_leg_tracker_pct') for x in r], 1),
            'cpu_stack': mean_std([x.get('cpu_stack_pct') for x in r], 0)}))
    return rows


# ------------------------------------------------------------------------------- qualitative figure
def qualitative(main, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from PIL import Image
    plt.rcParams.update({'font.family': 'serif', 'font.serif': ['TeX Gyre Termes', 'Nimbus Roman'],
                         'font.size': 7, 'pdf.fonttype': 42})
    levels = [f'level{n}' for n in range(1, 6)]
    columns = [c for c in MAIN_ORDER if any(k[1] == c for k in main)]
    labels = [NAMES[c] for c in columns]
    picks = {}
    for level in levels:
        runs = [dict(main.get((level, c), [])) for c in columns]
        common = [k for k in sorted(runs[-1]) if all(k in r and r[k].get('trajectory') for r in runs)]
        if common:
            picks[level] = tuple(r[common[0]] for r in runs)
    if not picks:
        return
    maps = {}
    for level in picks:
        meta = yaml.safe_load((LEVELS_DIR / 'maps' / f'{level}.yaml').read_text())
        image = Image.open(LEVELS_DIR / 'maps' / meta['image'])
        x0, y0 = meta['origin'][:2]
        maps[level] = (image, [x0, x0 + image.width * meta['resolution'], y0, y0 + image.height * meta['resolution']])
    heights = [(maps[l][1][3] - maps[l][1][2]) / (maps[l][1][1] - maps[l][1][0]) for l in picks]
    fig, axes = plt.subplots(len(picks), len(columns), figsize=(7.16, 1.3 * sum(heights) + 0.5),
                             gridspec_kw={'height_ratios': heights}, squeeze=False)
    cmap = plt.get_cmap('viridis')
    for row, (level, runs) in enumerate(picks.items()):
        image, extent = maps[level]
        for col, (label, result) in enumerate(zip(labels, runs)):
            ax = axes[row][col]
            ax.imshow(image, cmap='gray', extent=extent, vmin=0, vmax=255)
            traj = result['trajectory']
            t0, t1 = traj[0]['t'], traj[-1]['t']
            pts = [s['robot'] for s in traj]
            # Closest approach: robot and people at that moment.
            best = min(traj, key=lambda s: min((math.dist(s['robot'], p) for p in s['people'].values()),
                                               default=math.inf))
            for pid in traj[0]['people']:
                path = [s['people'][pid] for s in traj if pid in s['people']]
                ax.plot(*zip(*path), color='#D55E00', lw=0.5, alpha=0.45)
                if pid in best['people']:
                    ax.add_patch(plt.Circle(best['people'][pid], 0.3, fc='#D55E00', ec='black', lw=0.3,
                                            alpha=0.9, zorder=4))
            segs = [[pts[i], pts[i + 1]] for i in range(len(pts) - 1)]
            lc = LineCollection(segs, cmap=cmap, linewidths=1.4, zorder=3)
            lc.set_array([(s['t'] - t0) / max(t1 - t0, 1e-6) for s in traj[:-1]])
            ax.add_collection(lc)
            ax.add_patch(plt.Circle(best['robot'], 0.175, fc='#0072B2', ec='black', lw=0.3, zorder=5))
            for c in result.get('contacts', []):
                if c['robot_speed'] >= 0.1:
                    ax.plot(*c['robot'], marker='x', color='red', ms=6, mew=1.5, zorder=6)
            d = result.get('min_clearance_to_person_m')
            if row == 0:
                ax.set_title(label, fontsize=8, pad=3)
            if col == 0:
                ax.set_ylabel(level.replace('level', 'L'), fontsize=8, rotation=0, labelpad=10, va='center')
            stats = f'T = {result.get("time_s", 0):.1f} s' + (f', $d_{{\\min}}$ = {d:.2f} m' if d is not None else '')
            ax.text(0.02, 0.98, stats, transform=ax.transAxes, fontsize=5.5, va='top', ha='left',
                    bbox=dict(fc='white', ec='none', alpha=0.8, pad=0.5), zorder=7)
            ax.set_xlim(extent[:2])
            ax.set_ylim(extent[2:])
            ax.set_xticks([])
            ax.set_yticks([])
    fig.tight_layout(pad=0.3)
    fig.savefig(out, dpi=300)
    fig.savefig(out.with_suffix('.png'), dpi=150)
    print(f'\nFigure: {out}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', default=str(WORKSPACE / 'docs/results'))
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    compare = load('compare')   # people from the simulator for every method
    rows = [(lv, c, summarise([r for _, r in compare[(lv, c)]]))
            for lv in sorted({lv for lv, _ in compare}) for c in MAIN_ORDER if (lv, c) in compare]
    table('1) So sánh', rows, METRICS, out / 'compare.tex',
          'So sánh với các phương pháp khác (vị trí người lấy từ mô phỏng, cùng các lần chạy, $N=5$).')

    tracker = load('tracker')   # proposed method with the LiDAR leg tracker
    table('2a) Độ chính xác leg tracker (so với vị trí thật)', tracking_rows(tracker),
          [('recall', 'Recall'), ('false', 'Track sai/frame'), ('pos', 'RMSE vị trí (m)'),
           ('vel', 'RMSE vận tốc (m/s)')])
    rows = []
    for level in sorted({lv for lv, _ in tracker}):
        for name, runs in (('social_gt', compare), ('social_lt', tracker)):
            if (level, 'social') in runs:
                rows.append((level, name, summarise([r for _, r in runs[(level, 'social')]])))
    table('2b) Điều hướng: người từ mô phỏng vs leg tracker', rows, METRICS, out / 'tracker.tex',
          'Ảnh hưởng của nhận thức: phương pháp đề xuất với vị trí người chính xác và từ bộ bám chân.')

    sensitivity = load('sensitivity')
    table('3) Độ nhạy tham số', comparison(compare, sensitivity,
          ['speed_0.3', 'speed_0.65', 'scale_0.3', 'scale_1.0'], 'default', 3),
          METRICS, out / 'sensitivity.tex', 'Độ nhạy theo vận tốc tối đa và kích thước vùng cá nhân.')

    ablation = load('ablation')
    table('4) Ablation', comparison(compare, ablation,
          ['no_social_layer', 'no_dynamic_human', 'no_social_speed', 'no_cross_behind'], 'full', 3),
          METRICS, out / 'ablation.tex', 'Ablation: bỏ từng thành phần của phương pháp.')

    runtime = load('runtime')
    if runtime:
        table('2c) Leg tracker theo khoảng cách robot–người', tracking_bin_rows([runtime]),
              [('samples', 'Mẫu'), ('recall', 'Recall'), ('pos', 'RMSE vị trí (m)'),
               ('vel', 'RMSE vận tốc (m/s)')])
        table('6) Thời gian chạy', runtime_rows(runtime),
              [('rtf', 'RTF mô phỏng'), ('rate', 'Tần số controller (Hz)'), ('p95', 'Chu kỳ p95 (ms)'),
               ('missed', 'Chu kỳ trễ (%)'), ('cpu_ctl', 'CPU controller (%)'),
               ('cpu_plan', 'CPU planner (%)'), ('cpu_leg', 'CPU leg tracker (%)'),
               ('cpu_stack', 'CPU tổng (%)')])
    qualitative(compare, out / 'qualitative.pdf')


if __name__ == '__main__':
    main()
