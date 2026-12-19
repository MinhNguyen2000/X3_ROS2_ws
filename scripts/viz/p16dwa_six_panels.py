#!/usr/bin/env python3
"""P16 trajectory panels of the six-scenario evaluation: one figure per arm (D defaults, F tuned), 2 x 3 panels in the
owner's layout (world_1 path1 to path3, world_2, world_3, world_5; world frame -4..4 with the start at (-3, -3);
shared axes; one colour bar, the same time scale in both figures). Path coloured by time, goal tolerance circles
numbered, obstacles from the world SDF. Per scenario and arm the drawn run is the repeat whose sequence time is closest
to the median of the 5 (lowest repeat on a tie); the choice is printed and written to the picks CSV.
Reads scripts/batch_runs/manifest_p16dwa_six_{D,F}.csv. Usage: scripts/viz/p16dwa_six_panels.py [--out scripts/viz/figures]
"""
import argparse, json, os, sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.collections import LineCollection
from matplotlib.patches import Circle, Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import viz_common as vc  # noqa: E402

SCEN = [('world_1', 'path1'), ('world_1', 'path2'), ('world_1', 'path3'), ('world_2', 'path1'),
        ('world_3', 'path1'), ('world_5', 'path1')]
ODOM = vc.world_config('world_1')['odom_init']      # (-3, -3): odom origin in the world frame
TOL = 0.3


def pick(man):
    """Row of the repeat whose elapsed_s is closest to the median (lowest repeat on a tie)."""
    med = man['elapsed_s'].median()
    return man.assign(d=(man['elapsed_s'] - med).abs()).sort_values(['d', 'rep']).iloc[0]


def load(arm):
    man = pd.read_csv(os.path.join(vc.WS_DIR, 'scripts', 'batch_runs', f'manifest_p16dwa_six_{arm}.csv'))
    man = man[man['status'] == 'ok'].drop_duplicates(['world', 'path', 'rep'], keep='last')
    out = {}
    for w, p in SCEN:
        r = pick(man[(man['world'] == w) & (man['path'] == p)])
        d = json.load(open(os.path.join(vc.WS_DIR, r['saved_file'])))
        out[(w, p)] = dict(rep=int(r['rep']), time=float(r['elapsed_s']), wp=int(r['waypoints_completed']),
                           total=int(r['total_waypoints']), poses=d['poses'], file=r['saved_file'])
    return out


def draw_obstacle(ax, o):
    if o['type'] == 'box':
        ax.add_patch(Polygon(vc.rotated_box_corners(o['x'], o['y'], o['sx'], o['sy'], o.get('yaw', 0.0)),
                             closed=True, color='#383d45'))
    elif o['type'] == 'cylinder':
        ax.add_patch(Circle((o['x'], o['y']), o['radius'], color='#383d45'))


def figure(arm, runs, tmax, out):
    fig, axs = plt.subplots(2, 3, figsize=(14, 9), sharex='col', sharey='row')
    norm = plt.Normalize(0, tmax)
    for ax, (w, p) in zip(axs.flat, SCEN):
        r = runs[(w, p)]
        for o in vc.load_obstacles(w):
            if not str(o.get('name', '')).startswith('wall'):
                draw_obstacle(ax, o)
        for i, (gx, gy) in enumerate(vc.load_goals(w, f'{p}_{w}')):
            ax.add_patch(Circle((gx, gy), TOL, fill=False, ec='#d62728', lw=1.5, zorder=5))
            ax.annotate(str(i + 1), (gx + 0.3, gy + 0.2), color='#d62728', fontsize=10, fontweight='bold', zorder=6)
        x = np.array([q['x'] for q in r['poses']]) + ODOM[0]
        y = np.array([q['y'] for q in r['poses']]) + ODOM[1]
        t = np.array([q['t'] for q in r['poses']])
        seg = np.stack([np.c_[x[:-1], y[:-1]], np.c_[x[1:], y[1:]]], axis=1)
        lc = LineCollection(seg, cmap='viridis', norm=norm, linewidths=2.5, zorder=4)
        lc.set_array(t[:-1])
        ax.add_collection(lc)
        ax.plot(*ODOM, marker='^', color='k', ms=8, zorder=7)
        ax.set(xlim=(-4, 4), ylim=(-4, 4), aspect='equal')
        ax.set_title(f"{w}/{p}: {r['wp']}/{r['total']} waypoints, {r['time']:.0f} s (repeat {r['rep']})", fontsize=10)
        ax.grid(alpha=0.25)
    for ax in axs[:, 0]:
        ax.set_ylabel('y [m]')
    for ax in axs[1]:
        ax.set_xlabel('x [m]')
    fig.subplots_adjust(right=0.9, wspace=0.08, hspace=0.18)
    cax = fig.add_axes([0.92, 0.12, 0.015, 0.76])
    fig.colorbar(plt.cm.ScalarMappable(norm=norm, cmap='viridis'), cax=cax, label='time since start [s]')
    fig.suptitle(f"DWA {'defaults D' if arm == 'D' else 'tuned F (t060)'}, median-time repeat per scenario", y=0.95)
    fig.savefig(out, dpi=150, bbox_inches='tight')
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--out', default=os.path.join(HERE, 'figures'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    runs = {arm: load(arm) for arm in 'DF'}
    tmax = max(max(q['t'] for q in r['poses']) for arm in runs.values() for r in arm.values())
    picks = []
    for arm in 'DF':
        figure(arm, runs[arm], tmax, os.path.join(a.out, f'p16dwa_six_{arm}.png'))
        picks += [dict(arm=arm, world=w, path=p, rep=r['rep'], elapsed_s=r['time'], file=r['file'])
                  for (w, p), r in runs[arm].items()]
    df = pd.DataFrame(picks)
    df.to_csv(os.path.join(a.out, 'p16dwa_six_picks.csv'), index=False)
    print(df.to_string(index=False))


if __name__ == '__main__':
    main()
