#!/usr/bin/env python3
"""P16, DWA defaults (D) against the tuned pick (F) on the six seen report scenarios (world_1 path1 to path3, world_2,
world_3, world_5), 5 repeats per arm. Protocol: personal_hub notes/dwa_tuning_protocol_20261127.md ("Evaluation").
Runs: scripts/run_p16dwa_final.sh six. These scenarios are seen data for DWA (fixes B and C were designed on world_1..4).

Per (scenario, arm), median [Q1, Q3] over the 5 repeats: run success (count), goals reached, sequence time and
path length (all runs), and over successful runs only: smooth_rms_accel at 0.1 s (primary) and 0.5 s (sensitivity)
for the commanded velocities, and turning reversals per second (compute_smoothness.reversal_times, band 0.05 rad/s).
Smoothness uses scripts/sim2real/robot_analysis.smooth_rms_accel unchanged (notes/smoothness_metric_decision_20261120.md).
Each arm must carry one code_state with its expected parameters and the tuned DWA code, and 30 ok runs; otherwise the
script writes its tables, prints the issues and exits non-zero.
Usage: scripts/metrics/p16dwa_six.py [--out scripts/metrics/output_p16dwa_six]
"""
import argparse, json, os, sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path[:0] = [HERE, os.path.join(REPO, 'scripts', 'sim2real')]
import p16dwa_final as P  # noqa: E402  gains, code hashes, check_arm
import p14_multigoal as M  # noqa: E402
import compute_smoothness as CS  # noqa: E402
import robot_analysis as RA  # noqa: E402

SCEN = [('world_1', 'path1'), ('world_1', 'path2'), ('world_1', 'path3'), ('world_2', 'path1'),
        ('world_3', 'path1'), ('world_5', 'path1')]
REPS = 5
COLS = ['success', 'goals_reached', 'time_s', 'path_m', 'accel_lin_0p1', 'accel_ang_0p1', 'accel_lin_0p5',
        'accel_ang_0p5', 'reversals_per_s']


def smoothness(vel):
    """smooth_rms_accel (lin, ang) at 0.1 s and 0.5 s and turning reversals per second of a [{t, vx, vyaw}] log."""
    t = np.array([v['t'] for v in vel], float)
    w = np.array([v['vyaw'] for v in vel], float)
    a1, a5 = RA.smooth_rms_accel(vel, 0.1), RA.smooth_rms_accel(vel, 0.5)
    return dict(accel_lin_0p1=a1[0], accel_ang_0p1=a1[1], accel_lin_0p5=a5[0], accel_ang_0p5=a5[1],
                reversals_per_s=len(CS.reversal_times(t, w)) / (t[-1] - t[0]))


def run_row(r):
    d = json.load(open(os.path.join(REPO, r['saved_file'])))
    row = dict(success=int(r['success']), goals_reached=int(r['waypoints_completed']), time_s=float(r['elapsed_s']),
               path_m=float(d['total_distance']))
    row.update(smoothness(d['velocities']) if r['success'] == 1 else dict.fromkeys(COLS[4:], np.nan))
    return row


def load(arm):
    man, ok = M.load_runs([os.path.join(P.F.BATCH, f'manifest_p16dwa_six_{arm}.csv')])
    ok = ok[ok['model'] == 'DWA']
    runs = pd.DataFrame([dict(arm=arm, world=r['world'], path=r['path'], rep=int(r['rep']), **run_row(r))
                         for _, r in ok.iterrows()])
    return runs, ok


def fmt(x):
    x = x.dropna()
    return 'n/a' if not len(x) else f'{x.median():.3g} [{x.quantile(.25):.3g}, {x.quantile(.75):.3g}]'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--out', default=os.path.join(HERE, 'output_p16dwa_six'))
    args = ap.parse_args()
    gains, issues, frames = P.expected_gains(), [], []
    for arm in P.ARMS:
        runs, ok = load(arm)
        frames.append(runs)
        issues += [f'{arm}: {i}' for i in P.check_arm(list(ok['code_state']), gains[arm])]
        if len(ok) != len(SCEN) * REPS:
            issues.append(f'{arm}: {len(ok)} ok runs, expected {len(SCEN) * REPS}')
    runs = pd.concat(frames, ignore_index=True)
    os.makedirs(args.out, exist_ok=True)
    runs.to_csv(os.path.join(args.out, 'six_runs.csv'), index=False, float_format='%.6g')
    g = runs.groupby(['world', 'path', 'arm'])
    summ = pd.concat([g['success'].sum().rename('runs_ok_of_5')] +
                     [g[c].apply(fmt).rename(c) for c in COLS[1:]], axis=1).reset_index()
    summ.to_csv(os.path.join(args.out, 'six_summary.csv'), index=False)
    pd.set_option('display.width', 250)
    print('== DWA seen scenarios, median [Q1, Q3] over 5 repeats (smoothness: successful runs only)\n'
          'success ↑, goals ↑, time ↓, path ↓, accel ↓, reversals/s ↓')
    print(summ.to_string(index=False))
    with open(os.path.join(args.out, 'meta.json'), 'w') as fh:
        json.dump(dict(script='scripts/metrics/p16dwa_six.py', code_commit=P.F.E.code_commit(), gains=gains,
                       issues=issues), fh, indent=2, default=str)
    if issues:
        sys.exit(f'ISSUES, do not report these numbers: {issues}')


if __name__ == '__main__':
    main()
