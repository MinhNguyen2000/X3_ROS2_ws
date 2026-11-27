#!/usr/bin/env python3
"""P6 round 2: score one APF gain set (or, with --model DWA, one P16 DWA parameter set) on the Gazebo tuning set, against the defaults (trial 0 of the study).

Protocol: personal_hub notes/apf_tuning_round2_protocol_20261113.md ("Objective"). Tuning set: multi-goal runs on
7 worlds (1 run each) plus the goal-to-goal set of world_tune2_g2g (25 goals, each from the spawn); 58 legs or goals.

A unit is one leg (multi-goal; legs not attempted after a failure count as failures) or one goal (goal-to-goal).
Violations (any one makes the trial infeasible and stops it):
  collision        any unit ends in a collision
  success:<world>  units reached in a world below the defaults' in that world (checked when the world is complete)
  time             median paired time ratio against the defaults, over units both reach, above TIME_CAP (final only)
Score: S + 0.01 * SPL_s, minus 2 when infeasible. S = units reached / units planned, SPL_s = mean geodesic SPL
of the reached units. Ties (within TIE) go to the larger median run clearance (smallest distance from the robot
centre to any obstacle or wall surface along the recorded track).

Library functions are pure (tables in, numbers out) and tested in test_p6_round2.py. The loaders read the manifest
and the goal-to-goal folder of a trial label (paths below).
Usage: scripts/metrics/p6_round2.py LABEL [--ref t000] [--model APF|DWA]   prints the evaluation of one trial label as JSON.
"""
import argparse, glob, json, os, sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import extract_leg_metrics as E  # noqa: E402
import p14_multigoal as M  # noqa: E402
import shortest_path as SPM  # noqa: E402

TIME_CAP = 1.05
TIE = 1e-4
SPL_WEIGHT = 0.01
MG_WORLDS = ['world_tune2_corridor', 'world_tune2_close', 'world_tune_gap', 'world_tune_clutter', 'world_tune_trap',
             'world_tune2_bench_a', 'world_tune2_bench_b']          # run order: the likeliest to collide first
G2G_WORLD, G2G_GOALS = 'world_tune2_g2g', 25
PLANNED = {'world_tune_clutter': 5, 'world_tune_trap': 4, 'world_tune_gap': 4, 'world_tune2_bench_a': 5,
           'world_tune2_bench_b': 5, 'world_tune2_corridor': 5, 'world_tune2_close': 5, G2G_WORLD: G2G_GOALS}
N_UNITS = sum(PLANNED.values())                                       # 58
MG_DIR = os.path.join(E.REPO, 'scripts', 'batch_runs')
MODEL = 'APF'                                    # planner being tuned (--model); DWA for P16
RUNS = {'APF': 'p6r2', 'DWA': 'p16dwa'}          # file tag of each planner's tuning runs


def manifest_of(label):
    return os.path.join(MG_DIR, f'manifest_{RUNS[MODEL]}_{label}.csv')


def g2g_dir_of(label):
    return os.path.join(E.REPO, f'trial_results_{RUNS[MODEL]}', label, 'g2g')

# ---------------------------------------------------------------------------------------------- clearance


def clearance(xy, obstacles):
    """Smallest distance from points xy (n, 2) to any obstacle surface (boxes and cylinders, odom frame)."""
    xy = np.asarray(xy, float)
    best = np.full(len(xy), np.inf)
    for o in obstacles:
        if o['kind'] == 'cylinder':
            d = np.hypot(xy[:, 0] - o['cx'], xy[:, 1] - o['cy']) - o['r']
        else:
            c, s = np.cos(o['yaw']), np.sin(o['yaw'])
            dx, dy = xy[:, 0] - o['cx'], xy[:, 1] - o['cy']
            lx, ly = c * dx + s * dy, -s * dx + c * dy
            ex, ey = np.abs(lx) - o['hx'], np.abs(ly) - o['hy']
            d = np.hypot(np.maximum(ex, 0), np.maximum(ey, 0)) + np.minimum(np.maximum(ex, ey), 0)
        best = np.minimum(best, d)
    return float(best.min()) if len(best) else float('nan')

# ---------------------------------------------------------------------------------------------- scoring (pure)


def _reached(df):
    return df['outcome'] == 'reached'


def per_world(df):
    return {w: int(_reached(g).sum()) for w, g in df.groupby('world')}


def time_ratio(df, ref):
    """Median over units both reach of duration / default duration (per (world, unit), median over rows)."""
    a = df[_reached(df)].groupby(['world', 'unit'])['duration'].median()
    b = ref[_reached(ref)].groupby(['world', 'unit'])['duration'].median()
    both = a.index.intersection(b.index)
    return float(np.median(a.loc[both].values / b.loc[both].values)) if len(both) else None


def run_clearance(df):
    """Median over worlds of the median over runs in the world of the run's smallest obstacle distance."""
    if 'clearance' not in df or df['clearance'].isna().all():
        return None
    runs = df.drop_duplicates(['world', 'run_id']).dropna(subset=['clearance'])
    return float(runs.groupby('world')['clearance'].median().median())


def violations(df, ref, final=True):
    """Violations of a (possibly partial) unit table against the defaults' table."""
    out = []
    if (df['outcome'] == 'collision').any():
        out.append('collision')
    mine, theirs = per_world(df), per_world(ref)
    done = df.groupby('world').size()
    for w, n in theirs.items():
        complete = w in done and done[w] >= PLANNED.get(w, len(ref[ref['world'] == w]))
        if complete and mine.get(w, 0) < n:
            out.append(f'success:{w}')
    if final:
        r = time_ratio(df, ref)
        if r is None or r > TIME_CAP:
            out.append('time')
    return out


def evaluate(df, ref, final=True, n_units=N_UNITS):
    """Metrics, violations and score of a unit table. Units missing from df count as failures."""
    reached = _reached(df)
    S = float(reached.sum()) / n_units
    spl_s = float(df.loc[reached, 'spl_geo'].mean()) if reached.any() else 0.0
    viol = violations(df, ref, final)
    ratio = time_ratio(df, ref)
    return dict(S=S, spl_s=spl_s, units=len(df), reached=int(reached.sum()),
                collisions=int((df['outcome'] == 'collision').sum()),
                timeouts=int((df['outcome'] == 'timeout').sum()),
                time_ratio=ratio, clearance=run_clearance(df), per_world=per_world(df),
                violations=viol, feasible=not viol,
                score=S + SPL_WEIGHT * spl_s - (0.0 if not viol else 2.0))


def better(a, b):
    """True if evaluation a ranks above b: higher score, ties (within TIE) by larger clearance."""
    if abs(a['score'] - b['score']) > TIE:
        return a['score'] > b['score']
    return (a['clearance'] or 0.0) > (b['clearance'] or 0.0)

# ---------------------------------------------------------------------------------------------- loaders


def load_multigoal(label, worlds=MG_WORLDS):
    """Unit table of a trial's multi-goal manifest (worlds not yet run are simply absent)."""
    path = manifest_of(label)
    if not os.path.exists(path):
        return pd.DataFrame(columns=['world', 'unit', 'run_id', 'outcome', 'duration', 'spl_geo', 'clearance'])
    man, ok = M.load_runs([path])
    ok = ok[ok['model'] == MODEL]
    ok = ok[ok['world'].isin(worlds)]
    if ok.empty:
        return pd.DataFrame(columns=['world', 'unit', 'run_id', 'outcome', 'duration', 'spl_geo', 'clearance'])
    sp = {w: SPM.ShortestPath(w) for w in ok['world'].unique()}
    legs = M.legs_of(ok, sp)
    legs = legs[legs['kind'] == legs['kind'].iloc[0]]                    # kinds_of gives one kind per APF or DWA row
    legs['unit'] = legs['path'] + ':' + legs['leg'].astype(str)
    legs['run_id'] = legs['world'] + ':' + legs['path'] + ':' + legs['rep'].astype(str)
    clr = {}
    for run in ok.itertuples():
        with open(os.path.join(E.REPO, run.saved_file)) as fh:
            poses = json.load(fh)['poses']
        obs = SPM.load_obstacles(run.world)
        clr[f'{run.world}:{run.path}:{run.rep}'] = clearance([[p['x'], p['y']] for p in poses], obs)
    legs['clearance'] = legs['run_id'].map(clr)
    return legs[['world', 'unit', 'run_id', 'outcome', 'duration', 'spl_geo', 'clearance']]


def load_g2g(label, folder=None, world=G2G_WORLD, n_goals=G2G_GOALS):
    """Unit table of a trial's goal-to-goal folder; a partial CSV (stopped on a collision) gives its rows."""
    folder = folder or g2g_dir_of(label)
    csvs = sorted(glob.glob(os.path.join(folder, f'{world}_*.csv')))
    csvs = [c for c in csvs if not c.endswith('_meta.json')]
    if not csvs:
        return pd.DataFrame(columns=['world', 'unit', 'run_id', 'outcome', 'duration', 'spl_geo', 'clearance'])
    df = pd.read_csv(csvs[-1])
    sp = SPM.ShortestPath(world)
    obs = SPM.load_obstacles(world)
    ok = df['success'].astype(bool)
    L_straight = np.hypot(df['goal_x'], df['goal_y'])
    L_geo = np.maximum([sp.length((0.0, 0.0), (x, y))[0] for x, y in zip(df['goal_x'], df['goal_y'])], L_straight)
    spl = E.spl(ok, pd.Series(L_geo, index=df.index), df['distance_traveled_odom'])
    outcome = np.where(ok, 'reached', df['failure_reason'].map(lambda m: E.failure_type(m) or 'other'))
    clr = []
    for r in df.itertuples():
        f = os.path.join(folder, 'timeseries', f'{world}_{MODEL}_trial{int(r.trial_idx):03d}.json')
        try:
            with open(f) as fh:
                ts = json.load(fh)['gt_odom']
            clr.append(clearance([[p['x'], p['y']] for p in ts], obs))
        except (OSError, KeyError, ValueError):
            clr.append(np.nan)
    return pd.DataFrame(dict(world=world, unit=df['trial_idx'].astype(int).astype(str),
                             run_id=world + ':g2g:' + df['trial_idx'].astype(int).astype(str),
                             outcome=outcome, duration=df['travel_time'].values, spl_geo=np.asarray(spl),
                             clearance=clr))


def load_trial(label):
    return pd.concat([load_multigoal(label), load_g2g(label)], ignore_index=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('label')
    ap.add_argument('--ref', default='t000')
    ap.add_argument('--partial', action='store_true', help='trial still running: no time-cap check')
    ap.add_argument('--model', default='APF', choices=sorted(RUNS), help='planner being tuned')
    args = ap.parse_args()
    global MODEL
    MODEL = args.model
    res = evaluate(load_trial(args.label), load_trial(args.ref), final=not args.partial)
    print(json.dumps(res, indent=2, default=float))


if __name__ == '__main__':
    main()
