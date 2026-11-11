#!/usr/bin/env python3
"""P6 held-out confirmation in Gazebo: tuned APF (stage-2 choice, trial 75) against default APF rerun in the same
batches (personal_hub notes/apf_tuning_heldout_comparison_20261110.md). Runs: scripts/run_p6_heldout.sh.

Measures and aggregation are the P14 ones, computed with the same functions:
  - multi-goal: p14_multigoal.legs_of / runs_of and extract_leg_metrics.multigoal_units (world_4/path1 run but left
    out of units and summary), one unit per repeat;
  - goal-to-goal: p14_g2g.load_trials and extract_leg_metrics.g2g_units, one unit per run of 139 goals;
  - summary: extract_leg_metrics.summarize (mean, median [Q1, Q3], bootstrap CI over units), kinds apf_default and
    apf_tuned; two-sided Mann-Whitney U between the two kinds (5 units each) when scipy loads.
Also: per (scenario, repeat) or per goal, how often each side reaches what the other misses, and a check that
every run of one kind carries one code_state with the expected gains.

Usage: scripts/metrics/p6_heldout.py [mg|g2g|all] [--out scripts/metrics/output_p6_heldout] [--n-boot 10000]
"""
import argparse, datetime, json, os, sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import extract_leg_metrics as E  # noqa: E402
import p14_multigoal as M  # noqa: E402
import p14_g2g as G  # noqa: E402
import p6_stage2 as S  # noqa: E402
from shortest_path import OBSTACLE_TOLERANCE, ShortestPath  # noqa: E402

SIDES = ('default', 'tuned')
TUNED = 't75'
MG_METRICS = ['run_success', 'goal_completion', 'collisions_per_100_legs', 'timeouts_per_100_legs',
              'spl_geo', 'spl_geo_reached', 'spl_straight']
G2G_METRICS = ['success_rate', 'spl_geo', 'spl_straight', 'n_collision', 'n_timeout']


def expected_gains():
    c = {c['label']: c for c in json.load(open(S.CANDIDATES))['candidates']}
    return {'default': c['default']['gains'], 'tuned': c[TUNED]['gains']}


def check_code_states(states, gains):
    """One code_state per side, carrying that side's gains (default runs: the node defaults or none passed)."""
    issues = []
    if len(set(states)) != 1:
        issues.append(f'{len(set(states))} code_states')
    for s in set(states):
        p = S.params_of(s)
        bad = [k for k, v in gains.items() if k in p and not np.isclose(p[k], v, rtol=1e-12, atol=0)]
        missing = [k for k, v in gains.items() if k not in p]
        if bad or (missing and len(missing) != len(gains)):
            issues.append(f'gains differ: {bad or missing}')
    return issues


def mwu(units, metrics):
    try:
        from scipy.stats import mannwhitneyu
    except Exception as e:      # the system scipy may not load against numpy 2
        print('Mann-Whitney U skipped:', e)
        return pd.DataFrame()
    rows = []
    for m in metrics:
        x = units.loc[units['kind'] == 'apf_tuned', m].dropna()
        y = units.loc[units['kind'] == 'apf_default', m].dropna()
        if len(x) and len(y):
            r = mannwhitneyu(x, y, alternative='two-sided')
            rows.append(dict(metric=m, n_tuned=len(x), n_default=len(y), U=r.statistic, p=r.pvalue))
    return pd.DataFrame(rows)


def show(summary, metrics):
    s = summary.assign(v=lambda d: d.apply(lambda r: f"{r['median']:.4g} [{r['q1']:.4g}, {r['q3']:.4g}]", axis=1))
    return s.pivot(index='kind', columns='metric', values='v')[[m for m in metrics if m in set(s['metric'])]]


def multigoal(out, n_boot, rng, gains):
    legs_all, issues, meta = [], {}, {}
    for side in SIDES:
        path = os.path.join(E.REPO, 'scripts', 'batch_runs', f'manifest_p6_heldout_{side}.csv')
        man, ok = M.load_runs([path])
        issues[side] = check_code_states(list(ok['code_state']), gains[side])
        have = len(ok)
        if have != 35:
            issues[side].append(f'{have} ok runs, expected 35')
        sp = {w: ShortestPath(w, OBSTACLE_TOLERANCE) for w in sorted(ok['world'].unique())}
        legs = M.legs_of(ok, sp)
        legs['kind'] = f'apf_{side}'
        legs_all.append(legs)
        meta[side] = dict(manifest=os.path.relpath(path, E.REPO), rows=len(man), ok=have,
                          not_ok=int((man['status'] != 'ok').sum()), code_state=sorted(set(ok['code_state'])))
    legs = pd.concat(legs_all, ignore_index=True)
    runs = M.runs_of(legs)
    units = E.multigoal_units(legs, runs)
    summary = E.summarize(units, MG_METRICS, n_boot, rng)
    test = mwu(units, MG_METRICS)
    # paired by (world, path, rep): goals reached by each side
    g = runs.pivot_table(index=['world', 'path', 'rep'], columns='kind', values='goals_reached')
    paired = dict(runs=len(g), tuned_more=int((g['apf_tuned'] > g['apf_default']).sum()),
                  default_more=int((g['apf_default'] > g['apf_tuned']).sum()),
                  equal=int((g['apf_default'] == g['apf_tuned']).sum()))
    per_scen = runs.groupby(['kind', 'world', 'path']).agg(
        runs=('success', 'size'), success=('success', 'sum'), goals=('goals_reached', 'sum'),
        legs=('n_legs', 'sum'), fail=('failure_type', lambda x: ','.join(v for v in x if v))).reset_index()
    for name, df in {'mg_legs.csv': legs, 'mg_runs.csv': runs, 'mg_units.csv': units, 'mg_summary.csv': summary,
                     'mg_mwu.csv': test, 'mg_per_scenario.csv': per_scen}.items():
        df.to_csv(os.path.join(out, name), index=False, float_format='%.6g')
    pd.set_option('display.width', 220)
    print('== multi-goal (world_4/path1 out of units and summary, as in P14)')
    print(show(summary, MG_METRICS).to_string())
    if len(test):
        print(test.to_string(index=False))
    print('paired (world, path, rep), goals reached:', paired)
    print(per_scen.to_string(index=False))
    return dict(meta=meta, issues=issues, paired=paired)


def goal_to_goal(out, n_boot, rng, gains):
    G.DATA = os.path.join(E.REPO, 'trial_results_p6')
    G.kinds_of = lambda unit: ('apf', ['apf_tuned' if unit.startswith('APF_tuned') else 'apf_default'])
    sp = ShortestPath('world_1', OBSTACLE_TOLERANCE)
    trials, incomplete = G.load_trials(sp)
    issues, meta = {}, {}
    for side in SIDES:
        states = []
        for d in sorted(os.listdir(G.DATA)):
            if d.startswith(f'APF_{side}_run') and d not in incomplete:
                csv = sorted(f for f in os.listdir(os.path.join(G.DATA, d)) if f.endswith('.csv'))[-1]
                states += list(pd.read_csv(os.path.join(G.DATA, d, csv))['code_state'])
        issues[side] = check_code_states(states, gains[side])
        meta[side] = dict(units=int((trials['kind'] == f'apf_{side}').sum() // G.N_GOALS),
                          code_state=sorted(set(states)))
    if incomplete:
        issues['incomplete_units'] = incomplete
    units = E.g2g_units(trials)
    summary = E.summarize(units, G2G_METRICS, n_boot, rng)
    test = mwu(units, G2G_METRICS)
    # per goal: share of runs that reach it
    p = trials.pivot_table(index='trial_idx', columns='kind', values='success', aggfunc='mean')
    per_goal = dict(goals=len(p), tuned_higher=int((p['apf_tuned'] > p['apf_default']).sum()),
                    default_higher=int((p['apf_default'] > p['apf_tuned']).sum()),
                    equal=int((p['apf_tuned'] == p['apf_default']).sum()),
                    tuned_never=int((p['apf_tuned'] == 0).sum()), default_never=int((p['apf_default'] == 0).sum()))
    fails = trials[~trials['success']].groupby(['kind', 'failure_type']).size().rename('n').reset_index()
    for name, df in {'g2g_trials.csv': trials, 'g2g_units.csv': units, 'g2g_summary.csv': summary,
                     'g2g_mwu.csv': test, 'g2g_per_goal.csv': p.reset_index(), 'g2g_failures.csv': fails}.items():
        df.to_csv(os.path.join(out, name), index=False, float_format='%.6g')
    print('== goal-to-goal (world_1, 139 goals)')
    print(show(summary, G2G_METRICS).to_string())
    if len(test):
        print(test.to_string(index=False))
    print('per goal, share of runs reaching it:', per_goal)
    print(fails.to_string(index=False))
    return dict(meta=meta, issues=issues, per_goal=per_goal)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('part', nargs='?', default='all', choices=['mg', 'g2g', 'all'])
    ap.add_argument('--out', default=os.path.join(HERE, 'output_p6_heldout'))
    ap.add_argument('--n-boot', type=int, default=10000)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rng = np.random.default_rng(0)
    gains = expected_gains()
    result = dict(script='scripts/metrics/p6_heldout.py', code_commit=E.code_commit(),
                  generated=datetime.datetime.now().isoformat(timespec='seconds'), n_boot=args.n_boot,
                  bootstrap_rng_seed=0, tuned=TUNED, gains=gains)
    if args.part in ('mg', 'all'):
        result['multigoal'] = multigoal(args.out, args.n_boot, rng, gains)
    if args.part in ('g2g', 'all'):
        result['goal_to_goal'] = goal_to_goal(args.out, args.n_boot, rng, gains)
    name = 'meta.json' if args.part == 'all' else f'meta_{args.part}.json'
    json.dump(result, open(os.path.join(args.out, name), 'w'), indent=2, default=str)
    for part in ('multigoal', 'goal_to_goal'):
        if part in result and any(result[part]['issues'].values()):
            print(f'ISSUES ({part}):', result[part]['issues'])


if __name__ == '__main__':
    main()
