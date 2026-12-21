#!/usr/bin/env python3
"""P6 round 2, final evaluation: F (final pick) against D (defaults) and R (round 1's trial 75, reference only).

Protocol: personal_hub notes/apf_tuning_round2_protocol_20261113.md ("Final evaluation"). Runs: scripts/run_p6r2_final.sh.

  test   fresh test set world_test_01..10 (path1), 5 repeats per arm, manifests manifest_p6r2_final_{D,F,R}.csv.
         Per (arm, world), pooled over the 5 repeats: goals reached (% of legs planned; a leg not attempted after a
         failure counts as a failure), run success, collisions and timeouts per 100 legs attempted, geodesic SPL over
         all legs and over reached legs. Summary: median [Q1, Q3] over worlds, and the pooled counts.
         Paired comparison F - D and R - D per world, SPL of reached legs on the (world, leg) pairs both arms
         reach; paired bootstrap over worlds (10,000 resamples, seed 0, 95 %
         percentile interval of the mean difference). F counts as an improvement only if (1) pooled collisions per
         100 legs of F are not higher than D's, (2) F's goals reached is not lower than D's in any world, (3) the
         interval of the SPL-of-reached-legs difference F - D lies above 0.
  seen   F on the seen benchmarks, labelled seen: multi-goal world_1..5 (7 scenarios x 5 repeats, world_4/path1 out of
         the summary as in P14) and the world_1 139-goal goal-to-goal set (5 runs), with D and R from the round-1 data
         (manifest_p6_heldout_{default,tuned}.csv, trial_results_p6) because apf_node (sha1 072cb1be1f) is unchanged.
         Aggregation as in p6_heldout.py (extract_leg_metrics.multigoal_units, g2g_units, summarize).

Every arm's manifest or units must carry one code_state with the expected gains and apf_node sha1 072cb1be1f.
Library functions are pure and tested in test_p6r2_final.py.
Usage: scripts/metrics/p6r2_final.py [test|seen|seen-mg|all] [--out scripts/metrics/output_p6r2_final] [--n-boot 10000]
"""
import argparse, datetime, json, os, sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import extract_leg_metrics as E  # noqa: E402
import p14_multigoal as M  # noqa: E402
import p14_g2g as G  # noqa: E402
import p6_heldout as H  # noqa: E402
from shortest_path import OBSTACLE_TOLERANCE, ShortestPath  # noqa: E402

ARMS = ('D', 'F', 'R')
TEST_WORLDS = [f'world_test_{i:02d}' for i in range(1, 11)]
APF_NODE_SHA = '072cb1be1f'
REPS = 5
SEED = 0
BATCH = os.path.join(E.REPO, 'scripts', 'batch_runs')
SELECTION = os.path.join(BATCH, 'p6r2', 'selection.json')
MG_METRICS = ['run_success', 'goal_completion', 'collisions_per_100_legs', 'timeouts_per_100_legs',
              'spl_geo', 'spl_geo_reached']
PAIRED = ['goal_completion', 'spl_geo_reached', 'collisions_per_100_legs']


def expected_gains():
    with open(H.S.CANDIDATES) as fh:
        c = {c['label']: c for c in json.load(fh)['candidates']}
    with open(SELECTION) as fh:
        picked = json.load(fh)['picked']['gains']
    return {'D': c['default']['gains'], 'F': picked, 'R': c['t75']['gains']}


def check_arm(states, gains):
    """One code_state per arm with that arm's gains (D: node defaults or none) and the expected apf_node hash."""
    issues = H.check_code_states(states, gains)
    if any(f'apf_node:{APF_NODE_SHA}' not in s for s in states):
        issues.append(f'apf_node is not {APF_NODE_SHA}')
    return issues


# ---------------------------------------------------------------------------------------------- pure functions
def per_world(legs):
    """One row per (arm, world) from a legs table (kind = arm, world, rep, leg, outcome, spl_geo, n_legs).
    A run is a success when all its legs are reached."""
    rows = []
    for (arm, world), d in legs.groupby(['kind', 'world']):
        att = d[d['outcome'] != 'not_attempted']
        reached = d[d['outcome'] == 'reached']
        runs = d.groupby('rep')['outcome'].apply(lambda s: bool((s == 'reached').all()))
        rows.append(dict(
            kind=arm, world=world, runs=len(runs), legs_planned=len(d), legs_attempted=len(att),
            goals_reached=len(reached), n_collision=int((att['outcome'] == 'collision').sum()),
            n_timeout=int((att['outcome'] == 'timeout').sum()),
            goal_completion=100 * len(reached) / len(d), run_success=100 * runs.mean(),
            collisions_per_100_legs=100 * (att['outcome'] == 'collision').sum() / max(len(att), 1),
            timeouts_per_100_legs=100 * (att['outcome'] == 'timeout').sum() / max(len(att), 1),
            spl_geo=float(d['spl_geo'].mean()),
            spl_geo_reached=float(reached['spl_geo'].mean()) if len(reached) else np.nan))
    return pd.DataFrame(rows)


def summary(pw):
    """Median [Q1, Q3] over worlds of each metric, and pooled totals, per arm."""
    rows = []
    for arm, d in pw.groupby('kind'):
        for m in MG_METRICS:
            x = d[m].dropna().to_numpy(float)
            q1, med, q3 = np.percentile(x, [25, 50, 75])
            rows.append(dict(kind=arm, metric=m, n_worlds=len(x), median=med, q1=q1, q3=q3, mean=x.mean()))
        rows.append(dict(kind=arm, metric='pooled_collisions_per_100_legs', n_worlds=len(d), median=np.nan,
                         q1=np.nan, q3=np.nan,
                         mean=100 * d['n_collision'].sum() / max(d['legs_attempted'].sum(), 1)))
        rows.append(dict(kind=arm, metric='pooled_goals_reached_pct', n_worlds=len(d), median=np.nan, q1=np.nan,
                         q3=np.nan, mean=100 * d['goals_reached'].sum() / d['legs_planned'].sum()))
    return pd.DataFrame(rows)


def paired_bootstrap(a, b, n_boot, rng):
    """Mean of a - b over the worlds both have, and the 95 % percentile interval of a paired bootstrap over worlds."""
    d = (a - b).dropna().to_numpy(float)
    if len(d) == 0:
        return dict(n=0, mean=np.nan, lo=np.nan, hi=np.nan)
    boot = rng.choice(d, size=(n_boot, len(d)), replace=True).mean(axis=1)
    lo, hi = np.percentile(boot, [2.5, 97.5])
    return dict(n=len(d), mean=float(d.mean()), lo=float(lo), hi=float(hi))


def shared_leg_spl(legs, test, ref):
    """Per world, the mean SPL of test and of ref on the (world, leg) pairs that both reach in some repeat."""
    m = legs[legs['outcome'] == 'reached'].groupby(['kind', 'world', 'leg'])['spl_geo'].mean().unstack('kind')
    w = m[[test, ref]].dropna().groupby('world').mean()
    return w[test], w[ref]


def compare(pw, legs, n_boot, rng, test='F', ref='D'):
    """Paired comparison test - ref per world, and the three improvement criteria of the protocol."""
    t = pw[pw['kind'] == test].set_index('world')
    r = pw[pw['kind'] == ref].set_index('world')
    values = {m: (t[m], r[m]) for m in PAIRED}
    values['spl_geo_reached'] = shared_leg_spl(legs, test, ref)        # protocol: paired by (world, leg)
    rows = {m: paired_bootstrap(a, b, n_boot, rng) for m, (a, b) in values.items()}
    # each arm's own reached legs, for information only (not a criterion)
    rows['spl_geo_reached_own_legs'] = paired_bootstrap(t['spl_geo_reached'], r['spl_geo_reached'], n_boot,
                                                        np.random.default_rng(SEED))
    pooled = lambda d: 100 * d['n_collision'].sum() / max(d['legs_attempted'].sum(), 1)
    worse = sorted(w for w in t.index.intersection(r.index) if t.loc[w, 'goals_reached'] < r.loc[w, 'goals_reached'])
    c1 = pooled(t) <= pooled(r)
    c2 = not worse
    c3 = bool(rows['spl_geo_reached']['n']) and rows['spl_geo_reached']['lo'] > 0
    return dict(test=test, ref=ref, differences=rows, collisions_per_100_legs=dict(test=pooled(t), ref=pooled(r)),
                worlds_with_fewer_goals=worse, criteria=dict(collisions_not_higher=c1, success_not_lower_anywhere=c2,
                                                             spl_interval_above_zero=c3),
                improvement=bool(c1 and c2 and c3))


# ---------------------------------------------------------------------------------------------- loaders
def load_arm(label, manifest, worlds=None, model='APF'):
    path = manifest if os.path.isabs(manifest) else os.path.join(BATCH, manifest)
    man, ok = M.load_runs([path])
    ok = ok[ok['model'] == model]
    if worlds is not None:
        ok = ok[ok['world'].isin(worlds)]
    sp = {w: ShortestPath(w, OBSTACLE_TOLERANCE) for w in sorted(ok['world'].unique())}
    legs = M.legs_of(ok, sp)
    legs['kind'] = label
    return legs, ok, man


def test_set(out, n_boot, rng, gains):
    legs_all, issues, meta = [], {}, {}
    for arm in ARMS:
        legs, ok, man = load_arm(arm, f'manifest_p6r2_final_{arm}.csv', TEST_WORLDS)
        issues[arm] = check_arm(list(ok['code_state']), gains[arm])
        if len(ok) != len(TEST_WORLDS) * REPS:
            issues[arm].append(f'{len(ok)} ok runs, expected {len(TEST_WORLDS) * REPS}')
        legs_all.append(legs)
        meta[arm] = dict(rows=len(man), ok=len(ok), not_ok=int((man['status'] != 'ok').sum()),
                         code_state=sorted(set(ok['code_state'])))
    legs = pd.concat(legs_all, ignore_index=True)
    pw = per_world(legs)
    summ = summary(pw)
    comp = {f'{a}_vs_D': compare(pw, legs, n_boot, rng, a, 'D') for a in ('F', 'R')}
    runs = M.runs_of(legs)
    for name, df in {'test_legs.csv': legs, 'test_runs.csv': runs, 'test_per_world.csv': pw,
                     'test_summary.csv': summ}.items():
        df.to_csv(os.path.join(out, name), index=False, float_format='%.6g')
    pd.set_option('display.width', 220)
    print('== fresh test set (10 worlds x 5 repeats per arm); median [Q1, Q3] over worlds')
    s = summ.assign(v=lambda d: d.apply(lambda r: f"{r['median']:.4g} [{r['q1']:.4g}, {r['q3']:.4g}]"
                                        if not np.isnan(r['median']) else f"{r['mean']:.4g}", axis=1))
    print(s.pivot(index='kind', columns='metric', values='v').to_string())
    for k, c in comp.items():
        print(f'-- {k}:', json.dumps(c, indent=1, default=float))
    return dict(meta=meta, issues=issues, comparisons=comp)


def seen_multigoal(out, n_boot, rng, gains):
    srcs = {'D': 'manifest_p6_heldout_default.csv', 'F': 'manifest_p6r2_final_seen_F.csv',
            'R': 'manifest_p6_heldout_tuned.csv'}
    legs_all, issues, meta = [], {}, {}
    for arm, f in srcs.items():
        legs, ok, man = load_arm(arm, f)
        issues[arm] = check_arm(list(ok['code_state']), gains[arm])
        if len(ok) != 35:
            issues[arm].append(f'{len(ok)} ok runs, expected 35')
        legs_all.append(legs)
        meta[arm] = dict(manifest=f, ok=len(ok), code_state=sorted(set(ok['code_state'])))
    legs = pd.concat(legs_all, ignore_index=True)
    runs = M.runs_of(legs)
    units = E.multigoal_units(legs, runs)
    summ = E.summarize(units, H.MG_METRICS, n_boot, rng)
    for name, df in {'seen_mg_legs.csv': legs, 'seen_mg_units.csv': units, 'seen_mg_summary.csv': summ}.items():
        df.to_csv(os.path.join(out, name), index=False, float_format='%.6g')
    print('== seen multi-goal (world_1..5, 7 scenarios x 5 repeats; world_4/path1 out of the summary)')
    print(H.show(summ, H.MG_METRICS).to_string())
    return dict(meta=meta, issues=issues)


def seen_g2g(out, n_boot, rng, gains):
    roots = {'D': ('trial_results_p6', 'APF_default'), 'R': ('trial_results_p6', 'APF_tuned'),
             'F': ('trial_results_p6r2_final', 'APF_tuned')}
    sp = ShortestPath('world_1', OBSTACLE_TOLERANCE)
    parts, issues, meta = [], {}, {}
    for arm, (root, prefix) in roots.items():
        G.DATA = os.path.join(E.REPO, root)
        G.kinds_of = lambda unit, arm=arm, prefix=prefix: ('apf', [arm] if unit.startswith(prefix) else [])
        trials, incomplete = G.load_trials(sp)
        trials = trials[trials['kind'] == arm]
        states = []
        for d in sorted(os.listdir(G.DATA)):
            if d.startswith(prefix + '_run') and d not in incomplete:
                csv = sorted(f for f in os.listdir(os.path.join(G.DATA, d)) if f.endswith('.csv'))[-1]
                states += list(pd.read_csv(os.path.join(G.DATA, d, csv))['code_state'])
        issues[arm] = check_arm(states, gains[arm])
        if trials['unit'].nunique() != 5:
            issues[arm].append(f"{trials['unit'].nunique()} complete units, expected 5")
        meta[arm] = dict(units=int(trials['unit'].nunique()), code_state=sorted(set(states)))
        parts.append(trials)
    trials = pd.concat(parts, ignore_index=True)
    units = E.g2g_units(trials)
    summ = E.summarize(units, H.G2G_METRICS, n_boot, rng)
    for name, df in {'seen_g2g_trials.csv': trials, 'seen_g2g_units.csv': units, 'seen_g2g_summary.csv': summ}.items():
        df.to_csv(os.path.join(out, name), index=False, float_format='%.6g')
    print('== seen goal-to-goal (world_1, 139 goals x 5 runs per arm)')
    print(H.show(summ, H.G2G_METRICS).to_string())
    return dict(meta=meta, issues=issues)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('part', nargs='?', default='all', choices=['test', 'seen', 'seen-mg', 'all'])
    ap.add_argument('--out', default=os.path.join(HERE, 'output_p6r2_final'))
    ap.add_argument('--n-boot', type=int, default=10000)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rng = np.random.default_rng(SEED)
    gains = expected_gains()
    result = dict(script='scripts/metrics/p6r2_final.py', code_commit=E.code_commit(),
                  generated=datetime.datetime.now().isoformat(timespec='seconds'), n_boot=args.n_boot,
                  bootstrap_rng_seed=SEED, gains=gains)
    if args.part in ('test', 'all'):
        result['test'] = test_set(args.out, args.n_boot, rng, gains)
    if args.part in ('seen', 'seen-mg', 'all'):
        result['seen_multigoal'] = seen_multigoal(args.out, args.n_boot, rng, gains)
    if args.part in ('seen', 'all'):
        result['seen_goal_to_goal'] = seen_g2g(args.out, args.n_boot, rng, gains)
    json.dump(result, open(os.path.join(args.out, 'meta.json' if args.part == 'all' else f'meta_{args.part}.json'),
                           'w'), indent=2, default=str)
    for part in ('test', 'seen_multigoal', 'seen_goal_to_goal'):
        if part in result and any(result[part]['issues'].values()):
            print(f'ISSUES ({part}):', result[part]['issues'])


if __name__ == '__main__':
    main()
