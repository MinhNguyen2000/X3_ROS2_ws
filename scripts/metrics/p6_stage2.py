#!/usr/bin/env python3
"""P6 stage 2: score the APF candidates on the Gazebo tuning worlds and pick "tuned APF".

Protocol: personal_hub projects/springer_autonomous_robots_2026/notes/apf_tuning_protocol_20261110.md (stage 2)
with the time cap of apf_tuning_protocol_v2_20261110.md. Candidates and gains: scripts/p6_stage2_candidates.json.
Runs: scripts/run_p6_stage2.sh, one manifest per candidate, scripts/batch_runs/manifest_p6s2_<label>.csv.

Per candidate, over all its runs (legs not attempted after a failure count as failures):
  S         legs reached / legs planned
  SPL_s     mean geodesic SPL of the reached legs (p14_multigoal / extract_leg_metrics definition)
  C         collision legs / legs planned
  time ratio  for each (world, path, leg), the median leg time over the repeats that reached it; divided by the
            default candidate's time on the same leg; the median over the legs both reach (v2)
  score     S + 0.01 * SPL_s, minus 2 when C > 1 % of legs or the time ratio is above 1.05 (or undefined)
Choice: the highest score; ties go to the higher stage-1 score. Leg times are wall clock (server log timestamps).

Usage: scripts/metrics/p6_stage2.py [--manifests label=path ...] [--reps 3] [--out scripts/metrics/output_p6]
Without --manifests every candidate's default manifest is read.
"""
import argparse, json, os, re, sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import p14_multigoal as M  # noqa: E402
import extract_leg_metrics as E  # noqa: E402
from shortest_path import ShortestPath  # noqa: E402

CANDIDATES = os.path.join(E.REPO, 'scripts', 'p6_stage2_candidates.json')
SCENARIOS = [('world_tune_clutter', 'path1'), ('world_tune_trap', 'path1'), ('world_tune_gap', 'path1')]
COLLISION_CAP = 0.01
TIME_CAP = 1.05
REFERENCE = 'default'


def manifest_of(label):
    return os.path.join(E.REPO, 'scripts', 'batch_runs', f'manifest_p6s2_{label}.csv')


def params_of(code_state):
    """Gains in a classical code_state '<HEAD>+apf_node:<sha> [k:=v ...]' as floats."""
    m = re.search(r'\[(.*)\]', code_state or '')
    return {k: float(v) for k, v in (kv.split(':=') for kv in m.group(1).split())} if m else {}


def check_runs(label, gains, man, ok, reps):
    """Problems with a candidate's manifest: wrong gains, mixed code states, missing runs."""
    issues = []
    states = set(ok['code_state'])
    if len(states) > 1:
        issues.append(f'{len(states)} different code_states')
    for s in states:
        p = params_of(s)
        bad = [k for k, v in gains.items() if k not in p or not np.isclose(p[k], v, rtol=1e-12, atol=0)]
        if bad:
            issues.append(f'gains differ from the candidates file: {bad}')
    have = set(zip(ok['world'], ok['path'], ok['rep']))
    missing = [(w, p, r) for w, p in SCENARIOS for r in range(1, reps + 1) if (w, p, r) not in have]
    if missing:
        issues.append(f'{len(missing)} runs missing or not ok: {missing}')
    return issues


def leg_times(legs):
    """Median leg time over the repeats that reached it, per (world, path, leg)."""
    r = legs[legs['outcome'] == 'reached']
    return r.groupby(['world', 'path', 'leg'])['duration'].median()


def time_ratio(times, ref_times):
    both = times.index.intersection(ref_times.index)
    if len(both) == 0:
        return None
    return float(np.median(times.loc[both].values / ref_times.loc[both].values))


def score(S, C, spl_s, ratio):
    infeasible = C > COLLISION_CAP or ratio is None or ratio > TIME_CAP
    return S + 0.01 * spl_s - (2.0 if infeasible else 0.0)


def summarize(legs_by_label, stage1, reference=REFERENCE):
    """One row per candidate from its leg table (columns world, path, rep, leg, outcome, duration, spl_geo)."""
    ref_times = leg_times(legs_by_label[reference])
    rows = []
    for label, legs in legs_by_label.items():
        n = len(legs)
        reached = legs['outcome'] == 'reached'
        S = float(reached.mean()) if n else 0.0
        C = float((legs['outcome'] == 'collision').mean()) if n else 0.0
        spl_s = float(legs.loc[reached, 'spl_geo'].mean()) if reached.any() else 0.0
        ratio = time_ratio(leg_times(legs), ref_times)
        runs = legs.groupby(['world', 'path', 'rep'])
        rows.append(dict(
            label=label, legs=n, runs=runs.ngroups, reached=int(reached.sum()),
            collisions=int((legs['outcome'] == 'collision').sum()),
            timeouts=int((legs['outcome'] == 'timeout').sum()),
            runs_complete=int(runs['outcome'].apply(lambda o: (o == 'reached').all()).sum()),
            S=round(S, 4), C=round(C, 4), spl_s=round(spl_s, 4),
            time_ratio=None if ratio is None else round(ratio, 4),
            score=round(score(S, C, spl_s, ratio), 6), stage1_score=stage1.get(label),
            **{f'S_{w.replace("world_tune_", "")}': round(float((g['outcome'] == 'reached').mean()), 4)
               for w, g in legs.groupby('world')}))
    out = pd.DataFrame(rows).sort_values(['score', 'stage1_score'], ascending=False, kind='stable')
    out.insert(0, 'rank', range(1, len(out) + 1))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--manifests', nargs='+', metavar='LABEL=PATH',
                    help='override manifests (default: every candidate, manifest_p6s2_<label>.csv)')
    ap.add_argument('--reps', type=int, default=3)
    ap.add_argument('--out', default=os.path.join(HERE, 'output_p6'))
    args = ap.parse_args()

    cands = {c['label']: c for c in json.load(open(CANDIDATES))['candidates']}
    if args.manifests:
        paths = dict(m.split('=', 1) for m in args.manifests)
    else:
        paths = {label: manifest_of(label) for label in cands}
    unknown = set(paths) - set(cands)
    if unknown or REFERENCE not in paths:
        sys.exit(f'labels must come from {CANDIDATES} and include {REFERENCE!r}; got {sorted(paths)}')

    sp = {w: ShortestPath(w) for w, _ in SCENARIOS}
    legs_by_label, issues = {}, {}
    for label, path in paths.items():
        man, ok = M.load_runs([path])
        ok = ok[ok['model'] == 'APF']
        issues[label] = check_runs(label, cands[label]['gains'], man, ok, args.reps)
        legs = M.legs_of(ok, sp)
        legs_by_label[label] = legs.assign(label=label)

    table = summarize(legs_by_label, {k: c['stage1_score'] for k, c in cands.items()})
    table['issues'] = table['label'].map(lambda l: '; '.join(issues[l]))
    os.makedirs(args.out, exist_ok=True)
    pd.concat(legs_by_label.values()).to_csv(os.path.join(args.out, 'stage2_legs.csv'), index=False)
    table.to_csv(os.path.join(args.out, 'stage2_candidates.csv'), index=False)
    best = table.iloc[0]
    result = {'protocol': 'apf_tuning_protocol_20261110.md stage 2 + apf_tuning_protocol_v2_20261110.md',
              'manifests': paths, 'reps': args.reps, 'collision_cap': COLLISION_CAP, 'time_cap': TIME_CAP,
              'all_complete': not any(issues.values()),
              'chosen': {'label': best['label'], 'trial': cands[best['label']]['trial'],
                         'gains': cands[best['label']]['gains'], 'score': float(best['score'])},
              'table': json.loads(table.to_json(orient='records'))}
    with open(os.path.join(args.out, 'stage2_result.json'), 'w') as f:
        json.dump(result, f, indent=2)
    pd.set_option('display.width', 220)
    print(table.to_string(index=False))
    if not result['all_complete']:
        print('\nNOT COMPLETE: the choice is provisional (see the issues column)')
    print(f"\nchosen: {best['label']} (score {best['score']})")


if __name__ == '__main__':
    main()
