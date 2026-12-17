#!/usr/bin/env python3
"""P16, final DWA evaluation on the fresh test worlds: F (tuned pick) against D (defaults).

Protocol: personal_hub projects/drl_action_space_nav/notes/dwa_tuning_protocol_amendment_20261216.md. Runs:
scripts/run_p16dwa_final.sh. Measures, pairing, bootstrap and the three improvement criteria are P6 round 2's,
imported from p6r2_final.py: F counts as an improvement only if (1) collisions per 100 legs are not higher than D's,
(2) goals reached is not lower than D's in any world, (3) the bootstrap interval of the SPL-of-reached-legs
difference F - D, on the legs both reach, lies above 0.

Each arm must carry one code_state with its expected parameters and the tuned DWA code, and 50 ok runs; otherwise
the script writes its tables, prints the issues and exits non-zero.
Usage: scripts/metrics/p16dwa_final.py [--out scripts/metrics/output_p16dwa_final] [--n-boot 10000]
"""
import argparse, datetime, json, os, sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import p6r2_final as F  # noqa: E402

ARMS = ('D', 'F')
DEFAULTS = dict(beta=1.0, gamma=0.5, clearance_cap=1.5, safety_margin=0.05)    # tune_dwa_gazebo.py trial 0
CODE = ('dwa_node:5ae4cb0b9e', 'dwa_core:cac023e26c')                          # the code the search tuned
SELECTION = os.path.join(F.BATCH, 'p16dwa', 'selection.json')


def expected_gains(selection=SELECTION):
    with open(selection) as fh:
        picked = json.load(fh)['picked']
    if not picked:
        sys.exit('no set beat the defaults, so there is no comparison to analyse')
    return {'D': dict(DEFAULTS), 'F': picked['gains']}


def check_arm(states, gains):
    """One code_state per arm, with every expected parameter at its value and the tuned DWA code."""
    issues = F.H.check_code_states(states, gains)
    for s in set(states):
        missing = [k for k in gains if k not in F.H.S.params_of(s)]
        if missing:
            issues.append(f'parameters not recorded: {missing}')
        issues += [f'code is not {c}' for c in CODE if c not in s]
    return issues


def test_set(out, n_boot, rng, gains):
    legs_all, issues, meta = [], {}, {}
    for arm in ARMS:
        legs, ok, man = F.load_arm(arm, f'manifest_p16dwa_final_{arm}.csv', F.TEST_WORLDS, model='DWA')
        issues[arm] = check_arm(list(ok['code_state']), gains[arm])
        if len(ok) != len(F.TEST_WORLDS) * F.REPS:
            issues[arm].append(f'{len(ok)} ok runs, expected {len(F.TEST_WORLDS) * F.REPS}')
        legs_all.append(legs)
        meta[arm] = dict(rows=len(man), ok=len(ok), not_ok=int((man['status'] != 'ok').sum()),
                         code_state=sorted(set(ok['code_state'])))
    legs = pd.concat(legs_all, ignore_index=True)
    pw = F.per_world(legs)
    summ = F.summary(pw)
    comp = F.compare(pw, legs, n_boot, rng, 'F', 'D')
    for name, df in {'test_legs.csv': legs, 'test_runs.csv': F.M.runs_of(legs), 'test_per_world.csv': pw,
                     'test_summary.csv': summ}.items():
        df.to_csv(os.path.join(out, name), index=False, float_format='%.6g')
    pd.set_option('display.width', 220)
    print('== DWA fresh test set (10 worlds x 5 repeats per arm); median [Q1, Q3] over worlds')
    s = summ.assign(v=lambda d: d.apply(lambda r: f"{r['median']:.4g} [{r['q1']:.4g}, {r['q3']:.4g}]"
                                        if not np.isnan(r['median']) else f"{r['mean']:.4g}", axis=1))
    print(s.pivot(index='kind', columns='metric', values='v').to_string())
    print('-- F_vs_D:', json.dumps(comp, indent=1, default=float))
    return dict(meta=meta, issues=issues, comparison=comp)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--out', default=os.path.join(HERE, 'output_p16dwa_final'))
    ap.add_argument('--n-boot', type=int, default=10000)
    args = ap.parse_args()
    gains = expected_gains()
    os.makedirs(args.out, exist_ok=True)
    result = dict(script='scripts/metrics/p16dwa_final.py', code_commit=F.E.code_commit(),
                  generated=datetime.datetime.now().isoformat(timespec='seconds'), n_boot=args.n_boot,
                  bootstrap_rng_seed=F.SEED, gains=gains)
    result['test'] = test_set(args.out, args.n_boot, np.random.default_rng(F.SEED), gains)
    with open(os.path.join(args.out, 'meta.json'), 'w') as fh:
        json.dump(result, fh, indent=2, default=str)
    if any(result['test']['issues'].values()):
        sys.exit(f"ISSUES, do not report these numbers: {result['test']['issues']}")


if __name__ == '__main__':
    main()
