#!/usr/bin/env python3
"""P16: Optuna search of the DWA weights in Gazebo under the P6 round-2 protocol, and the selection among its best trials.

Protocol: personal_hub projects/msc_thesis/notes/dwa_tuning_protocol_20261127.md (read it first). The study, trial
loop, stopping rule and selection are scripts/tune_apf_gazebo.py's, run with DWA's defaults, ranges, commands and
output names set below; the scorer is scripts/metrics/p6_round2.py --model DWA. Same venv and commands:
    ~/ROS2_DRL_Navigation/.venv/bin/python scripts/tune_dwa_gazebo.py dry-run|search|select [--max-new N]
Every command that starts Gazebo needs the owner's go. Output: scripts/batch_runs/p16dwa/study.db,
scripts/batch_runs/manifest_p16dwa_<label>.csv, trial_results_p16dwa/<label>/g2g.
"""
import json, os, subprocess, sys

import tune_apf_gazebo as T

TAG = 'p16dwa'
PROTOCOL = 'dwa_tuning_protocol_20261127.md'
T.DEFAULTS = dict(beta=1.0, gamma=0.5, clearance_cap=1.5, safety_margin=0.05)
T.SPACE = dict(beta=(0.5, 2.0), gamma=(0.25, 1.0), clearance_cap=(0.75, 3.0), safety_margin=(0.05, 0.10))
T.ENQUEUED = [T.DEFAULTS]
T.SEED = 20261127
T.STUDY = 'p16_dwa_gazebo'
T.OUT = os.path.join(T.WS, 'scripts', 'batch_runs', TAG)
T.STORAGE = f'sqlite:///{os.path.join(T.OUT, "study.db")}'


def mg_cmd(label, world, params):
    args = ' '.join(f'--classical-param DWA:{k}:={v!r}' for k, v in params.items())
    return (f'python3 scripts/batch_multigoal.py --manifest scripts/batch_runs/manifest_{TAG}_{label}.csv '
            f'--scenarios {world}/path1 --classical DWA --only-model DWA --classical-reps 1 {args}')


def g2g_cmd(label, params):
    args = '--planner DWA ' + ' '.join(f'--planner-param {k}:={v!r}' for k, v in params.items())
    return f'scripts/run_p6r2_g2g.sh trial_results_{TAG}/{label}/g2g {T.G2G_WORLD} {T.G2G_GOALS} {args}'


def score(label, partial=False):
    cmd = ['python3', os.path.join(T.HERE, 'metrics', 'p6_round2.py'), label, '--ref', T.REF, '--model', 'DWA']
    if partial:
        cmd.append('--partial')
    p = subprocess.run(cmd, capture_output=True, text=True, cwd=T.WS)
    if p.returncode != 0:
        raise RuntimeError(f'scorer failed for {label}: {p.stderr[-500:]}')
    return json.loads(p.stdout)


def guard():
    """code_state records HEAD only: refuse to run with uncommitted code the runs depend on."""
    st = subprocess.run(['git', '-C', T.WS, 'status', '--porcelain', '--', 'src', 'scripts/batch_multigoal.py',
                         'scripts/run_p6r2_g2g.sh', 'scripts/tune_apf_gazebo.py', 'scripts/tune_dwa_gazebo.py',
                         'scripts/metrics/p6_round2.py', 'scripts/metrics/p14_multigoal.py'],
                        capture_output=True, text=True).stdout
    if st.strip():
        sys.exit('uncommitted changes to the code the runs depend on; commit first:\n' + st)


def manifest_ok_worlds(label):
    import csv
    path = os.path.join(T.WS, 'scripts', 'batch_runs', f'manifest_{TAG}_{label}.csv')
    return {r['world'] for r in csv.DictReader(open(path)) if r['status'] == 'ok'} if os.path.exists(path) else set()


def g2g_rows(label):
    import glob
    csvs = sorted(glob.glob(os.path.join(T.WS, f'trial_results_{TAG}', label, 'g2g', f'{T.G2G_WORLD}_*.csv')))
    return sum(1 for _ in open(csvs[-1])) - 1 if csvs else 0


T.mg_cmd, T.g2g_cmd, T.score, T.guard = mg_cmd, g2g_cmd, score, guard
T.manifest_ok_worlds, T.g2g_rows = manifest_ok_worlds, g2g_rows


def dry_run():
    print(f'study {T.STUDY}, storage {T.STORAGE}, sampler TPE seed {T.SEED}, startup {T.STARTUP}, '
          f'{T.SAMPLED} sampled trials, {T.MAX_HOURS} h cap')
    assert all(T.SPACE[k][0] <= v <= T.SPACE[k][1] for k, v in T.DEFAULTS.items())
    print(f'enqueued: trial 0 defaults (reference) {T.DEFAULTS}')
    print('ranges (log scale):', T.SPACE)
    for w in T.MG_WORLDS:
        print('  docker exec', T.CONTAINER, '...', mg_cmd('t000', w, T.DEFAULTS))
    print('  docker exec', T.CONTAINER, '...', g2g_cmd('t000', T.DEFAULTS))


def select():
    out = T.select()
    out['protocol'] = PROTOCOL
    with open(os.path.join(T.OUT, 'selection.json'), 'w') as f:
        json.dump(out, f, indent=2, default=float)
    return out


def main():
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('command', choices=['dry-run', 'search', 'select'])
    ap.add_argument('--max-new', type=int, default=None,
                    help='search: run at most this many new trials in this invocation (1 = only the defaults trial 0)')
    args = ap.parse_args()
    if args.command == 'dry-run':
        return dry_run()
    guard()
    T.search(max_new=args.max_new) if args.command == 'search' else select()


if __name__ == '__main__':
    main()
