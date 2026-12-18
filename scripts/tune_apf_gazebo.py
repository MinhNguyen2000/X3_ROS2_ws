#!/usr/bin/env python3
"""P6 round 2: Optuna search of the APF gains in Gazebo, and the selection among its best trials.

Protocol: personal_hub notes/apf_tuning_round2_protocol_20261113.md (read it first: objective, ranges, budget,
selection). Needs optuna, so run it with the ROS2_DRL_Navigation venv:
    ~/ROS2_DRL_Navigation/.venv/bin/python scripts/tune_apf_gazebo.py <command> [options]
Commands:
    dry-run   print the plan (ranges, enqueued trials, the commands of trial 0) and run nothing
    search    run the study: trial 0 = defaults (the reference), trials 1 and 2 = hybrids, then TPE trials
              (--max-new 1 runs only trial 0, the first live run and the time measurement)
    select    rerun the 3 best feasible trials 3 times each and pick the final gain set (protocol "Selection")
Each trial runs the 7 multi-goal tuning worlds (scripts/batch_multigoal.py, one run each) and the goal-to-goal
tuning set (scripts/run_p6r2_g2g.sh), inside the dev container, and stops at the first violation (collision; fewer
units reached than the defaults in a finished world). Scoring: scripts/metrics/p6_round2.py. Every command that
starts Gazebo needs the owner's go; resumable (finished worlds of a trial are skipped).
Output: scripts/batch_runs/p6r2/study.db (Optuna), manifest_p6r2_<label>.csv, trial_results_p6r2/<label>/g2g.
"""
import argparse, json, os, subprocess, sys, time
from datetime import datetime

import optuna

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..'))
NAME = os.path.basename(WS)
WT_C = f'/X3_ROS2_ws/.claude/worktrees/{NAME}'            # the same worktree inside the container
CONTAINER = 'relaxed_shaw'

DEFAULTS = dict(k_att=10.0, att_cap=10.0, k_rep=0.3, d_safe=1.0, k_v=1.0, k_w=3.0)
SPACE = dict(k_att=(5.0, 25.0), att_cap=(2.5, 20.0), k_rep=(0.21, 0.6), d_safe=(0.7, 2.0), k_v=(0.35, 2.0),
             k_w=(1.5, 6.0))                              # all log scale, protocol "Search space"
H1 = dict(DEFAULTS, k_att=21.205147245073306, att_cap=3.5050783032501176)
H2 = dict(H1, k_w=3.383000596034297)
ENQUEUED = [DEFAULTS, H1, H2]
SAMPLED = 60
SEED = 20261113
STARTUP = 15
MAX_HOURS = 24
STUDY = 'p6_apf_gazebo_r2'
OUT = os.path.join(WS, 'scripts', 'batch_runs', 'p6r2')
STORAGE = f'sqlite:///{os.path.join(OUT, "study.db")}'
MG_WORLDS = ['world_tune2_corridor', 'world_tune2_close', 'world_tune_gap', 'world_tune_clutter', 'world_tune_trap',
             'world_tune2_bench_a', 'world_tune2_bench_b']
G2G_WORLD, G2G_GOALS = 'world_tune2_g2g', 25
REF = 't000'


def log(msg):
    print(f'{datetime.now():%F_%T} {msg}', flush=True)


def label_of(number, rerun=None):
    return f't{number:03d}' + (f'_r{rerun}' if rerun else '')


def apf_args(gains):
    return ' '.join(f'--apf-param {k}:={v!r}' for k, v in gains.items())


def planner_args(gains):
    return '--planner APF ' + ' '.join(f'--planner-param {k}:={v!r}' for k, v in gains.items())


def container(cmd, timeout, env=''):
    """Run a bash command in the dev container's copy of this worktree; returns (rc, tail of the output)."""
    full = (f'cd {WT_C} && export GIT_DIR=/X3_ROS2_ws/.git/worktrees/{NAME} GZ_HEADLESS=1 {env} && {cmd}')
    p = subprocess.run(['docker', 'exec', CONTAINER, 'bash', '-c', full], capture_output=True, text=True,
                       timeout=timeout)
    return p.returncode, (p.stdout + p.stderr)[-600:]


def mg_cmd(label, world, gains):
    return (f'python3 scripts/batch_multigoal.py --manifest scripts/batch_runs/manifest_p6r2_{label}.csv '
            f'--scenarios {world}/path1 --only-model APF --apf-reps 1 {apf_args(gains)}')


def g2g_cmd(label, gains):
    return (f'scripts/run_p6r2_g2g.sh trial_results_p6r2/{label}/g2g {G2G_WORLD} {G2G_GOALS} {planner_args(gains)}')


def score(label, partial=False):
    cmd = ['python3', os.path.join(HERE, 'metrics', 'p6_round2.py'), label, '--ref', REF]   # system python: pandas
    if partial:
        cmd.append('--partial')
    p = subprocess.run(cmd, capture_output=True, text=True, cwd=WS)
    if p.returncode != 0:
        raise RuntimeError(f'scorer failed for {label}: {p.stderr[-500:]}')
    return json.loads(p.stdout)


def guard():
    """code_state records HEAD only: refuse to run with uncommitted code. Tracked bytecode is restored first."""
    subprocess.run(['git', '-C', WS, 'checkout', '--', 'src/x3_apf_planner/x3_apf_planner/__pycache__/'],
                   capture_output=True)
    st = subprocess.run(['git', '-C', WS, 'status', '--porcelain', '--', 'src', 'scripts/batch_multigoal.py',
                         'scripts/run_p6r2_g2g.sh', 'scripts/tune_apf_gazebo.py', 'scripts/metrics/p6_round2.py'],
                        capture_output=True, text=True).stdout
    if st.strip():
        sys.exit('uncommitted changes to the code the runs depend on; commit first:\n' + st)


def manifest_ok_worlds(label):
    path = os.path.join(WS, 'scripts', 'batch_runs', f'manifest_p6r2_{label}.csv')
    if not os.path.exists(path):
        return set()
    import csv
    return {r['world'] for r in csv.DictReader(open(path)) if r['status'] == 'ok'}


def g2g_rows(label):
    import glob
    d = os.path.join(WS, 'trial_results_p6r2', label, 'g2g')
    csvs = sorted(glob.glob(os.path.join(d, f'{G2G_WORLD}_*.csv')))
    return sum(1 for _ in open(csvs[-1])) - 1 if csvs else 0


def run_trial(label, gains, is_ref):
    """Run the tuning set for one gain set; returns the final or the stopping evaluation."""
    done = manifest_ok_worlds(label)
    for world in MG_WORLDS:
        if world not in done:
            log(f'{label} {world}')
            rc, tail = container(mg_cmd(label, world, gains), timeout=40 * 60)
            if world not in manifest_ok_worlds(label):
                raise RuntimeError(f'{label} {world}: no ok run (rc {rc}): {tail}')
        if not is_ref:
            ev = score(label, partial=True)
            if ev['violations']:
                log(f'{label} stopped after {world}: {ev["violations"]}')
                return ev
    if g2g_rows(label) < G2G_GOALS:
        log(f'{label} {G2G_WORLD}')
        env = '' if is_ref else 'STOP_ON_COLLISION=1'
        rc, tail = container(g2g_cmd(label, gains), timeout=70 * 60, env=env)
        if rc not in (0, 3):
            raise RuntimeError(f'{label} goal-to-goal: rc {rc}: {tail}')
    ev = score(label)
    log(f'{label} score {ev["score"]:.4f} S {ev["S"]:.3f} violations {ev["violations"]}')
    return ev


def attrs(ev, gains, label):
    return dict(label=label, gains=gains, feasible=ev['feasible'], violations=ev['violations'], S=ev['S'],
                spl_s=ev['spl_s'], time_ratio=ev['time_ratio'], clearance=ev['clearance'],
                collisions=ev['collisions'], reached=ev['reached'], per_world=ev['per_world'])


def make_objective(runner):
    def objective(trial):
        gains = {k: trial.suggest_float(k, lo, hi, log=True) for k, (lo, hi) in SPACE.items()}
        label = label_of(trial.number)
        if trial.number == 0 and gains != DEFAULTS:
            raise RuntimeError('trial 0 must be the defaults (the reference); the study was not enqueued as planned')
        ev = runner(label, gains, trial.number == 0)
        for k, v in attrs(ev, gains, label).items():
            trial.set_user_attr(k, v)
        if trial.number == 0 and not ev['feasible'] and ev['violations'] != ['time']:
            log('warning: the defaults trial has violations (expected none against itself)')
        return ev['score']
    return objective


def make_study():
    os.makedirs(OUT, exist_ok=True)
    study = optuna.create_study(study_name=STUDY, storage=STORAGE, direction='maximize', load_if_exists=True,
                                sampler=optuna.samplers.TPESampler(seed=SEED, n_startup_trials=STARTUP))
    if not study.trials:
        for g in ENQUEUED:
            study.enqueue_trial(g, skip_if_exists=True)
    return study


def search(runner=run_trial, max_new=None):
    study = make_study()
    done = len([t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE])
    n = len(ENQUEUED) + SAMPLED - done
    if max_new is not None:
        n = min(n, max_new)
    log(f'study {STUDY}: {done} trials complete, running {max(n, 0)} more (budget {MAX_HOURS} h)')
    if n > 0:
        study.optimize(make_objective(runner), n_trials=n, timeout=MAX_HOURS * 3600)
    return study


def ranked_feasible(study):
    cands = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE and t.number != 0
             and t.user_attrs.get('feasible')]
    return _anchored_rank(cands)


def _anchored_rank(cands, tie=1e-4):
    # Pairwise "within tie, then clearance" is not transitive, so a chain of near-ties could lift a low score into the
    # top. Anchor the band at the best remaining score instead: everything within tie of it is ordered by clearance.
    left, out = sorted(cands, key=lambda t: -t.value), []
    while left:
        band = [t for t in left if left[0].value - t.value <= tie]
        pick = max(band, key=lambda t: t.user_attrs.get('clearance') or 0.0)
        out.append(pick)
        left.remove(pick)
    return out


def select(runner=run_trial, reruns=3, top=3):
    study = make_study()
    cands = ranked_feasible(study)[:top]
    log('top feasible trials: ' + ', '.join(f't{t.number:03d} ({t.value:.4f})' for t in cands))
    results = {t.number: [] for t in cands}
    for r in range(1, reruns + 1):                         # repeat-major
        for t in cands:
            lab = label_of(t.number, r)
            results[t.number].append(runner(lab, t.user_attrs['gains'], False))
    final = []
    for t in cands:
        evs = results[t.number]
        if all(e['feasible'] for e in evs):
            final.append(dict(trial=t.number, gains=t.user_attrs['gains'],
                              mean_score=sum(e['score'] for e in evs) / len(evs),
                              mean_clearance=sum((e['clearance'] or 0.0) for e in evs) / len(evs),
                              scores=[e['score'] for e in evs]))
    final.sort(key=lambda d: (-round(d['mean_score'] / 1e-4), -d['mean_clearance']))
    out = dict(protocol='apf_tuning_round2_protocol_20261113.md', top=[t.number for t in cands],
               reruns=reruns, picked=final[0] if final else None,
               result='final pick' if final else 'no set beat the defaults on success without extra collisions',
               all_reruns={str(k): v for k, v in results.items()})
    with open(os.path.join(OUT, 'selection.json'), 'w') as f:
        json.dump(out, f, indent=2, default=float)
    log(f'selection: {out["result"]}: {out["picked"]}')
    return out


def dry_run():
    print(f'study {STUDY}, storage {STORAGE}, sampler TPE seed {SEED}, startup {STARTUP}, {SAMPLED} sampled trials')
    print('enqueued: trial 0 defaults (reference), trial 1 H1, trial 2 H2')
    for name, g in zip(('defaults', 'H1', 'H2'), ENQUEUED):
        assert all(SPACE[k][0] <= v <= SPACE[k][1] for k, v in g.items()), name
        print(f'  {name}: {g}')
    print('ranges (log scale):', {k: v for k, v in SPACE.items()})
    for w in MG_WORLDS:
        print('  docker exec', CONTAINER, '...', mg_cmd('t000', w, DEFAULTS))
    print('  docker exec', CONTAINER, '...', g2g_cmd('t000', DEFAULTS))
    print(f'  units per trial: 33 multi-goal legs + {G2G_GOALS} goals = 58')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('command', choices=['dry-run', 'search', 'select'])
    ap.add_argument('--max-new', type=int, default=None,
                    help='search: run at most this many new trials in this invocation (1 = only the defaults trial 0)')
    args = ap.parse_args()
    if args.command == 'dry-run':
        return dry_run()
    guard()
    search(max_new=args.max_new) if args.command == 'search' else select()


if __name__ == '__main__':
    main()
