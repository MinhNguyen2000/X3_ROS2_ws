#!/usr/bin/env python3
"""Overview figures of every world and episode set used in the P6 APF tuning, one figure per (round, stage, simulator).

One style everywhere: red obstacles, green numbered goal circles, dashed grey path, red triangle for the start, black arena
frame. Each figure title says the round, the stage, the simulator and whether the set is for tuning or for evaluation.
  Round 1  stage 1        MuJoCo  tuning     Optuna search, the same 100 episodes for every trial (seed 11 shown)
  Round 1  held-out       MuJoCo  evaluation report seeds 1073 to 1092, run once (seed 1073 shown)
  Round 1  stage 2        Gazebo  selection  6 candidates on 3 tuning worlds
  Round 1  held-out       Gazebo  evaluation world_1 to world_5 multi-goal and the world_1 139-goal set, run once
  Round 2  tuning         Gazebo  tuning     63-trial search and selection reruns (no MuJoCo in round 2)
  Round 2  final          Gazebo  evaluation 10 fresh test worlds (plus the seen benchmarks of round 1)
MuJoCo layouts come from output_p6_overview/mujoco_layouts.json (export_p6_mujoco_layouts.py); Gazebo worlds from the SDF,
paths and goal files in the repo. Usage: scripts/worlds/plot_p6_world_overview.py [--out DIR]
"""
import argparse, json, os, sys, textwrap

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(WS, 'scripts', 'viz'))
sys.path.insert(0, os.path.join(WS, 'scripts', 'metrics'))
import viz_common as VC  # noqa: E402
from shortest_path import SPAWN_XY  # noqa: E402

WORLDS = os.path.join(WS, 'src', 'x3_description', 'worlds')
PATHS = os.path.join(WS, 'src', 'x3_nav_bringup', 'paths')
GOALS = os.path.join(WS, 'src', 'x3_experiment_runner', 'goals')
DEFAULT_OUT = os.path.join(HERE, 'output_p6_overview')
GREEN_EDGE, GREEN_FACE = '#1C7826', '#3EA047'


def goal_circle(ax, x, y, tol, label=None, fs=13):
    alpha = 0.4 if tol > 0.2 else 0.65           # small tolerance circles (MuJoCo goals, goal-to-goal dots) need more fill to show
    ax.add_patch(patches.Circle((x, y), tol, linewidth=1, linestyle='--', edgecolor=GREEN_EDGE, facecolor=GREEN_FACE,
                                alpha=alpha, zorder=10))
    if label is not None:
        ax.annotate(str(label), xy=(x, y), ha='center', va='center', fontsize=fs, fontweight='bold', color='black', zorder=11)


def start_marker(ax, x, y, heading_deg=0.0, ms=11):
    ax.plot([x], [y], marker=(3, 0, heading_deg - 90), ms=ms, color='C3', zorder=12)


def frame(ax, title):
    ax.add_patch(patches.Rectangle((-4.0, -4.0), 8.0, 8.0, fill=False, lw=2, ec='k'))
    ax.set_xlim(-4.2, 4.2); ax.set_ylim(-4.2, 4.2); ax.set_aspect('equal')
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(title, fontsize=11)


def gazebo_panel(ax, world, title, path=None, goals=None, dots=False):
    """path: key in paths_<world>.json (waypoints, odom frame); goals: goal-file name (goal-to-goal set, odom frame)."""
    ox, oy = SPAWN_XY
    VC.draw_obstacles(ax, VC.parse_sdf_obstacles(os.path.join(WORLDS, f'{world}.sdf')))
    if path:
        wp = np.array(json.load(open(os.path.join(PATHS, f'paths_{world}.json')))[path])
        full = np.vstack([[0.0, 0.0], wp]) + [ox, oy]
        ax.plot(full[:, 0], full[:, 1], '--', color='0.4', lw=1, zorder=4)
        for k, (x, y) in enumerate(full[1:], 1):
            goal_circle(ax, x, y, VC.GOAL_TOLERANCE, k, fs=12)
    if goals:
        g = np.array([[d['x'], d['y']] for d in json.load(open(os.path.join(GOALS, f'goals_{goals}.json')))]) + [ox, oy]
        for x, y in g:
            goal_circle(ax, x, y, 0.12)
    start_marker(ax, ox, oy)
    frame(ax, title)


def mujoco_panel(ax, ep, title):
    VC.draw_obstacles(ax, ep['obstacles'])
    goal_circle(ax, ep['goal'][0], ep['goal'][1], 0.15, 'G', fs=10)
    start_marker(ax, ep['agent'][0], ep['agent'][1], np.degrees(ep['agent_theta']))
    frame(ax, title)


def header(fig, line1, line2, top):
    width = int(fig.get_figwidth() * 8.2)            # characters per line at this font size
    line2 = textwrap.fill(line2, width)
    fig.text(0.5, 1 - 0.012, line1, ha='center', va='top', fontsize=16, fontweight='bold')
    fig.text(0.5, 1 - 0.012 - top, line2, ha='center', va='top', fontsize=11.5, color='0.25')


def grid(nr, nc, w, h):
    fig, axes = plt.subplots(nr, nc, figsize=(w, h))
    return fig, np.atleast_1d(axes).ravel()


def finish(fig, axes, used, out, name, line1, line2, head=0.125):
    for ax in axes[used:]:
        ax.axis('off')
    header(fig, line1, line2, 0.045 * 8 / fig.get_figheight())
    fig.tight_layout(rect=(0, 0, 1, 1 - head * 8 / fig.get_figheight()), h_pad=4.0, w_pad=1.2)
    path = os.path.join(out, name)
    fig.savefig(path, dpi=100)
    plt.close(fig)
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--out', default=DEFAULT_OUT)
    out = ap.parse_args().out
    os.makedirs(out, exist_ok=True)
    mj = json.load(open(os.path.join(DEFAULT_OUT, 'mujoco_layouts.json')))
    made = []

    # Round 1, stage 1, MuJoCo, tuning
    fig, axes = grid(2, 3, 12.5, 8.8)
    for r, n in enumerate((10, 20)):
        for c in range(3):
            ep = mj[f'stage1_tuning/{n}']['episodes'][c]
            mujoco_panel(axes[r * 3 + c], ep, f'{n} obstacles, map seed 11, episode {c}')
    made.append(finish(fig, axes, 6, out, 'r1_stage1_mujoco_tuning.png', 'Round 1  |  Stage 1  |  MuJoCo  |  tuning',
                       'Optuna search, 100 trials, each scored on the same 100 episodes (10 and 20 obstacles, map seeds 11 to 15). '
                       'Seed 11 shown, G = goal'))

    # Round 1, held-out, MuJoCo, evaluation
    fig, axes = grid(2, 3, 12.5, 8.8)
    for r, n in enumerate((10, 20)):
        for c in range(3):
            ep = mj[f'heldout_report/{n}']['episodes'][c]
            mujoco_panel(axes[r * 3 + c], ep, f'{n} obstacles, map seed 1073, episode {c}')
    made.append(finish(fig, axes, 6, out, 'r1_heldout_mujoco_evaluation.png', 'Round 1  |  Held-out check  |  MuJoCo  |  evaluation',
                       'Run once after the choice, 500 episodes per obstacle count (map seeds 1073 to 1092), never used in tuning. '
                       'Seed 1073 shown, G = goal'))

    # Round 1, stage 2, Gazebo, selection among candidates
    fig, axes = grid(1, 3, 12.5, 5.6)
    for ax, w in zip(axes, ('clutter', 'trap', 'gap')):
        gazebo_panel(ax, f'world_tune_{w}', f'world_tune_{w}', path=f'path1_world_tune_{w}')
    made.append(finish(fig, axes, 3, out, 'r1_stage2_gazebo_selection.png', 'Round 1  |  Stage 2  |  Gazebo  |  selection',
                       '6 candidate gain sets (5 from stage 1 plus the defaults) x 3 worlds x 3 repeats; the highest score became "tuned APF". '
                       'These 3 worlds are reused in round 2', head=0.15))

    # Round 1, held-out, Gazebo, evaluation (also the "seen" benchmarks in round 2)
    fig, axes = grid(2, 4, 16, 8.8)
    scen = [('world_1', 'path1'), ('world_1', 'path2'), ('world_1', 'path3'), ('world_2', 'path1'), ('world_3', 'path1'),
            ('world_4', 'path1'), ('world_5', 'path1')]
    for ax, (w, p) in zip(axes, scen):
        note = ' (not in the summary)' if w == 'world_4' else ''
        gazebo_panel(ax, w, f'{w}/{p}{note}', path=f'{p}_{w}')
    gazebo_panel(axes[7], 'world_1', 'world_1 goal-to-goal, 139 goals', goals='world_1')
    made.append(finish(fig, axes, 8, out, 'r1_heldout_gazebo_evaluation.png', 'Round 1  |  Held-out check  |  Gazebo  |  evaluation',
                       'Hand-built benchmark worlds, run once: 7 multi-goal scenarios x 5 repeats and the 139-goal set x 5 runs. '
                       'Reported again in round 2 as "seen" data. Goal-to-goal goals are each started from the spawn'))

    # Round 2, tuning, Gazebo
    fig, axes = grid(2, 4, 16, 8.8)
    names = ['world_tune_clutter', 'world_tune_trap', 'world_tune_gap', 'world_tune2_bench_a', 'world_tune2_bench_b',
             'world_tune2_corridor', 'world_tune2_close']
    for ax, w in zip(axes, names):
        tag = ' (from round 1)' if w in names[:3] else ''
        gazebo_panel(ax, w, f'{w}{tag}', path=f'path1_{w}')
    gazebo_panel(axes[7], 'world_tune2_g2g', 'world_tune2_g2g, 25 goals', goals='world_tune2_g2g')
    made.append(finish(fig, axes, 8, out, 'r2_tuning_gazebo_tuning.png', 'Round 2  |  Tuning  |  Gazebo only  |  tuning',
                       'Optuna search (63 trials) and the selection reruns, 58 units per trial: 33 multi-goal legs on 7 worlds plus 25 goal-to-goal goals. '
                       'No MuJoCo in round 2'))

    # Round 2, final evaluation, Gazebo, fresh test worlds
    fig, axes = grid(2, 5, 20, 8.8)
    for ax, i in zip(axes, range(1, 11)):
        w = f'world_test_{i:02d}'
        gazebo_panel(ax, w, w, path=f'path1_{w}')
    made.append(finish(fig, axes, 10, out, 'r2_final_gazebo_evaluation.png', 'Round 2  |  Final evaluation  |  Gazebo  |  evaluation (not run yet)',
                       '10 fresh test worlds x 5 repeats x 3 arms (defaults, final pick, round-1 trial 75); no planner has run on them. '
                       'The seen benchmarks of round 1 are added', head=0.14))
    for p in made:
        print(p)


if __name__ == '__main__':
    main()
