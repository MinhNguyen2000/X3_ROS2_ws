#!/usr/bin/env python3
"""Generate and check example tuning worlds for P6 round 2 (APF gain tuning, Gazebo search), for review.

Builds on make_p6_tuning_worlds.py (SDF writer, checks, figure) and writes, for each family below:
    src/x3_description/worlds/world_tune2_<name>.sdf, src/x3_nav_bringup/paths/paths_world_tune2_<name>.json
    scripts/worlds/output_p6r2/world_tune2_<name>.png (review figure), report.json, overview.png

Families (all share the benchmark obstacle set of 10 shapes: boxes 0.4, 0.5, 0.6, 0.8 m, cylinders r 0.2, 0.25, 0.3,
0.3, 0.35, 0.4 m, in the 8 x 8 m arena, spawn at odom (0, 0)):
  bench_a, bench_b  random poses like world_1..5 (a: boxes axis aligned, b: boxes rotated), a 5-waypoint path
                    of 17 to 21 m ending at the spawn. Layout statistics follow the benchmarks (measured from
                    world_1..5: bounding-circle gap between obstacles >= 0.6 m, wall gap >= 0.5 m).
  corridor          8 of the shapes in two rows form a 1.0 m wide lane, 3.2 to 3.6 m long, crossed twice-ish by the
                    path; the rows have 0.3 m gaps (too narrow to drive through, visible to the LiDAR).
  close             bench-style layout; waypoints 0.6 to 0.8 m from obstacle surfaces (goals beside obstacles).
  g2g               bench-style layout; 25 goals drawn from the 0.5 m grid of the 139-goal set (goals_world_1.json
                    layout rule), visited in file order, as a goal-to-goal tuning set. Goals in
                    src/x3_experiment_runner/goals/goals_world_tune2_g2g.json.
Tuning only, never for reporting. Seeds are in FAMILIES below.

Usage, from the workspace root (no ROS, no Gazebo): python3 scripts/worlds/make_p6r2_tuning_worlds.py
"""
import json, math, os, sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import make_p6_tuning_worlds as M  # noqa: E402

SP, V = M.SP, None
OUT2 = os.path.join(M.WS, 'scripts', 'worlds', 'output_p6r2')
GOALS_DIR = os.path.join(M.WS, 'src', 'x3_experiment_runner', 'goals')
M.OUT_DIR = OUT2

BOXES = (0.8, 0.6, 0.5, 0.4)                  # square side, m
CYLS = (0.4, 0.35, 0.3, 0.3, 0.25, 0.2)       # radius, m
PAIR_GAP, WALL_GAP, SPAWN_MIN = 0.6, 0.5, 1.0
LEG_RANGE, TOTAL_RANGE = (2.0, 7.5), (17.0, 21.0)
FAMILIES = {                                  # name: (kind, layout seed, path seed, boxes rotated)
    'bench_a': ('bench', 20261113, 1, False),
    'bench_b': ('bench', 20261114, 2, True),
    'corridor': ('corridor', 20261115, 3, False),
    'close': ('close', 20261116, 4, False),
    'g2g': ('g2g', 20261117, 5, False),
}


def bench_obstacles(seed, rotated):
    rng = np.random.default_rng(seed)
    placed = []
    for kind, s in [('box', b) for b in BOXES] + [('cyl', c) for c in CYLS]:
        for _ in range(50000):
            if kind == 'cyl':
                ob = ('cyl', 0.0, 0.0, s)
            else:
                yaw = float(rng.choice([-1, 1]) * rng.uniform(0.35, 0.75)) if rotated else 0.0
                ob = ('box', 0.0, 0.0, s, s, round(yaw, 3))
            rb = M.bounding_radius(ob)
            x = round(float(rng.uniform(M.WALL_LO + WALL_GAP + rb, M.WALL_HI - WALL_GAP - rb)), 3)
            y = round(float(rng.uniform(M.WALL_LO + WALL_GAP + rb, M.WALL_HI - WALL_GAP - rb)), 3)
            ob = (ob[0], x, y) + ob[3:]
            if M.surface_dist(M.SPAWN, ob) < SPAWN_MIN:
                continue
            if any(math.hypot(x - o[1], y - o[2]) - rb - M.bounding_radius(o) < PAIR_GAP for o in placed):
                continue
            placed.append(ob)
            break
        else:
            raise RuntimeError('could not place the obstacle set')
    return placed


def path_ok(wps):
    pts = [M.SPAWN] + list(wps)
    legs = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
    return all(LEG_RANGE[0] <= d <= LEG_RANGE[1] for d in legs) and TOTAL_RANGE[0] <= sum(legs) <= TOTAL_RANGE[1]


def free(p, obstacles, lo=None, hi=None):
    lo = M.WP_OBST_CLEAR if lo is None else lo
    return (min(M.surface_dist(p, o) for o in obstacles) >= lo and (hi is None or min(
        M.surface_dist(p, o) for o in obstacles) <= hi)
        and M.WALL_LO + M.WP_WALL_CLEAR <= p[0] <= M.WALL_HI - M.WP_WALL_CLEAR
        and M.WALL_LO + M.WP_WALL_CLEAR <= p[1] <= M.WALL_HI - M.WP_WALL_CLEAR)


def random_path(obstacles, rng):
    for _ in range(200000):
        wps = [(round(float(rng.uniform(0.3, 6.5)), 1), round(float(rng.uniform(0.3, 6.5)), 1)) for _ in range(4)]
        if all(free(p, obstacles) for p in wps) and path_ok(wps + [(0.0, 0.0)]):
            return wps + [(0.0, 0.0)]
    raise RuntimeError('no path found')


def close_path(obstacles, rng):
    for _ in range(200000):
        wps = []
        for i in rng.permutation(len(obstacles))[:4]:
            o = obstacles[i]
            rb, th = M.bounding_radius(o), float(rng.uniform(0, 2 * math.pi))
            d = rb + float(rng.uniform(0.6, 0.8))
            wps.append((round(o[1] + d * math.cos(th), 1), round(o[2] + d * math.sin(th), 1)))
        if all(free(p, obstacles, 0.6, 0.9) for p in wps) and path_ok(wps + [(0.0, 0.0)]):
            return wps + [(0.0, 0.0)]
    raise RuntimeError('no close path found')


def corridor_layout():
    y0, w, x0, g = 3.0, 1.0, 1.4, 0.3
    obstacles, x = [], x0
    for s in BOXES:                                       # upper row: boxes 0.8, 0.6, 0.5, 0.4 m
        obstacles.append(('box', round(x + s / 2, 3), round(y0 + w / 2 + s / 2, 3), s, s, 0.0))
        x += s + g
    x = x0
    for r in CYLS[:4]:                                    # lower row: cylinders r 0.4, 0.35, 0.3, 0.3 m
        obstacles.append(('cyl', round(x + r, 3), round(y0 - w / 2 - r, 3), r))
        x += 2 * r + g
    obstacles += [('cyl', 3.4, 1.3, CYLS[4]), ('cyl', 4.2, 6.2, CYLS[5])]
    wps = [(0.8, 3.0), (6.2, 3.0), (6.0, 5.5), (1.5, 5.5), (0.0, 0.0)]
    return {'obstacles': obstacles, 'waypoints': wps,
            'spec': {'lane_y': y0, 'lane_width_m': w, 'lane_x_from': x0, 'row_gap_m': g}}


def g2g_goals(obstacles, rng, n=25):
    grid = [(x, y) for x in np.arange(0.0, 6.01, 0.5) for y in np.arange(0.5, 6.01, 0.5)]
    ok = [(float(x), float(y)) for x, y in grid if min(M.surface_dist((x, y), o) for o in obstacles) >= 0.5]
    idx = sorted(rng.choice(len(ok), size=n, replace=False))
    return [ok[i] for i in idx], len(ok)


def build(name):
    kind, lseed, pseed, rotated = FAMILIES[name]
    rng = np.random.default_rng(pseed)
    if kind == 'corridor':
        return corridor_layout()
    obstacles = bench_obstacles(lseed, rotated)
    spec = {'layout_seed': lseed, 'path_seed': pseed, 'boxes_rotated': rotated, 'pair_gap_m': PAIR_GAP}
    if kind == 'bench':
        return {'obstacles': obstacles, 'waypoints': random_path(obstacles, rng), 'spec': spec}
    if kind == 'close':
        return {'obstacles': obstacles, 'waypoints': close_path(obstacles, rng), 'spec': spec}
    goals, n_valid = g2g_goals(obstacles, rng)            # kind == 'g2g'
    spec.update({'n_goals': len(goals), 'n_valid_grid_goals': n_valid})
    return {'obstacles': obstacles, 'waypoints': [(0.0, 0.0)], 'goals': goals, 'spec': spec}


def relabel(world):
    p = os.path.join(M.WORLDS_DIR, f'{world}.sdf')
    t = open(p).read().replace('P6 stage-2 APF tuning world, generated by scripts/worlds/make_p6_tuning_worlds.py',
                               'P6 round-2 APF tuning world, generated by scripts/worlds/make_p6r2_tuning_worlds.py')
    open(p, 'w').write(t)


def draw_goals_world(world, layout, rep):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import matplotlib.patches as patches
    sys.path.insert(0, os.path.join(M.WS, 'scripts', 'viz'))
    import viz_common as VC
    ox, oy = SP.SPAWN_XY
    fig, ax = plt.subplots(figsize=(9, 9))
    VC.draw_obstacles(ax, VC.parse_sdf_obstacles(os.path.join(M.WORLDS_DIR, f'{world}.sdf')))
    ax.add_patch(patches.Rectangle((-4.0, -4.0), 8.0, 8.0, fill=False, lw=2, ec='k'))
    g = np.array(layout['goals']) + [ox, oy]
    ax.plot(g[:, 0], g[:, 1], '-', color='0.6', lw=1, zorder=3)
    ax.scatter(g[:, 0], g[:, 1], s=40, c=np.arange(len(g)), cmap='viridis', zorder=5)
    for k, (x, y) in enumerate(g):
        ax.annotate(str(k + 1), (x, y), fontsize=7, xytext=(3, 3), textcoords='offset points')
    ax.plot([ox], [oy], marker=(3, 0, -90), ms=16, color='C3', zorder=12, label='spawn (odom 0, 0)')
    ax.set_xlim(-4.2, 4.2); ax.set_ylim(-4.2, 4.2); ax.set_aspect('equal')
    ax.set_title(f"{world}: {len(layout['obstacles'])} obstacles, {len(g)} goals in file order "
                 f"(goal-to-goal tuning set)\nall goals reachable at clearance 0.25 m: {rep['all_reachable']}")
    ax.legend(loc='upper right')
    fig.tight_layout()
    path = os.path.join(OUT2, f'{world}.png')
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def check_g2g(world, layout):
    fails, sp = [], SP.ShortestPath(world, M.REACH_RADIUS, M.WORLDS_DIR)
    pts = [M.SPAWN] + layout['goals']
    unreachable = [k for k, (a, b) in enumerate(zip(pts, pts[1:])) if not math.isfinite(sp.length(a, b)[0])]
    if unreachable:
        fails.append(f'hops {unreachable} unreachable at clearance {M.REACH_RADIUS} m')
    spawn_clear = min(M.surface_dist(M.SPAWN, o) for o in layout['obstacles'])
    if spawn_clear < SPAWN_MIN:
        fails.append(f'obstacle {spawn_clear:.2f} m from spawn')
    hop = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
    return {'world': world, 'spec': layout['spec'], 'n_obstacles': len(layout['obstacles']),
            'all_reachable': not unreachable, 'spawn_clear_m': round(spawn_clear, 3),
            'goal_clearance_min_m': round(min(min(M.surface_dist(g, o) for o in layout['obstacles'])
                                              for g in layout['goals']), 3),
            'hop_m_median': round(float(np.median(hop)), 2), 'hop_m_max': round(max(hop), 2), 'fails': fails}


def overview(names):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import matplotlib.patches as patches
    sys.path.insert(0, os.path.join(M.WS, 'scripts', 'viz'))
    import viz_common as VC
    ox, oy = SP.SPAWN_XY
    fig, axes = plt.subplots(2, 4, figsize=(20, 10.4))
    for ax, w in zip(axes.ravel(), names):
        VC.draw_obstacles(ax, VC.parse_sdf_obstacles(os.path.join(M.WORLDS_DIR, f'{w}.sdf')))
        ax.add_patch(patches.Rectangle((-4.0, -4.0), 8.0, 8.0, fill=False, lw=2, ec='k'))
        gp = os.path.join(GOALS_DIR, f'goals_{w}.json')
        if os.path.exists(gp):
            g = np.array([[d['x'], d['y']] for d in json.load(open(gp))]) + [ox, oy]
            ax.plot(g[:, 0], g[:, 1], '-', color='0.6', lw=1)
            ax.scatter(g[:, 0], g[:, 1], s=18, c=np.arange(len(g)), cmap='viridis', zorder=5)
        else:
            wp = np.array([[0.0, 0.0]] + json.load(open(os.path.join(M.PATHS_DIR, f'paths_{w}.json')))[
                f'path1_{w}']) + [ox, oy]
            ax.plot(wp[:, 0], wp[:, 1], '--', color='0.4', lw=1)
            VC.draw_goals(ax, wp[1:])
        ax.plot([ox], [oy], marker=(3, 0, -90), ms=11, color='C3', zorder=12)
        ax.set_xlim(-4.2, 4.2); ax.set_ylim(-4.2, 4.2); ax.set_aspect('equal')
        ax.set_title(w.replace('world_', ''), fontsize=12)
        ax.set_xticks([]); ax.set_yticks([])
    for ax in axes.ravel()[len(names):]:
        ax.axis('off')
    fig.suptitle('P6 round-2 tuning worlds, review examples (first three: round-1 worlds, kept; the other five: new)', fontsize=14)
    fig.tight_layout()
    path = os.path.join(OUT2, 'overview.png')
    fig.savefig(path, dpi=80)
    plt.close(fig)
    return path


def main():
    os.makedirs(OUT2, exist_ok=True)
    ref_obs, ref_wps = M.held_out_reference()
    report, ok = {}, True
    for name in FAMILIES:
        world = f'world_tune2_{name}'
        layout = build(name)
        M.write_world(world, layout)
        relabel(world)
        if FAMILIES[name][0] == 'g2g':
            os.makedirs(GOALS_DIR, exist_ok=True)
            os.remove(os.path.join(M.PATHS_DIR, f'paths_{world}.json'))
            with open(os.path.join(GOALS_DIR, f'goals_{world}.json'), 'w') as f:
                f.write('[' + ', '.join(f'{{"x": {x}, "y": {y}}}' for x, y in layout['goals']) + ']\n')
            rep = check_g2g(world, layout)
            rep['figure'] = os.path.relpath(draw_goals_world(world, layout, rep), M.WS)
        else:
            rep, polylines, sp = M.check_world(world, layout, ref_obs, ref_wps)
            rep['figure'] = os.path.relpath(M.draw(world, layout, rep, polylines, sp), M.WS)
        report[world] = rep
        ok &= not rep['fails']
        print(world, rep['n_obstacles'], 'obstacles', 'fails', rep['fails'] or 'none',
              '| total', rep.get('total_straight_m', ''), 'm | min dist to held-out obstacle',
              rep.get('min_dist_to_held_out_obstacle_m', ''))
    report['overview'] = os.path.relpath(
        overview(['world_tune_clutter', 'world_tune_trap', 'world_tune_gap'] + [f'world_tune2_{n}' for n in FAMILIES]),
        M.WS)
    with open(os.path.join(OUT2, 'report.json'), 'w') as f:
        json.dump(report, f, indent=2)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
