#!/usr/bin/env python3
"""Generate and check the three P6 stage-2 APF tuning worlds (clutter, trap, gap).

Protocol: personal_hub projects/springer_autonomous_robots_2026/notes/apf_tuning_protocol_20261110.md
(stage 2) and apf_tuning_protocol_v2_20261110.md. These worlds are for tuning only and never for reporting.

Usage, from the workspace root (no ROS needed):
    python3 scripts/worlds/make_p6_tuning_worlds.py            # write SDFs + path files, check, draw
    python3 scripts/worlds/make_p6_tuning_worlds.py --check-only

Writes, for each name in clutter, trap, gap:
    src/x3_description/worlds/world_tune_<name>.sdf      (ground, walls, physics, lights from world_1.sdf)
    src/x3_nav_bringup/paths/paths_world_tune_<name>.json (key path1_world_tune_<name>, odom coordinates)
    scripts/worlds/output_p6/world_tune_<name>.png        (top-down review figure)
    scripts/worlds/output_p6/report.json                  (checker report)

All layout coordinates below are in the odom frame of the planners and path files: the robot spawns at world
(-3, -3) with yaw 0, so world = odom - 3. The inner wall faces are at odom -1.0 and 7.0.

Checks (the script exits non-zero if one fails, after writing the report):
- spawn: every obstacle surface at least SPAWN_CLEAR from the spawn (odom 0, 0);
- waypoints: at least WP_OBST_CLEAR from every obstacle surface and WP_WALL_CLEAR from the inner wall faces;
- reachability: every leg has a collision-free path with the robot centre at least REACH_RADIUS from every
  surface (shortest_path.py visibility graph); also reported: the largest radius on a grid at which each leg is
  still reachable (its bottleneck clearance) and the geodesic length at the 0.21 m SPL radius;
- path shape: LEGS_RANGE legs, total straight length in LENGTH_RANGE, ending at odom (0, 0);
- held-out data: the nearest held-out obstacle (world_1..5, world_lab) and waypoint are reported. A copy fails
  the check: an obstacle of the same kind and size (within 0.05 m) centred within COPY_TOL of a held-out one, or a
  waypoint within COPY_TOL of a held-out waypoint. The held-out worlds hold about 60 obstacles in the same 8 x 8 m
  arena, so a new obstacle is usually 0.2 to 0.5 m from some held-out centre; only an identical one counts.
"""
import argparse, json, math, os, re, sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path[:0] = [os.path.join(WS, 'scripts', 'metrics'), os.path.join(WS, 'scripts', 'viz')]
import shortest_path as SP  # noqa: E402

WORLDS_DIR = os.path.join(WS, 'src', 'x3_description', 'worlds')
PATHS_DIR = os.path.join(WS, 'src', 'x3_nav_bringup', 'paths')
OUT_DIR = os.path.join(HERE, 'output_p6')
TEMPLATE = os.path.join(WORLDS_DIR, 'world_1.sdf')
HELD_OUT = ['world_1', 'world_2', 'world_3', 'world_4', 'world_5', 'world_lab']

SPAWN = (0.0, 0.0)
WALL_LO, WALL_HI = -1.0, 7.0      # inner wall faces, odom
SPAWN_CLEAR = 1.0
WP_OBST_CLEAR = 0.6               # 0.3 m goal tolerance + 0.21 m obstacle tolerance + margin
WP_WALL_CLEAR = 0.5
REACH_RADIUS = 0.25               # robot centre to surface along the reachability path (collision at 0.21)
RADIUS_GRID = [0.21, 0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.60, 0.70]
LEGS_RANGE = (4, 6)
LENGTH_RANGE = (15.0, 25.0)
COPY_TOL = 0.10
HEIGHT = 0.5

# ---------------------------------------------------------------------------------------------- layouts
# obstacles: ('box', x, y, sx, sy, yaw) or ('cyl', x, y, r), odom frame


def clutter_layout():
    """~22 small cylinders and boxes by seeded rejection sampling, >= 0.7 m between obstacle surfaces."""
    waypoints = [(5.5, 1.0), (5.0, 5.5), (1.0, 5.5), (3.0, 2.5), (0.0, 0.0)]
    seed, n_target, gap = 20261110, 22, 0.7
    rng = np.random.default_rng(seed)
    obstacles, tries = [], 0
    while len(obstacles) < n_target and tries < 100000:
        tries += 1
        if rng.random() < 0.65:
            ob = ('cyl', 0.0, 0.0, round(float(rng.uniform(0.10, 0.15)), 3))
        else:
            s = round(float(rng.uniform(0.30, 0.40)), 3)
            ob = ('box', 0.0, 0.0, s, s, round(float(rng.uniform(0, math.pi / 2)), 3))
        rb = bounding_radius(ob)
        x = round(float(rng.uniform(WALL_LO + gap + rb, WALL_HI - gap - rb)), 3)
        y = round(float(rng.uniform(WALL_LO + gap + rb, WALL_HI - gap - rb)), 3)
        ob = (ob[0], x, y) + ob[3:]
        if surface_dist(SPAWN, ob) < SPAWN_CLEAR:
            continue
        if any(surface_dist(w, ob) < WP_OBST_CLEAR + 0.1 for w in waypoints):
            continue
        if any(math.hypot(x - o[1], y - o[2]) - rb - bounding_radius(o) < gap for o in obstacles):
            continue
        obstacles.append(ob)
    return {'obstacles': obstacles, 'waypoints': waypoints,
            'spec': {'seed': seed, 'n_target': n_target, 'min_surface_gap_m': gap, 'tries': tries}}


def cup(center, facing, inner_w=1.2, inner_d=0.8, t=0.15):
    """U-shaped obstacle of three boxes: opening faces direction `facing` (rad), closed side opposite."""
    cx, cy = center
    ux, uy = math.cos(facing), math.sin(facing)          # towards the opening
    vx, vy = -uy, ux                                     # across the cup
    yaw = facing
    back = (cx - ux * (inner_d / 2 + t / 2), cy - uy * (inner_d / 2 + t / 2))
    side_len = inner_d + t
    sides = [(cx + s * vx * (inner_w / 2 + t / 2) - ux * t / 2, cy + s * vy * (inner_w / 2 + t / 2) - uy * t / 2)
             for s in (+1, -1)]
    parts = [('box', round(back[0], 3), round(back[1], 3), t, round(inner_w + 2 * t, 3), round(yaw, 4))]
    parts += [('box', round(p[0], 3), round(p[1], 3), round(side_len, 3), t, round(yaw, 4)) for p in sides]
    return parts


def trap_layout():
    """A cup on the straight line of the last leg, opening towards the robot; a few ordinary obstacles."""
    waypoints = [(3.5, 0.5), (6.0, 2.5), (5.0, 5.5), (0.0, 0.0)]
    a, b = np.array(waypoints[-2]), np.array(waypoints[-1])
    c = a + 0.5 * (b - a)
    facing = math.atan2(a[1] - c[1], a[0] - c[0])       # opening towards where the robot comes from
    obstacles = [('cyl', 2.1, 0.05, 0.25), ('box', 5.0, 1.4, 0.5, 0.5, 0.3), ('cyl', 5.9, 4.0, 0.3),
                 ('box', 0.8, 5.6, 0.5, 0.5, 0.0)]
    obstacles += cup(tuple(c), facing)
    return {'obstacles': obstacles, 'waypoints': waypoints,
            'spec': {'cup_center': [round(float(v), 3) for v in c], 'cup_facing_deg': round(math.degrees(facing), 1),
                     'cup_inner_w': 1.2, 'cup_inner_d': 0.8, 'cup_wall': 0.15}}


def wall_box(x, y0, y1, t=0.2):
    """Box along y from y0 to y1 at x (a barrier segment)."""
    return ('box', x, round((y0 + y1) / 2, 3), t, round(y1 - y0, 3), 0.0)


def gap_layout():
    """Two barriers across direct lines: gap A 0.9 m on leg 2, gap B 1.2 m on leg 4; each barrier is sealed to
    the arena wall on one side, so the only detour is round its free end."""
    waypoints = [(2.0, 4.5), (6.0, 4.5), (6.0, 0.5), (0.0, 0.0)]
    gA_y, gA_w = 4.5, 0.9                                # leg 2 runs along y = 4.5, barrier at x = 4.0
    gB_y, gB_w = 0.25, 1.2                               # leg 4 crosses x = 3.0 at y = 0.25
    obstacles = [
        wall_box(4.0, gA_y + gA_w / 2, WALL_HI), wall_box(4.0, gA_y - gA_w / 2 - 1.4, gA_y - gA_w / 2),
        wall_box(3.0, WALL_LO, gB_y - gB_w / 2), wall_box(3.0, gB_y + gB_w / 2, gB_y + gB_w / 2 + 1.4),
        ('cyl', 1.3, 2.0, 0.3), ('box', 6.2, 2.5, 0.5, 0.5, 0.0), ('cyl', 1.2, 5.9, 0.2)]
    return {'obstacles': obstacles, 'waypoints': waypoints,
            'spec': {'gap_A': {'leg': 2, 'barrier_x': 4.0, 'width_m': gA_w, 'free_end_y': gA_y - gA_w / 2 - 1.4},
                     'gap_B': {'leg': 4, 'barrier_x': 3.0, 'width_m': gB_w, 'free_end_y': gB_y + gB_w / 2 + 1.4}}}


LAYOUTS = {'clutter': clutter_layout, 'trap': trap_layout, 'gap': gap_layout}

# ---------------------------------------------------------------------------------------------- geometry


def bounding_radius(ob):
    return ob[3] if ob[0] == 'cyl' else math.hypot(ob[3], ob[4]) / 2


def surface_dist(p, ob):
    """Distance from point p to the obstacle surface (negative inside)."""
    px, py = p
    if ob[0] == 'cyl':
        return math.hypot(px - ob[1], py - ob[2]) - ob[3]
    _, x, y, sx, sy, yaw = ob
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)
    dx, dy = abs(lx) - sx / 2, abs(ly) - sy / 2
    return math.hypot(max(dx, 0), max(dy, 0)) + min(max(dx, dy), 0)


def segment_clearance(a, b, obstacles, n=400):
    """Smallest surface distance along the straight segment a-b (sampled)."""
    ts = np.linspace(0, 1, n)
    return min(min(surface_dist((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])), o) for o in obstacles)
               for t in ts)

# ---------------------------------------------------------------------------------------------- SDF


def model_sdf(name, ob):
    x, y = ob[1] + SP.SPAWN_XY[0], ob[2] + SP.SPAWN_XY[1]
    if ob[0] == 'cyl':
        yaw, geom = 0.0, (f"<cylinder>\n              <radius>{ob[3]}</radius>\n"
                          f"              <length>{HEIGHT}</length>\n            </cylinder>")
    else:
        yaw, geom = ob[5], f"<box>\n              <size>{ob[3]} {ob[4]} {HEIGHT}</size>\n            </box>"
    return f"""    <model name='{name}'>
      <pose>{round(x, 4)} {round(y, 4)} {HEIGHT / 2} 0 0 {yaw}</pose>
      <link name='{name}_link'>
        <collision name='{name}_collision'>
          <geometry>
            {geom}
          </geometry>
        </collision>
        <visual name='{name}_visual'>
          <geometry>
            {geom}
          </geometry>
          <material>
            <ambient>0 0 1 1</ambient>
            <diffuse>0 0 1 1</diffuse>
            <specular>1 1 1 1</specular>
          </material>
        </visual>
      </link>
      <static>true</static>
    </model>
"""


def write_world(world, layout):
    text = open(TEMPLATE).read()
    head = text[:text.index("    <model name='box'>")]
    tail = text[text.index("    <light name='sun'"):]
    head = head.replace("<world name='world_1'>", f"<world name='{world}'>", 1)
    assert f"<world name='{world}'>" in head
    body, nb, nc = [], 0, 0
    for ob in layout['obstacles']:
        if ob[0] == 'cyl':
            name, nc = f'cylinder_{nc}', nc + 1
        else:
            name, nb = f'box_{nb}', nb + 1
        body.append(model_sdf(name, ob))
    comment = (f"    <!-- P6 stage-2 APF tuning world, generated by scripts/worlds/make_p6_tuning_worlds.py; "
               f"tuning only, never for reporting -->\n")
    with open(os.path.join(WORLDS_DIR, f'{world}.sdf'), 'w') as f:
        f.write(head + comment + '\n'.join(body) + '\n' + tail)
    with open(os.path.join(PATHS_DIR, f'paths_{world}.json'), 'w') as f:
        pts = ', '.join(f'[{float(x)}, {float(y)}]' for x, y in layout['waypoints'])
        f.write(f'{{\n    "path1_{world}": [{pts}]\n}}\n')       # same layout as the benchmark path files

# ---------------------------------------------------------------------------------------------- checks


def geodesic_polyline(sp, a, b):
    """Shortest path a -> b on sp's visibility graph as a list of points (None if unreachable)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    in_a, in_b = SP._inside(a, sp.polys), SP._inside(b, sp.polys)
    if not SP._blocked(a[None], b[None], sp.polys, (in_a | in_b)[None])[0]:
        return [tuple(a), tuple(b)]
    da, db = sp._visible(a, in_a), sp._visible(b, in_b)
    tot = da[:, None] + sp.dist + db[None, :]
    i, j = np.unravel_index(np.argmin(tot), tot.shape)
    if not np.isfinite(tot[i, j]):
        return None
    pts, cur, none = [tuple(a), tuple(sp.nodes[i])], i, np.zeros(len(sp.polys), bool)
    while cur != j:
        w = sp._visible(sp.nodes[cur], none)
        w[cur] = np.inf
        cur = int(np.argmin(w + sp.dist[:, j]))
        pts.append(tuple(sp.nodes[cur]))
    pts.append(tuple(b))
    return pts


def held_out_reference():
    obs, wps = [], []
    for w in HELD_OUT:
        for o in SP.load_obstacles(w):
            if not o['name'].startswith('wall'):
                size = (o['r'],) if o['kind'] == 'cylinder' else tuple(sorted((o['hx'], o['hy'])))
                obs.append((w, o['name'], o['cx'], o['cy'], o['kind'], size))
        for key, pts in json.load(open(os.path.join(PATHS_DIR, f'paths_{w}.json'))).items():
            wps += [(w, key, p[0], p[1]) for p in pts if (p[0], p[1]) != (0.0, 0.0)]
    return obs, wps


def check_world(world, layout, ref_obs, ref_wps):
    obstacles, wps = layout['obstacles'], layout['waypoints']
    legs = list(zip([SPAWN] + wps[:-1], wps))
    fails = []
    # the SDF round trip: what Gazebo and the metrics will read
    sdf_obs = [o for o in SP.load_obstacles(world) if not o['name'].startswith('wall')]
    if len(sdf_obs) != len(obstacles):
        fails.append(f'SDF has {len(sdf_obs)} obstacles, layout {len(obstacles)}')
    spawn_clear = min(surface_dist(SPAWN, o) for o in obstacles)
    if spawn_clear < SPAWN_CLEAR:
        fails.append(f'obstacle {spawn_clear:.2f} m from spawn')
    wp_rows = []
    for k, w in enumerate(wps):
        oc = min(surface_dist(w, o) for o in obstacles)
        wc = min(w[0] - WALL_LO, WALL_HI - w[0], w[1] - WALL_LO, WALL_HI - w[1])
        near = min(ref_wps, key=lambda r: math.hypot(r[2] - w[0], r[3] - w[1]))
        dn = math.hypot(near[2] - w[0], near[3] - w[1])
        wp_rows.append({'waypoint': k + 1, 'xy': list(w), 'obstacle_clear_m': round(oc, 3),
                        'wall_clear_m': round(wc, 3),
                        'nearest_held_out_waypoint': f'{near[1]} ({near[2]}, {near[3]}) at {dn:.2f} m'})
        if oc < WP_OBST_CLEAR:
            fails.append(f'waypoint {k + 1} {oc:.2f} m from an obstacle')
        if wc < WP_WALL_CLEAR:
            fails.append(f'waypoint {k + 1} {wc:.2f} m from a wall')
        if dn < COPY_TOL and tuple(w) != (0.0, 0.0):
            fails.append(f'waypoint {k + 1} copies {near[1]}')
    if not (LEGS_RANGE[0] <= len(legs) <= LEGS_RANGE[1]):
        fails.append(f'{len(legs)} legs')
    if tuple(wps[-1]) != (0.0, 0.0):
        fails.append('path does not end at odom (0, 0)')
    straight = [math.dist(a, b) for a, b in legs]
    if not (LENGTH_RANGE[0] <= sum(straight) <= LENGTH_RANGE[1]):
        fails.append(f'total straight length {sum(straight):.1f} m')
    # reachability and bottleneck clearance on a radius grid
    sps = {r: SP.ShortestPath(world, r, WORLDS_DIR) for r in RADIUS_GRID}
    leg_rows = []
    for k, (a, b) in enumerate(legs):
        reach = {r: math.isfinite(sps[r].length(a, b)[0]) for r in RADIUS_GRID}
        bottleneck = max([r for r in RADIUS_GRID if reach[r]], default=None)
        geo, flags = sps[0.21].length(a, b)
        leg_rows.append({'leg': k + 1, 'from': list(a), 'to': list(b), 'straight_m': round(straight[k], 2),
                         'geodesic_m_r021': round(geo, 2) if math.isfinite(geo) else None, 'flags': flags,
                         'straight_line_clearance_m': round(segment_clearance(a, b, obstacles), 3),
                         'reachable_at_r025': reach[REACH_RADIUS],
                         'bottleneck_radius_m': bottleneck})
        if not reach[REACH_RADIUS]:
            fails.append(f'leg {k + 1} unreachable at clearance {REACH_RADIUS} m')
    ob_rows = []
    for o in sdf_obs:
        near = min(ref_obs, key=lambda r: math.hypot(r[2] - o['cx'], r[3] - o['cy']))
        dn = math.hypot(near[2] - o['cx'], near[3] - o['cy'])
        ob_rows.append({'name': o['name'], 'nearest_held_out': f'{near[0]}/{near[1]} at {dn:.2f} m'})
        size = (o['r'],) if o['kind'] == 'cylinder' else tuple(sorted((o['hx'], o['hy'])))
        for r in ref_obs:
            if (math.hypot(r[2] - o['cx'], r[3] - o['cy']) < COPY_TOL and r[4] == o['kind']
                    and len(r[5]) == len(size) and all(abs(u - v) < 0.05 for u, v in zip(r[5], size))):
                fails.append(f"{o['name']} copies {r[0]}/{r[1]}")
    polylines = [geodesic_polyline(sps[0.21], a, b) for a, b in legs]
    return {'world': world, 'spec': layout['spec'], 'n_obstacles': len(obstacles),
            'spawn_clear_m': round(spawn_clear, 3), 'total_straight_m': round(sum(straight), 2),
            'waypoints': wp_rows, 'legs': leg_rows, 'obstacles': ob_rows,
            'min_dist_to_held_out_obstacle_m': round(min(math.hypot(r[2] - o['cx'], r[3] - o['cy'])
                                                         for o in sdf_obs for r in ref_obs), 3),
            'fails': fails}, polylines, sps[0.21]

# ---------------------------------------------------------------------------------------------- figure


def draw(world, layout, rep, polylines, sp):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import matplotlib.patches as patches
    import viz_common as V
    ox, oy = SP.SPAWN_XY
    fig, ax = plt.subplots(figsize=(9, 9))
    for v, _ in sp.polys:                                # 0.21 m inflation (walls included)
        ax.add_patch(patches.Polygon(v + [ox, oy], closed=True, fill=False, ls=':', lw=0.8, ec='0.45'))
    V.draw_obstacles(ax, V.parse_sdf_obstacles(os.path.join(WORLDS_DIR, f'{world}.sdf')))
    ax.add_patch(patches.Rectangle((-4.0, -4.0), 8.0, 8.0, fill=False, lw=2, ec='k'))
    colours = plt.cm.viridis(np.linspace(0, 0.9, len(polylines)))
    for k, (pl, col) in enumerate(zip(polylines, colours)):
        if pl is None:
            continue
        p = np.array(pl) + [ox, oy]
        ax.plot(p[:, 0], p[:, 1], '-', color=col, lw=2, zorder=5, label=f"leg {k + 1}: "
                f"{rep['legs'][k]['geodesic_m_r021']} m geodesic, reachable at clearance "
                f"{'>= ' if rep['legs'][k]['bottleneck_radius_m'] == RADIUS_GRID[-1] else ''}"
                f"{rep['legs'][k]['bottleneck_radius_m']} m, straight line clearance "
                f"{rep['legs'][k]['straight_line_clearance_m']} m")
    wps = np.array(layout['waypoints']) + [ox, oy]
    V.draw_goals(ax, wps)
    ax.plot([ox], [oy], marker=(3, 0, -90), ms=16, color='C3', zorder=12, label='spawn (odom 0, 0), facing +x')
    ax.set_xlim(-4.2, 4.2); ax.set_ylim(-4.2, 4.2); ax.set_aspect('equal')
    ax.set_xlabel('world x (m)'); ax.set_ylabel('world y (m)')
    ax.set_title(f"{world}: {rep['n_obstacles']} obstacles, {len(rep['legs'])} legs, "
                 f"{rep['total_straight_m']} m straight\nlines = geodesic legs at 0.21 m, dotted = 0.21 m inflation")
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.08), ncol=1, fontsize=9, frameon=False)
    fig.tight_layout()
    path = os.path.join(OUT_DIR, f'{world}.png')
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--check-only', action='store_true', help='check the files on disk, write nothing but the report')
    ap.add_argument('--no-figures', action='store_true')
    args = ap.parse_args()
    os.makedirs(OUT_DIR, exist_ok=True)
    ref_obs, ref_wps = held_out_reference()
    report, ok = {}, True
    for name, make in LAYOUTS.items():
        world = f'world_tune_{name}'
        layout = make()
        if not args.check_only:
            write_world(world, layout)
        rep, polylines, sp = check_world(world, layout, ref_obs, ref_wps)
        if not args.no_figures:
            rep['figure'] = os.path.relpath(draw(world, layout, rep, polylines, sp), WS)
        report[world] = rep
        ok &= not rep['fails']
        print(f"{world}: {rep['n_obstacles']} obstacles, {rep['total_straight_m']} m, "
              f"legs bottleneck {[l['bottleneck_radius_m'] for l in rep['legs']]}, "
              f"fails {rep['fails'] or 'none'}")
    with open(os.path.join(OUT_DIR, 'report.json'), 'w') as f:
        json.dump(report, f, indent=2)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
