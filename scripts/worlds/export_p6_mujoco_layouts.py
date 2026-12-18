#!/usr/bin/env python3
"""Export example MuJoCo episode layouts of the P6 APF tuning (round 1) for the overview figures.

Builds the Nav2D env exactly as ROS2_DRL_Navigation python/eval_apf.py run_unit does (same seeding, same env arguments), resets
it for the first N episodes of one (obstacle count, map seed) unit and records arena size, robot start pose, goal and every
obstacle. Output: scripts/worlds/output_p6_overview/mujoco_layouts.json, read by plot_p6_world_overview.py.
  stage 1 (tuning): map seed 11, 10 and 20 obstacles   (protocol notes/apf_tuning_protocol_20261110.md)
  held-out report:  map seed 1073, 10 and 20 obstacles
Run with the ROS2_DRL_Navigation venv from any directory (the p6-apf-tuning worktree holds eval_apf.py):
    ~/ROS2_DRL_Navigation/.venv/bin/python scripts/worlds/export_p6_mujoco_layouts.py [--drl ~/ROS2_DRL_Navigation/.claude/worktrees/p6-apf-tuning]
"""
import argparse, json, os, sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'output_p6_overview', 'mujoco_layouts.json')
UNITS = [('stage1_tuning', 11), ('heldout_report', 1073)]
OBSTACLE_COUNTS = (10, 20)


def layouts(E, n_obst, seed, n_ep):
    os.chdir(E.ENV_DIR)
    sys.path.insert(0, E.ENV_DIR)
    np.random.seed(seed)                      # obstacle shapes and sizes are drawn from the global numpy stream
    import gymnasium as gym
    import nav2d  # noqa: F401
    env = gym.make('Nav2D-v0', max_episode_steps=int(round(E.EPISODE_S / E.CONTROL_DT)),
                   obstacle_options={'n_obstacles': n_obst}, **E.ENV_KWARGS)
    u = env.unwrapped
    u._set_agent_bound(1.0)
    u._set_goal_bound(1.0)
    eps = []
    env.reset(seed=seed)
    for ep in range(n_ep):
        if ep:
            env.reset()
        m, d = u.model, u.data
        obstacles = []
        for i in range(1, n_obst + 1):
            body = m.body(f'obstacle_{i}')
            gid = next(g for g in range(m.ngeom) if m.geom_bodyid[g] == body.id)
            kind = {6: 'box', 5: 'cylinder'}[int(m.geom_type[gid])]
            rot = d.geom_xmat[gid].reshape(3, 3)
            obstacles.append(dict(type=kind, x=float(d.geom_xpos[gid][0]), y=float(d.geom_xpos[gid][1]),
                                  yaw=float(np.arctan2(rot[1, 0], rot[0, 0])),
                                  sx=float(2 * m.geom_size[gid][0]), sy=float(2 * m.geom_size[gid][1]),
                                  radius=float(m.geom_size[gid][0])))
        eps.append(dict(episode=ep, arena=float(u.size), goal_radius=float(u.goal_radius),
                        agent=[float(v) for v in d.xpos[u.agent_id][:2]], agent_theta=float(u.agent_pose[2]),
                        goal=[float(v) for v in d.xpos[u.goal_id][:2]], obstacles=obstacles))
    env.close()
    return eps


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--drl', default=os.path.expanduser('~/ROS2_DRL_Navigation/.claude/worktrees/p6-apf-tuning'))
    ap.add_argument('--episodes', type=int, default=3)
    args = ap.parse_args()
    sys.path.insert(0, os.path.join(args.drl, 'python'))
    import eval_apf as E
    out = {}
    for name, seed in UNITS:
        for n in OBSTACLE_COUNTS:
            out[f'{name}/{n}'] = dict(map_seed=seed, n_obstacles=n, episodes=layouts(E, n, seed, args.episodes))
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w') as fh:
        json.dump(out, fh, indent=1)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
