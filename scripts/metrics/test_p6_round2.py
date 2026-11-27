#!/usr/bin/env python3
"""Tests of p6_round2.py: objective, violations, tie-break, clearance and the goal-to-goal loader (no Gazebo)."""
import json, os, sys, tempfile, unittest

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import p6_round2 as R  # noqa: E402


def table(spec, spl=0.9, dur=10.0):
    """spec: {world: [outcome, ...]}; one run per world, the units named by position."""
    rows = []
    for w, outs in spec.items():
        for k, o in enumerate(outs):
            rows.append(dict(world=w, unit=str(k), run_id=f'{w}:r', outcome=o, duration=dur, spl_geo=spl,
                             clearance=0.5))
    return pd.DataFrame(rows)


# a miniature tuning set: two worlds, 3 + 2 units
R.PLANNED.update({'wa': 3, 'wb': 2})
ALL = {'wa': ['reached'] * 3, 'wb': ['reached'] * 2}


class Objective(unittest.TestCase):
    def test_defaults_against_themselves(self):
        d = table(ALL)
        r = R.evaluate(d, d, n_units=5)
        self.assertTrue(r['feasible'])
        self.assertAlmostEqual(r['S'], 1.0)
        self.assertAlmostEqual(r['score'], 1.0 + 0.01 * 0.9)
        self.assertAlmostEqual(r['time_ratio'], 1.0)

    def test_collision_is_infeasible(self):
        d = table(ALL)
        c = table({'wa': ['reached', 'collision', 'not_attempted'], 'wb': ['reached'] * 2})
        r = R.evaluate(c, d, n_units=5)
        self.assertIn('collision', r['violations'])
        self.assertLess(r['score'], 0)

    def test_success_below_default_in_a_world(self):
        d = table({'wa': ['reached', 'reached', 'timeout'], 'wb': ['reached'] * 2})
        c = table({'wa': ['reached', 'timeout', 'timeout'], 'wb': ['reached'] * 2})
        self.assertIn('success:wa', R.evaluate(c, d, n_units=5)['violations'])
        # more units in another world does not make up for it
        c2 = table({'wa': ['reached', 'timeout', 'timeout'], 'wb': ['reached'] * 2})
        self.assertFalse(R.evaluate(c2, d, n_units=5)['feasible'])

    def test_incomplete_world_is_not_judged(self):
        d = table(ALL)
        part = table({'wa': ['reached']})                     # world wa not complete yet
        self.assertEqual(R.violations(part, d, final=False), [])
        done = table({'wa': ['reached', 'timeout', 'timeout']})
        self.assertIn('success:wa', R.violations(done, d, final=False))

    def test_better_than_default_is_feasible(self):
        d = table({'wa': ['reached', 'reached', 'timeout'], 'wb': ['reached'] * 2})
        c = table(ALL, spl=0.95)
        r = R.evaluate(c, d, n_units=5)
        self.assertTrue(r['feasible'])
        self.assertGreater(r['score'], R.evaluate(d, d, n_units=5)['score'])

    def test_time_cap(self):
        d = table(ALL, dur=10.0)
        self.assertTrue(R.evaluate(table(ALL, dur=10.4), d, n_units=5)['feasible'])
        slow = R.evaluate(table(ALL, dur=10.6), d, n_units=5)
        self.assertIn('time', slow['violations'])
        self.assertAlmostEqual(slow['time_ratio'], 1.06)

    def test_time_ratio_only_over_units_both_reach(self):
        d = table({'wa': ['reached', 'reached', 'timeout'], 'wb': ['reached'] * 2}, dur=10.0)
        c = table(ALL, dur=10.0)
        c.loc[(c['world'] == 'wa') & (c['unit'] == '2'), 'duration'] = 99.0   # the unit the defaults miss
        self.assertAlmostEqual(R.time_ratio(c, d), 1.0)

    def test_success_dominates_spl(self):
        # one more reached unit (1/58 of S) beats the largest possible SPL gain (0.01 * 1)
        a = dict(score=R.N_UNITS - 1 and (57 / 58) + 0.01 * 1.0, clearance=0.1)
        b = dict(score=(58 / 58) + 0.01 * 0.0, clearance=0.1)
        self.assertTrue(R.better(b, a))

    def test_tie_by_clearance(self):
        a, b = dict(score=0.95, clearance=0.30), dict(score=0.95 + 5e-5, clearance=0.25)
        self.assertTrue(R.better(a, b))
        c = dict(score=0.96, clearance=0.1)
        self.assertTrue(R.better(c, a))


class Clearance(unittest.TestCase):
    def test_cylinder_box_and_wall(self):
        obs = [dict(kind='cylinder', cx=0.0, cy=0.0, r=0.3),
               dict(kind='box', cx=3.0, cy=0.0, yaw=np.pi / 4, hx=0.5, hy=0.5)]
        self.assertAlmostEqual(R.clearance([[1.0, 0.0]], obs), 0.7)
        # rotated 1 m square: corner at distance 0.5*sqrt(2) from the centre, along x
        self.assertAlmostEqual(R.clearance([[3.0 - 0.5 * np.sqrt(2) - 0.2, 0.0]], obs), 0.2 + 0.0, places=6)
        self.assertAlmostEqual(R.clearance([[0.0, 0.0]], obs), -0.3)

    def test_run_clearance_median_of_world_medians(self):
        t = pd.DataFrame(dict(world=['a', 'a', 'b'], run_id=['a:1', 'a:2', 'b:1'], clearance=[0.2, 0.4, 0.6]))
        self.assertAlmostEqual(R.run_clearance(t), np.median([0.3, 0.6]))


class G2GLoader(unittest.TestCase):
    def test_outcomes_spl_and_clearance(self):
        w = R.G2G_WORLD
        with tempfile.TemporaryDirectory() as d:
            os.makedirs(os.path.join(d, 'timeseries'))
            goals = [(0.5, 0.0), (1.0, 0.0), (1.5, 0.0)]
            rows = []
            for k, (x, y) in enumerate(goals):
                rows.append(dict(trial_idx=k, goal_x=x, goal_y=y, straight_line_distance=np.hypot(x, y),
                                 success=(k == 0), failure_reason=['', 'Obstacle hit, mission aborted.',
                                                                    'Goal timeout after 90.0s.'][k],
                                 distance_traveled_odom=[0.6, 0.3, 4.0][k], travel_time=[5.0, 2.0, 90.0][k]))
                json.dump({'gt_odom': [{'t': 0, 'x': 0.0, 'y': 0.0}, {'t': 1, 'x': x, 'y': y}]},
                          open(os.path.join(d, 'timeseries', f'{w}_APF_trial{k:03d}.json'), 'w'))
            pd.DataFrame(rows).to_csv(os.path.join(d, f'{w}_APF_20261113_000000.csv'), index=False)
            t = R.load_g2g('x', folder=d)
        self.assertEqual(list(t['outcome']), ['reached', 'collision', 'timeout'])
        self.assertAlmostEqual(t['spl_geo'].iloc[0], 0.5 / 0.6, places=2)      # straight line, geodesic about equal
        self.assertEqual(t['spl_geo'].iloc[1], 0.0)
        self.assertTrue(t['clearance'].notna().all())


if __name__ == '__main__':
    unittest.main()
