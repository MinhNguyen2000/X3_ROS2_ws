#!/usr/bin/env python3
"""Checks for p6_stage2.py on hand-made leg tables. Run: python3 scripts/metrics/test_p6_stage2.py"""
import os, sys, unittest

import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import p6_stage2 as P  # noqa: E402


def legs(rows):
    """rows: (world, rep, leg, outcome, duration, spl)"""
    return pd.DataFrame([dict(world=w, path='path1', rep=r, leg=l, outcome=o, duration=d, spl_geo=s)
                         for w, r, l, o, d, s in rows])


REF = legs([('a', 1, 1, 'reached', 10.0, 0.9), ('a', 1, 2, 'reached', 20.0, 0.8),
            ('a', 2, 1, 'reached', 12.0, 0.9), ('a', 2, 2, 'timeout', 60.0, 0.0)])


class Stage2(unittest.TestCase):
    def test_reference_against_itself(self):
        t = P.summarize({'default': REF}, {'default': 0.9}).iloc[0]
        self.assertEqual(t['time_ratio'], 1.0)
        self.assertEqual(t['S'], 0.75)
        self.assertAlmostEqual(t["score"], 0.75 + 0.01 * (0.9 + 0.8 + 0.9) / 3, places=5)

    def test_paired_ratio_uses_median_over_reps_and_common_legs(self):
        # leg 1: median(11, 13) = 12 vs median(10, 12) = 11; leg 2: 30 vs 20 (only rep 1 of REF reached it)
        c = legs([('a', 1, 1, 'reached', 11.0, 1.0), ('a', 1, 2, 'reached', 30.0, 1.0),
                  ('a', 2, 1, 'reached', 13.0, 1.0), ('a', 2, 2, 'reached', 30.0, 1.0)])
        t = P.summarize({'default': REF, 't1': c}, {'default': 0.9, 't1': 1.0}).set_index('label')
        self.assertAlmostEqual(t.loc['t1', 'time_ratio'], (12 / 11 + 30 / 20) / 2, places=4)
        self.assertLess(t.loc['t1', 'score'], 0)                  # ratio 1.30 > 1.05: infeasible

    def test_collision_and_ties(self):
        fast = legs([('a', 1, 1, 'reached', 10.0, 1.0), ('a', 1, 2, 'reached', 20.0, 1.0),
                     ('a', 2, 1, 'reached', 12.0, 1.0), ('a', 2, 2, 'reached', 20.0, 1.0)])
        crash = fast.copy()
        crash.loc[3, 'outcome'] = 'collision'
        t = P.summarize({'default': REF, 'x': fast, 'y': fast, 'z': crash},
                        {'default': 0.9, 'x': 1.0, 'y': 1.001, 'z': 1.1}).reset_index(drop=True)
        self.assertEqual(list(t['label'][:2]), ['y', 'x'])            # equal score: higher stage-1 score first
        self.assertEqual(t.set_index('label').loc['z', 'collisions'], 1)
        self.assertLess(t.set_index('label').loc['z', 'score'], 0)

    def test_no_common_leg_is_infeasible(self):
        none = legs([('a', 1, 1, 'timeout', 60.0, 0.0), ('a', 1, 2, 'not_attempted', float('nan'), 0.0)])
        t = P.summarize({'default': REF, 'n': none}, {'default': 0.9, 'n': 1.0}).set_index('label')
        self.assertTrue(pd.isna(t.loc['n', 'time_ratio']))
        self.assertLess(t.loc['n', 'score'], 0)

    def test_params_of(self):
        s = 'e181286+apf_node:072cb1be1f [goal_tolerance:=0.3 k_att:=94.0473712009258 n_ray_groups:=18]'
        self.assertEqual(P.params_of(s), {'goal_tolerance': 0.3, 'k_att': 94.0473712009258, 'n_ray_groups': 18.0})


if __name__ == '__main__':
    unittest.main(verbosity=2)
