#!/usr/bin/env python3
"""Tests of p6r2_final.py: per-world aggregation, paired bootstrap and the three improvement criteria (no Gazebo)."""
import os, sys, unittest

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import p6r2_final as F  # noqa: E402


def legs(arm, spec, spl=0.9, reps=5):
    """spec: {world: [outcome per leg]}; the same outcomes in every repeat; reached legs get SPL spl."""
    rows = []
    for w, outs in spec.items():
        for rep in range(1, reps + 1):
            for k, o in enumerate(outs, 1):
                s = spl[w] if isinstance(spl, dict) else spl
                rows.append(dict(kind=arm, world=w, rep=rep, leg=k, n_legs=len(outs), outcome=o,
                                 spl_geo=s if o == 'reached' else 0.0))
    return pd.DataFrame(rows)


R = ['reached'] * 4
WORLDS = [f'w{i}' for i in range(10)]


def arm(name, spl, spec=None):
    return legs(name, spec or {w: R for w in WORLDS}, spl)


class PerWorld(unittest.TestCase):
    def test_counts_and_rates(self):
        d = legs('F', {'a': ['reached', 'collision', 'not_attempted', 'not_attempted'], 'b': R}, spl=0.8)
        pw = F.per_world(d).set_index('world')
        a = pw.loc['a']
        self.assertEqual(a['legs_planned'], 20)
        self.assertEqual(a['legs_attempted'], 10)
        self.assertEqual(a['goals_reached'], 5)
        self.assertAlmostEqual(a['goal_completion'], 25.0)
        self.assertAlmostEqual(a['collisions_per_100_legs'], 50.0)       # 5 collisions of 10 attempted legs
        self.assertAlmostEqual(a['run_success'], 0.0)
        self.assertAlmostEqual(a['spl_geo_reached'], 0.8)
        self.assertAlmostEqual(a['spl_geo'], 0.8 * 5 / 20)               # failed and not attempted legs count 0
        self.assertAlmostEqual(pw.loc['b', 'run_success'], 100.0)

    def test_world_without_a_reached_leg(self):
        d = legs('F', {'a': ['timeout'] * 4})
        self.assertTrue(np.isnan(F.per_world(d).iloc[0]['spl_geo_reached']))


class Compare(unittest.TestCase):
    def run_compare(self, f_spl, d_spl, f_spec=None, d_spec=None):
        d = pd.concat([arm('F', f_spl, f_spec), arm('D', d_spl, d_spec)])
        return F.compare(F.per_world(d), d, 2000, np.random.default_rng(0))

    def test_improvement(self):
        spl_d = {w: 0.80 + 0.005 * i for i, w in enumerate(WORLDS)}
        spl_f = {w: v + 0.02 + 0.001 * i for i, (w, v) in enumerate(spl_d.items())}
        c = self.run_compare(spl_f, spl_d)
        self.assertTrue(c['improvement'])
        self.assertGreater(c['differences']['spl_geo_reached']['lo'], 0)

    def test_spl_interval_across_zero_is_no_improvement(self):
        spl_d = {w: 0.8 for w in WORLDS}
        spl_f = {w: 0.8 + (0.05 if i % 2 else -0.05) for i, w in enumerate(WORLDS)}
        c = self.run_compare(spl_f, spl_d)
        self.assertFalse(c['criteria']['spl_interval_above_zero'])
        self.assertFalse(c['improvement'])

    def test_one_world_with_fewer_goals_fails_even_if_total_is_higher(self):
        d_spec = {w: R for w in WORLDS}
        d_spec['w0'] = ['reached', 'reached', 'timeout', 'timeout']
        f_spec = {w: R for w in WORLDS}
        f_spec['w1'] = ['reached', 'reached', 'reached', 'timeout']     # worse in w1, better in w0
        c = self.run_compare(0.95, 0.8, f_spec, d_spec)
        self.assertEqual(c['worlds_with_fewer_goals'], ['w1'])
        self.assertFalse(c['criteria']['success_not_lower_anywhere'])
        self.assertFalse(c['improvement'])

    def test_more_collisions_fails(self):
        f_spec = {w: R for w in WORLDS}
        f_spec['w3'] = ['reached', 'reached', 'collision', 'not_attempted']
        d_spec = {w: R for w in WORLDS}
        c = self.run_compare(0.95, 0.8, f_spec, d_spec)
        self.assertFalse(c['criteria']['collisions_not_higher'])

    def test_spl_criterion_uses_only_legs_both_reach(self):
        d = pd.concat([arm('F', 0.0, {w: R for w in WORLDS}), arm('D', 0.0, {w: ['reached', 'timeout'] for w in WORLDS})])
        hard = d['leg'] > 1
        d.loc[d['outcome'] == 'reached', 'spl_geo'] = 0.90                 # D: leg 1 only
        d.loc[(d['kind'] == 'F') & ~hard, 'spl_geo'] = 0.92                # F is higher on the shared leg
        d.loc[(d['kind'] == 'F') & hard, 'spl_geo'] = 0.50                 # and also reaches harder ones
        c = F.compare(F.per_world(d), d, 2000, np.random.default_rng(0))
        self.assertAlmostEqual(c['differences']['spl_geo_reached']['mean'], 0.02)
        self.assertTrue(c['criteria']['spl_interval_above_zero'])
        self.assertLess(c['differences']['spl_geo_reached_own_legs']['mean'], 0)

    def test_bootstrap_is_reproducible_and_paired(self):
        a, b = pd.Series([0.9, 0.8, 0.7, 0.6]), pd.Series([0.8, 0.7, 0.6, 0.5])
        r1 = F.paired_bootstrap(a, b, 1000, np.random.default_rng(0))
        r2 = F.paired_bootstrap(a, b, 1000, np.random.default_rng(0))
        self.assertEqual(r1, r2)
        self.assertAlmostEqual(r1['mean'], 0.1)
        self.assertAlmostEqual(r1['lo'], 0.1)                            # all differences equal: no spread


class Checks(unittest.TestCase):
    def test_check_arm_flags_a_wrong_node_hash(self):
        g = F.expected_gains()['D']
        ok = '0669be4+apf_node:072cb1be1f [' + ' '.join(f'{k}:={v}' for k, v in g.items()) + ']'
        self.assertEqual(F.check_arm([ok], g), [])
        self.assertTrue(F.check_arm([ok.replace('072cb1be1f', 'deadbeef00')], g))


if __name__ == '__main__':
    unittest.main()
