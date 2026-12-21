#!/usr/bin/env python3
"""Tests of tune_apf_gazebo.py with a fake trial runner (no Gazebo, no docker). Run with the venv that has optuna:
~/ROS2_DRL_Navigation/.venv/bin/python scripts/test_tune_apf_gazebo.py"""
import os, sys, tempfile, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tune_apf_gazebo as T  # noqa: E402


def fake(score_of=lambda g: 0.9 + 0.001 * g['k_att'], bad=()):
    calls = []

    def runner(label, gains, is_ref):
        calls.append((label, dict(gains), is_ref))
        feasible = label not in bad
        return dict(S=0.95, spl_s=0.9, time_ratio=1.0, clearance=0.3, collisions=0 if feasible else 1,
                    reached=55, per_world={}, violations=[] if feasible else ['collision'], feasible=feasible,
                    score=score_of(gains) if feasible else -1.05)
    runner.calls = calls
    return runner


class Plan(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        T.OUT = self.tmp.name
        T.STORAGE = f'sqlite:///{self.tmp.name}/study.db'
        T.SAMPLED, T.STARTUP = 4, 2

    def tearDown(self):
        self.tmp.cleanup()

    def test_enqueued_ranges_and_label(self):
        for g in T.ENQUEUED:
            for k, v in g.items():
                self.assertTrue(T.SPACE[k][0] <= v <= T.SPACE[k][1], (k, v))
        self.assertEqual(T.label_of(7), 't007')
        self.assertEqual(T.label_of(7, 2), 't007_r2')

    def test_search_runs_defaults_first_then_hybrids_then_samples(self):
        r = fake()
        study = T.search(runner=r)
        self.assertEqual(len(study.trials), 3 + 4)
        self.assertEqual(r.calls[0][0], 't000')
        self.assertTrue(r.calls[0][2])                                   # trial 0 is the reference
        self.assertEqual(r.calls[0][1], T.DEFAULTS)
        self.assertEqual(r.calls[1][1], T.H1)
        self.assertEqual(r.calls[2][1], T.H2)
        for label, gains, is_ref in r.calls[3:]:
            self.assertFalse(is_ref)
            for k, v in gains.items():
                self.assertTrue(T.SPACE[k][0] <= v <= T.SPACE[k][1])
        self.assertEqual(study.trials[0].user_attrs['label'], 't000')

    def test_max_new_runs_only_the_defaults_first(self):
        r = fake()
        study = T.search(runner=r, max_new=1)
        self.assertEqual([c[0] for c in r.calls], ['t000'])
        done = [t for t in study.trials if t.state.name == 'COMPLETE']
        self.assertEqual(len(done), 1)                                   # trials 1 and 2 stay enqueued
        r2 = fake()
        T.search(runner=r2)                                              # the rest continues from trial 1
        self.assertEqual(r2.calls[0][0], 't001')

    def test_search_resumes_without_repeating(self):
        T.search(runner=fake())
        r2 = fake()
        T.search(runner=r2)
        self.assertEqual(r2.calls, [])

    def test_select_picks_best_feasible_and_drops_infeasible_reruns(self):
        T.search(runner=fake())
        # the best trial by score has an infeasible rerun r2: it must be dropped from the final pick
        best = T.ranked_feasible(T.make_study())[0].number
        r = fake(bad={T.label_of(best, 2)})
        out = T.select(runner=r)
        self.assertEqual(len(r.calls), 9)                                # 3 trials x 3 reruns, repeat-major
        self.assertEqual([c[0].split('_')[1] for c in r.calls[:3]], ['r1'] * 3)
        self.assertNotEqual(out['picked']['trial'], best)
        self.assertEqual(out['result'], 'final pick')

    def test_select_with_no_survivor_returns_the_defaults_result(self):
        T.search(runner=fake())
        top = T.ranked_feasible(T.make_study())[:3]
        bad = {T.label_of(t.number, 1) for t in top}
        out = T.select(runner=fake(bad=bad))
        self.assertIsNone(out['picked'])
        self.assertIn('no set beat the defaults', out['result'])

    def test_ranking_anchors_the_tie_band_at_the_best_score(self):
        from types import SimpleNamespace as N
        mk = lambda n, v, c: N(number=n, value=v, user_attrs={'clearance': c})
        # b is within 1e-4 of a, c within 1e-4 of b but not of a: c must not outrank a or b through the chain
        a, b, c = mk(1, 1.00830, 0.26), mk(2, 1.00825, 0.27), mk(3, 1.00817, 0.99)
        self.assertEqual([t.number for t in T._anchored_rank([c, b, a])], [2, 1, 3])

    def test_dry_run_runs(self):
        T.dry_run()


if __name__ == '__main__':
    unittest.main()
