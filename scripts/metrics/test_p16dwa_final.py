#!/usr/bin/env python3
"""Tests of p16dwa_final.py's own checks (the statistics are p6r2_final.py's, tested in test_p6r2_final.py)."""
import json, os, sys, tempfile, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import p16dwa_final as P  # noqa: E402


def state(gains, code=P.CODE):
    return '650ed039+' + '+'.join(code) + ' [horizon:=2.0 ' + ' '.join(f'{k}:={v}' for k, v in gains.items()) + ']'


def selection(picked):
    f = tempfile.NamedTemporaryFile('w', suffix='.json', delete=False)
    json.dump(dict(picked=picked), f)
    f.close()
    return f.name


class Checks(unittest.TestCase):
    def test_accepts_the_expected_state(self):
        self.assertEqual(P.check_arm([state(P.DEFAULTS)] * 3, P.DEFAULTS), [])

    def test_flags_other_gains_missing_gains_other_code_and_mixed_states(self):
        other = dict(P.DEFAULTS, beta=1.4)
        self.assertTrue(P.check_arm([state(other)], P.DEFAULTS))
        self.assertTrue(P.check_arm([state({})], P.DEFAULTS))
        self.assertTrue(P.check_arm([state(P.DEFAULTS, ('dwa_node:5ae4cb0b9e', 'dwa_core:deadbeef00'))], P.DEFAULTS))
        self.assertTrue(P.check_arm([state(P.DEFAULTS), state(other)], P.DEFAULTS))

    def test_selection(self):
        g = dict(P.DEFAULTS, gamma=0.7)
        self.assertEqual(P.expected_gains(selection(dict(gains=g))), {'D': P.DEFAULTS, 'F': g})
        with self.assertRaises(SystemExit):
            P.expected_gains(selection(None))


if __name__ == '__main__':
    unittest.main()
