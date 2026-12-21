#!/usr/bin/env python3
"""Tests of p16dwa_six.py's smoothness helper (constant command: zero acceleration, no reversal; a flip counts once)."""
import os, sys, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import p16dwa_six as S  # noqa: E402


def log(w):
    return [dict(t=i * 0.1, vx=0.3, vyaw=w(i)) for i in range(100)]


class Smoothness(unittest.TestCase):
    def test_constant_command(self):
        s = S.smoothness(log(lambda i: 0.2))
        self.assertAlmostEqual(s['accel_lin_0p1'], 0.0)
        self.assertAlmostEqual(s['accel_ang_0p5'], 0.0)
        self.assertEqual(s['reversals_per_s'], 0)

    def test_one_reversal_and_smaller_acceleration_with_the_longer_window(self):
        s = S.smoothness(log(lambda i: 0.5 if i < 50 else -0.5))
        self.assertAlmostEqual(s['reversals_per_s'], 1 / 9.9)
        self.assertGreater(s['accel_ang_0p1'], s['accel_ang_0p5'])


if __name__ == '__main__':
    unittest.main()
