import unittest

import numpy as np

from power_eval.unified.press_motion import press_curve


class LinearTestArm:
    def forward(self, q):
        return np.array(q[:3]), np.eye(3)

    def inverse(self, xyz, orientation, seed):
        return np.r_[xyz, seed[3:]]


class TestPressMotion(unittest.TestCase):
    def test_inward_path_does_not_stop_at_intermediate_offsets(self):
        start = np.array([0.075, 0, 0, 0, 0, 0])
        curve, duration = press_curve(
            LinearTestArm(),
            start,
            np.zeros(3),
            np.array([1, 0, 0]),
            np.eye(3),
            [2.0] * 6,
        )
        t = np.linspace(0.0, 1.0, 1001)
        s = t**3 * (10.0 - 15.0 * t + 6.0 * t * t)
        gap = curve(s)[:, 0]
        speed = curve.derivative()(s)[:, 0] * (30 * t**2 * (1 - t) ** 2) / duration
        self.assertAlmostEqual(gap[0], 0.075)
        self.assertAlmostEqual(gap[-1], -0.0065)
        self.assertTrue(np.all(np.diff(gap) < 0))
        for offset in [0.035, 0.012, 0.003, -0.002]:
            self.assertLess(speed[np.argmin(abs(gap - offset))], -0.01)
        self.assertAlmostEqual(speed[0], 0.0)
        self.assertAlmostEqual(speed[-1], 0.0)
        self.assertLessEqual(max(abs(speed)), 0.081)
