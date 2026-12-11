import unittest

import numpy as np

from sole_odometry import Sole, estimate, forward


class SoleOdometryTests(unittest.TestCase):
    def test_toe_stays_fixed_while_the_sole_rotates_forward(self):
        sole = Sole(0., 67., 150., -45., 45., -28., 27.)
        pitch = np.radians([10., 20.])
        zero = np.zeros(2)
        increments, markers, _ = estimate(sole, zero, pitch, zero, zero)
        front_offset = sole.front_mm - sole.marker[1]
        expected_world_y = -(np.cos(pitch[1]) - np.cos(pitch[0])) * front_offset
        np.testing.assert_allclose(increments, [[0., expected_world_y]], atol=1.e-9)
        self.assertAlmostEqual(markers[0, 0], 0.)

    def test_world_right_is_forward_after_a_right_quarter_turn(self):
        self.assertAlmostEqual(forward(np.array([8., 0.]), np.pi / 2.), 8.)
        self.assertAlmostEqual(forward(np.array([0., -8.]), 0.), 8.)

    def test_constant_attitude_has_zero_inferred_displacement(self):
        sole = Sole(1., 67., 150., 6., 46., -28., 27.)
        hold = np.full(4, .12)
        increments, _, _ = estimate(sole, hold, hold, hold, np.zeros(4))
        np.testing.assert_allclose(increments, 0., atol=1.e-12)
