import unittest

import numpy as np

from sole_odometry import Sole, estimate, forward, forward_walk_increments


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


class ForwardWalkTests(unittest.TestCase):
    soles = (Sole(0., 67.091, 150.5, -45., -5., -27., 27.),
             Sole(0., 67.091, 150.5, 5., 45., -27., 27.))

    def run_trace(self, time, feet, rate=1., yaw=0.):
        zero = np.zeros(len(time))
        return forward_walk_increments(self.soles, time, zero, zero, zero+yaw, zero+rate, feet)

    def test_forward_swing_uses_stationary_opposite_foot(self):
        for side in (0, 1):
            feet = np.zeros((2, 2))
            feet[1, side] = np.radians(4.)
            body, soles = self.run_trace([0., .025], feet)
            np.testing.assert_allclose(body, 0., atol=1.e-10)
            np.testing.assert_allclose(soles[0, 1-side], 0., atol=1.e-10)
            self.assertGreater(-soles[0, side, 1], 5.)

    def test_quiet_marker_jitter_does_not_accumulate(self):
        t = np.arange(101) * .025
        feet = np.zeros((101, 2))
        feet[1::2, 0] = .001
        body, soles = self.run_trace(t, feet, rate=0.)
        np.testing.assert_allclose(body.sum(axis=0), 0., atol=1.e-10)
        np.testing.assert_allclose(soles.sum(axis=0), 0., atol=1.e-10)

    def test_missing_frame_and_nonmonotone_time_are_local(self):
        t = [0., .075, .155, .155, .14, .165, .19, .215]
        feet = np.zeros((len(t), 2))
        feet[5, 1] = np.nan
        body, soles = self.run_trace(t, feet)
        for xy in (body, soles):
            self.assertTrue(np.isnan(xy[1:6]).all())
            np.testing.assert_allclose(xy[[0, 6]], 0.)

    def test_yaw_wrap_and_prefix_invariance(self):
        t = [0., .025, .05]
        feet = [[0., 0.], [.01, 0.], [.025, -.005]]
        full = self.run_trace(t, feet, yaw=np.radians([179., -179., -177.]))
        prefix = self.run_trace(t[:2], feet[:2], yaw=np.radians([179., 181.]))
        for x, y in zip(full, prefix):
            np.testing.assert_allclose(x[:1], y, atol=1.e-10)

    def test_incompatible_shapes_are_rejected(self):
        with self.assertRaises(ValueError):
            self.run_trace([0., .025], [[0.], [0.]])
