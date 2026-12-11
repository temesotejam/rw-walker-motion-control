import unittest

import numpy as np

from hip_speed_fusion import GRAVITY_MM_S2, bridge_speed, forward_acceleration, remove_slow_bias


class HipSpeedFusionTests(unittest.TestCase):
    def test_levelling_removes_gravity_and_preserves_forward_sign(self):
        roll = np.radians([-12., 0., 12.])
        ay, az = np.sin(roll), -np.cos(roll)
        np.testing.assert_allclose(forward_acceleration(ay, az, roll), 0., atol=1.e-10)
        forward_specific_force = .01
        ay -= forward_specific_force*np.cos(roll)
        az -= forward_specific_force*np.sin(roll)
        np.testing.assert_allclose(forward_acceleration(ay, az, roll), .01*GRAVITY_MM_S2, atol=1.e-10)

    def test_prediction_anchors_on_new_speed_without_changing_the_previous_gap(self):
        t = np.arange(5)*.01
        observed = [12., np.nan, np.nan, 30., np.nan]
        acceleration = np.full(5, 100.)
        velocity, filled = bridge_speed(t, observed, acceleration)
        np.testing.assert_allclose(velocity, [12., 13., 14., 30., 31.])
        np.testing.assert_array_equal(filled, [False, True, True, False, True])

    def test_stale_imu_and_elapsed_time_do_not_extend_the_gap(self):
        t = [.00, .02, .04, .06, .09, .10, .14, .20]
        observed = [10., np.nan, np.nan, 15., np.nan, np.nan, np.nan, np.nan]
        acceleration = [100., np.nan, 100., 100., 100., 100., 100., 100.]
        np.testing.assert_allclose(bridge_speed(t, observed, acceleration)[0],
                                   [10., np.nan, np.nan, 15., np.nan, np.nan, np.nan, np.nan])
        np.testing.assert_allclose(bridge_speed(t, observed)[0],
                                   [10., 10., 10., 15., 15., 15., 15., np.nan])

    def test_correction_is_bounded_and_bias_does_not_bridge_missing_acceleration(self):
        t = [0., .01, .02, .03, .04]
        acceleration = [4000., 4000., 4000., np.nan, 120.]
        speed, _ = bridge_speed(t, [4., np.nan, np.nan, np.nan, np.nan], acceleration)
        np.testing.assert_allclose(speed, [4., 34., 34., np.nan, np.nan])
        residual = remove_slow_bias(t, acceleration)
        np.testing.assert_allclose(residual, [0., 0., 0., np.nan, 0.])
