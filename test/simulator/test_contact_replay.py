import csv
import importlib.util
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'analysis/simulator'))
AVAILABLE = all(importlib.util.find_spec(name) for name in ('numpy', 'mujoco'))
if AVAILABLE:
    import mujoco as mj
    import numpy as np
    from contact_replay import (configure_contact, drive_and_heading, heading_distance,
                                november_contact_hypothesis, position_rate)


@unittest.skipUnless(AVAILABLE, 'simulator dependencies required')
class ContactReplayTests(unittest.TestCase):
    def test_contact_variant_changes_only_requested_bearing_and_spin_resistance(self):
        model = mj.MjModel.from_xml_string('''<mujoco><default>
          <joint solreffriction=".003 1" solimpfriction=".999 .9999 .0001"/>
          <geom friction=".20 0 0"/></default><worldbody>
          <geom type="plane" size="1 1 .1"/><body><joint name="left_foot"/>
          <geom size=".01"/><body pos=".1 0 0"><joint name="right_foot"/>
          <geom size=".01"/></body></body></worldbody></mujoco>''')
        original = model.dof_solimp.copy()
        configure_contact(model, ())
        np.testing.assert_equal(model.dof_solimp, original)
        self.assertTrue(np.all(model.geom_condim == 3))
        november_contact_hypothesis(model, None, 0.)
        np.testing.assert_equal(model.dof_solimp[0], original[0])
        np.testing.assert_allclose(model.dof_solref[1], [.02, 1.])
        np.testing.assert_allclose(model.geom_friction[:, 0], .15)
        np.testing.assert_allclose(model.geom_friction[:, 1], .004)
        self.assertTrue(np.all(model.geom_condim == 4))
        model.geom_friction[:, 0] = .3
        november_contact_hypothesis(model, None, .010)
        np.testing.assert_allclose(model.geom_friction[:, 0], .3)

    def test_hip_forward_uses_right_positive_yaw_and_left_positive_trace(self):
        a = np.zeros((3, 6))
        a[:, 3] = math.pi/2.
        a[:, 4] = [0., 40., 80.]
        a[:, 5] = [0., -2., -6.]
        np.testing.assert_allclose(heading_distance(a), [0., 2., 6.], atol=1.e-9)

    def test_offline_reference_uses_centre_of_interval(self):
        q, v = position_rate(.5, np.array([0., 1.]), np.array([.1, .5]), .025)
        self.assertAlmostEqual(q, .3)
        self.assertAlmostEqual(v, .4)

    def test_logged_gyro_unwraps_before_replaying_right_positive_heading(self):
        fields = 'state_id,t_test_ms,roller_applied_current_mA,roller_battery_mV,gyro_heading_deg'.split(',')
        with TemporaryDirectory() as folder:
            path = Path(folder)
            with (path/'timeseries.csv').open('w', newline='') as output:
                writer = csv.writer(output)
                writer.writerow(fields)
                writer.writerows([[2, 0, 0, 7500, 30], [3, 5, -220, 7480, 179],
                                  [3, 10, 300, 7410, -179], [3, 10, 300, 7410, -179]])
            t, current, volts, yaw = drive_and_heading(path)
            np.testing.assert_allclose(t, [.005, .010])
            np.testing.assert_equal(current, [-220, 300])
            self.assertAlmostEqual(volts, 7.480)
            np.testing.assert_allclose(np.rad2deg(yaw), [0., -2.], atol=1.e-9)
