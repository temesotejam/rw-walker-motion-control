import importlib.util
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'analysis/simulator'))
AVAILABLE = all(importlib.util.find_spec(name) for name in ('numpy', 'mujoco'))
if AVAILABLE:
    import numpy as np
    from mount45 import HIP, Plant, verify, plant
    from mount45_cad import suspension
    from mount45_replay import torque, audit, TIME, RAD


@unittest.skipUnless(AVAILABLE, 'optional PC simulator')
class Mount45(unittest.TestCase):
    def test_cad_suspension_and_no_global_override(self):
        original = plant.MASS
        verify()
        self.assertEqual(plant.MASS, original)
        np.testing.assert_allclose(suspension()['first_three_mm'][1:], [11.526,24.686], atol=.001)
        np.testing.assert_allclose(HIP+Plant().z, 107.45021, atol=.0001)
        np.testing.assert_allclose(Plant().parts()['body'][1][1:]*1000,[10.5602,35.775],atol=.001)
        self.assertAlmostEqual(Plant().inertia(), .003142586, places=8)

    def test_leg_changes_the_energy_valley(self):
        p = Plant()
        angles = np.arange(-10.,10.,.01)*RAD
        for right, expected in [(0,0), (2,-4.33), (4,-6.64)]:
            u = p.potential(angles,0.,0.,right*RAD)
            self.assertAlmostEqual(angles[np.argmin(u)]/RAD, expected, delta=.02)
            np.testing.assert_allclose(u,p.potential(-angles,0.,right*RAD,0.),atol=1e-8)
        # A rear-edge sensitivity must affect the raised-toe configuration only.
        shorter = Plant(rear_retreat_mm=8.)
        self.assertLess(shorter.potential(0.,0.,0.,2*RAD),p.potential(0.,0.,0.,2*RAD))
        self.assertAlmostEqual(shorter.potential(0.,RAD),p.potential(0.,RAD))

    def test_rotor_reaction_and_no_gyroscopic_power(self):
        q = np.arange(8)*.1
        v = np.linspace(-4.,2.,8)
        np.testing.assert_allclose(torque(q*0,v,0.,-.002),[0.,.002,0.])
        self.assertAlmostEqual(v[3:6]@torque(q,v,.004,0.),0.)

    def test_equal_heights_do_not_imply_a_load_measurement(self):
        zero = np.zeros((len(TIME),3))
        status = audit((zero,None,TIME,zero[:,:2],None,None))
        self.assertEqual(status['count'],413)
        self.assertEqual(status['pitch_offset']['0.0']['right_lower'],0)
        self.assertAlmostEqual(status['pitch_offset']['0.0']['median_work_mJ'],0.)
