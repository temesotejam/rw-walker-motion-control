import importlib.util
import math
from types import SimpleNamespace
import unittest


available = all(importlib.util.find_spec(name) for name in ('mujoco', 'numpy'))
if available:
    import numpy as np
    import pitch_machine_run as plant


@unittest.skipUnless(available, 'requires simulator dependencies')
class RollBreakawayTests(unittest.TestCase):
    def setUp(self):
        model = SimpleNamespace(
            geom_bodyid=np.array([1, 1, 2, 2]),
            geom_pos=np.array([(x, y, -.083) for x in (-.020, .020) for y in (-.027, .027)]),
            body=lambda side: SimpleNamespace(id={'left': 1, 'right': 2}[side]),
        )
        self.contact = plant.RollContact(model, plant.Machine(pitch_deg=0., geometry_offset_deg=0.))

    def test_hold_and_release_against_the_same_moment_in_both_directions(self):
        gain = plant.WITH_FEET[0]
        for side in (-1., 1.):
            feet = (.15, 0.) if side > 0. else (0., .15)
            angle = side*.08
            capacity = self.contact.support_moment_nm(angle, feet)*gain*1000.
            self.assertGreater(capacity, 0.)
            for direction in (-1., 1.):
                drive = direction*capacity
                self.assertEqual(self.contact.acceleration(angle, 0., feet, (0., 0.), .9*drive, gain), 0.)
                self.assertAlmostEqual(self.contact.acceleration(angle, 0., feet, (0., 0.), 1.5*drive, gain), .5*drive)
        self.assertAlmostEqual(self.contact.support_moment_nm(-.08, (0., .15)),
                               self.contact.support_moment_nm(.08, (.15, 0.)))

    def test_sliding_raised_foot_and_removal_of_existing_momentum(self):
        gain = plant.WITH_FEET[0]
        for side in (-1., 1.):
            fast = side*plant.RollContact.moving_rate
            for body_rate, feet_rate in ((fast, (0., 0.)), (0., (fast, 0.)), (0., (0., fast))):
                self.assertEqual(self.contact.acceleration(0., body_rate, (0., 0.), feet_rate, 3., gain), 3.)
            self.assertEqual(self.contact.support_moment_nm(side*.15, (0., 0.)), 0.)
            v = side*.002
            acceleration = self.contact.acceleration(0., v, (0., 0.), (0., 0.), 0., gain)
            self.assertAlmostEqual(v+plant.SAMPLE*acceleration, 0.)

    def test_rocker_preserves_central_fit_and_both_large_angle_slopes(self):
        transition = math.radians(4.)
        step = 1.e-6
        for coeff in (plant.WITH_FEET, plant.ROLL_ONLY):
            def acceleration(angle, knee=None, offset=0.):
                return plant.roll_acceleration(coeff,angle,.7,(.04,.01),.002,knee,offset)

            expected = -1000.*coeff[0]*plant.gait.WEIGHT*(plant.SOLE_RADIUS_M-plant.COM_HEIGHT_M)
            for side in (-1.,1.):
                knee = side*transition
                self.assertEqual(acceleration(knee,transition),acceleration(knee))
                self.assertAlmostEqual(acceleration(knee+side*step,transition)-acceleration(knee),side*step*expected)
                interior = side*math.radians(12.)
                self.assertAlmostEqual((acceleration(interior+step,transition)-acceleration(interior,transition))/step,expected)
                offset = math.radians(-2.)
                edge = side*plant.ARC_END_RAD-offset
                # At the physical end of the arc the fixed pivot begins reducing the restoring torque.
                slope = (acceleration(edge+side*step,transition,offset)-acceleration(edge,transition,offset))/(side*step)
                self.assertAlmostEqual(slope,expected+1000.*coeff[0]*plant.gait.WEIGHT*plant.SOLE_RADIUS_M,places=5)
