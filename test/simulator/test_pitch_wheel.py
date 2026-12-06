import importlib.util
import math
import unittest


has_physics = all(importlib.util.find_spec(m) is not None for m in ('mujoco', 'numpy'))
if has_physics:
    import numpy as np
    import pitch_gait_energy as gait
    import pitch_gait_trials as study


@unittest.skipUnless(has_physics, 'install the optional MuJoCo simulator dependencies')
class PitchWheelTests(unittest.TestCase):
    def test_fixed_axis_pulses_match_the_may_medians(self):
        for current, observed in [(50, 13.71), (100, 58.825), (300, 205.88),
                                  (400, 263.93), (700, 347.20), (-1200, -347.20)]:
            with self.subTest(current=current):
                goal, rise = gait.bench_drive(current)
                dt, torque, speed = .00025, 0., 0.
                for _ in range(400):
                    torque += -math.expm1(-dt/rise) * (goal-torque)
                    drag = .0016 * gait.clip(speed/(30*gait.RPM_TO_RAD_S), 1.)
                    speed += (torque-drag)*dt/gait.WHEEL_INERTIA
                self.assertAlmostEqual(speed/gait.RPM_TO_RAD_S, observed, delta=1.)
        self.assertEqual(gait.bench_drive(700), gait.bench_drive(1200))
        self.assertEqual(gait.bench_drive(0)[0], 0.)

    def test_lower_coasting_loss_requires_a_new_drive_calibration(self):
        for peak, measured in [(300,205.88), (400,263.93)]:
            goal, rise = gait.bench_drive(peak,gait.SEPTEMBER_DRIVE_NM)
            self.assertLess(goal, gait.bench_drive(peak)[0])
            speed = torque = 0.
            dt = .00025
            for _ in range(400):
                torque += -math.expm1(-dt/rise)*(goal-torque)
                speed += (torque-.00091*gait.clip(speed/(30*gait.RPM_TO_RAD_S),1.))*dt/gait.WHEEL_INERTIA
            self.assertAlmostEqual(speed/gait.RPM_TO_RAD_S, measured, delta=.15)

    def test_speed_limit_permits_the_reversal_and_preserves_momentum(self):
        dt, cap = .0005, 1050*gait.RPM_TO_RAD_S
        for sign in (-1,1):
            at_rail = sign*cap
            self.assertEqual(gait.limit_wheel_torque(-sign*.016, at_rail, cap, dt), 0.)
            self.assertEqual(gait.limit_wheel_torque(sign*.016, at_rail, cap, dt), sign*.016)
            before = sign*(cap-.01)
            delivered = gait.limit_wheel_torque(-sign*.016, before, cap, dt)
            self.assertAlmostEqual(before-delivered*dt/gait.WHEEL_INERTIA, at_rail)

    def test_speed_fade_applies_only_to_acceleration(self):
        cap = 1050*gait.RPM_TO_RAD_S
        for sign in (-1,1):
            self.assertEqual(gait.motoring_fraction(-sign, sign*300*gait.RPM_TO_RAD_S, cap), 1.)
            self.assertAlmostEqual(gait.motoring_fraction(-sign, sign*cap, cap), .1)
            self.assertEqual(gait.motoring_fraction(sign, sign*cap, cap), 1.)

    def test_energy_and_gravity_have_consistent_signs_and_units(self):
        step = 1e-7
        for deg in (-8., -1., 1., 8.):
            angle = deg*gait.RAD
            slope = (study.roll_potential(angle+step)-study.roll_potential(angle-step))/(2*step)
            self.assertAlmostEqual(slope, gait.gravity_slope(angle), places=8)

    def test_foot_capture_requires_fresh_outgoing_foot_motion_on_the_correct_side(self):
        for side, foot in ((1,0),(-1,1)):
            controller = study.MomentumPitch(.01575,.04886,rpm_limit=1050)
            for t, lead in ((0.,4.), (.025,7.5)):
                angles = [0.,0.]
                angles[foot] = lead/gait.SOLE_ARM_MM
                controller.observe(gait.Frame(t, angles))
            self.assertGreater(controller.excess_reach(.055,side),0.)
            self.assertEqual(controller.excess_reach(.055,-side),0.)
            self.assertEqual(controller.excess_reach(.15,side),0.)

    def test_turning_does_not_project_foot_separation_into_midheading_step(self):
        dt = .005
        case = gait.Case(.52, True, second_half=.37, dt=dt)
        rows = np.zeros((25, gait.WHEEL_LIMITED+1))
        rows[:,gait.TIME] = np.arange(len(rows))*dt
        for start, stop, foot, angle, y, x in [(0,8,0,-6.,0.,0.), (8,16,1,6.,8.,47.),
                                               (16,25,0,-6.,16.,0.)]:
            rows[start:stop, gait.LOAD.start+foot] = gait.WEIGHT
            rows[start:stop, gait.YAW] = angle*gait.RAD
            rows[start:stop, gait.SOLE_Y.start+foot] = y
            rows[start:stop, gait.SOLE_X.start+foot] = x
        result = study.floor_metrics(rows,case,[])
        self.assertEqual(result['transfers'],2)
        self.assertEqual(result['mid_short'],2)
        self.assertEqual(result['short'],0)
        self.assertAlmostEqual(result['strides'][0][0],8.*math.cos(6*gait.RAD))
        self.assertFalse(result['meets_continuity'])
