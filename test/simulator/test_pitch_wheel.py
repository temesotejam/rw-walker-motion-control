import importlib.util
from dataclasses import replace
import math
import unittest


has_physics = all(importlib.util.find_spec(m) is not None for m in ('mujoco', 'numpy'))
if has_physics:
    import numpy as np
    import pitch_gait_energy as gait
    import pitch_gait_trials as study
    import pitch_machine_run as machine


@unittest.skipUnless(has_physics, 'install the optional MuJoCo simulator dependencies')
class PitchWheelTests(unittest.TestCase):
    def test_machine_energy_error_adds_or_removes_work(self):
        gains = machine.SELECTED
        case = machine.Machine()
        t = 2. * gains.half_period * 2
        no_energy = replace(gains, energy=0.)
        for rate, expected_sign in ((.1, 1.), (2., -1.)):
            state = (t, gains.centre_deg*gait.RAD, rate, 0., 0., (0., 0.))
            difference = (machine.requested_torque(gains, case, *state)
                          - machine.requested_torque(no_energy, case, *state))
            self.assertGreater(expected_sign*difference*rate, 0.)

    def test_quantized_pulses_respect_the_requested_on_time(self):
        period = .065
        window = machine.PulseWindow(machine.Machine(max_command_ma=1200., pulse_period_s=period, max_duty=.175))
        duration = 100*period
        ticks = np.arange(round(duration/machine.SAMPLE))
        emitted = [window.sample(i*machine.SAMPLE, 1200.) for i in ticks]
        on_time = np.count_nonzero(emitted)*machine.SAMPLE
        self.assertLessEqual(on_time, .175*duration + 1e-10)
        self.assertLess(.175*duration-on_time, machine.SAMPLE+1e-10)

    def test_offset_window_charges_at_most_one_partial_slot_at_interval_edges(self):
        case = machine.Machine(max_command_ma=1200., pulse_period_s=.180, max_duty=.175, pulse_phase=.25)
        policy = machine.PulseWindow(case)
        duration = 100*case.pulse_period_s
        ticks = np.arange(round(duration/machine.SAMPLE))
        on = [policy.sample(i*machine.SAMPLE, 1200.) for i in ticks]
        on_time = np.count_nonzero(on)*machine.SAMPLE
        self.assertLessEqual(abs(on_time-case.max_duty*duration),
                             case.max_duty*case.pulse_period_s + machine.SAMPLE)

    def test_small_pulses_use_the_selected_driver_command(self):
        for sign in (-1., 1.):
            policy = machine.PulseWindow(machine.Machine(max_command_ma=200., pulse_period_s=.180, max_duty=.175))
            self.assertEqual(policy.sample(0., sign*200.), sign*200.)
            self.assertEqual(policy.sample(.07, sign*200.), 0.)

    def test_machine_preserves_current_tail_and_measured_torque_ceiling(self):
        average, end = machine.motor_interval(1200., 7.38, 0.)
        self.assertGreater(end, average)
        self.assertGreater(average, 0.)
        self.assertLess(end, .01725)
        self.assertAlmostEqual(machine.motor_goal(-1200., 7.38)[0], -.01725)
        tail, next_end = machine.motor_interval(0., 7.38, end)
        self.assertGreater(tail, next_end)
        self.assertGreater(next_end, 0.)
        self.assertAlmostEqual(next_end, end*math.exp(-machine.SAMPLE/.073))

    def test_history_motor_includes_signed_coast_and_delayed_release(self):
        for direction in (-1., 1.):
            idle = machine.WheelHistory()
            self.assertEqual(idle.step(0., 0., 7.4), 0.)
            self.assertLess(direction*idle.step(0., direction*300., 7.4), 0.)
            moving = machine.WheelHistory()
            growing = [direction*moving.step(direction*1200., 0., 7.4) for _ in range(15)]
            self.assertGreater(growing[-1], growing[0])
            tail = [direction*moving.step(0., 0., 7.4) for _ in range(40)]
            self.assertGreater(tail[0], tail[-1])
            self.assertGreater(tail[-1], 0.)

    def test_motor_acceleration_drops_as_encoder_speed_increases(self):
        for direction in (-1., 1.):
            moving, stopped = machine.WheelHistory(), machine.WheelHistory()
            for _ in range(30):
                fast = moving.step(direction*1200., direction*450., 7.4)
                slow = stopped.step(direction*1200., 0., 7.4)
            self.assertLess(direction*fast, direction*slow)
            self.assertGreater(direction*fast, 0.)

    def test_walking_pulse_calibration_changes_drive_but_preserves_coast(self):
        for sign in (-1., 1.):
            for magnitude, gain in ((100., .55), (300., .55), (350., .675), (400., .80),
                                    (800., .90), (1200., 1.)):
                with self.subTest(sign=sign, magnitude=magnitude):
                    old = machine.WheelHistory()
                    calibrated = machine.WheelHistory(correct_moderate=True)
                    self.assertAlmostEqual(calibrated.step(sign*magnitude, 0., 7.4),
                                           gain*old.step(sign*magnitude, 0., 7.4))
            self.assertAlmostEqual(machine.WheelHistory(True).step(0., sign*300., 7.4),
                                   machine.WheelHistory().step(0., sign*300., 7.4))

    def test_transfer_uses_the_advancing_foot_and_the_signed_speed_margin(self):
        case = machine.Machine(max_command_ma=400.)
        transfer = machine.TransferWindow(2.5, 2., 18., 300., 120.)
        for sign in (-1., 1.):
            rate = sign*.5
            angle = sign*2.5*gait.RAD-transfer.prediction_s*rate
            def command(rpm, lead, base=0., position=angle):
                return transfer.command(case, .02, base, position, rate, rpm, lead)
            self.assertAlmostEqual(command(0., 0.), sign*360.)
            self.assertAlmostEqual(command(0., sign*8.), 0.)
            self.assertAlmostEqual(command(sign*case.max_rpm, 0.), 0.)
            self.assertAlmostEqual(command(-sign*case.max_rpm, 0.), sign*360.)
            self.assertAlmostEqual(command(sign*300., sign*8., sign*.01, angle-sign*3.*gait.RAD), 0.)

    def test_placement_is_relative_to_the_last_opposite_support(self):
        a = np.zeros((60, 18))
        a[:, 0] = (1 + np.arange(len(a)))*machine.SAMPLE
        a[:, 3] = math.pi/2
        for group, (side, right_mm) in enumerate(((0, 0.), (1, 8.), (0, 6.))):
            window = slice(20*group, 20*(group+1))
            a[window, 6+side] = gait.WEIGHT
            a[window, 10+side] = right_mm
        steps = machine.floor_steps(a)
        self.assertEqual([s for _, s, _ in steps], [1, 0])
        np.testing.assert_allclose([w for _, _, w in steps], [8., -2.])
        self.assertFalse(machine.evaluate(a, 1.)['passed'])
        self.assertEqual(machine.floor_steps(a, .105), [])

    def test_right_hinge_dry_friction_is_bounded_about_its_neutral_angle(self):
        self.assertAlmostEqual(machine.right_joint_resistance(.4*gait.RAD), .018)
        for sign in (-1., 1.):
            self.assertAlmostEqual(machine.right_joint_resistance((.4+sign*.75)*gait.RAD), .01375)
            self.assertAlmostEqual(machine.right_joint_resistance((.4+sign*2.)*gait.RAD), .001)

    def test_swing_start_uses_two_exposures_and_the_roll_at_capture(self):
        for direction, side in ((1., 0), (-1., 1)):
            with self.subTest(direction=direction):
                observer = machine.FootReleaseAngles()
                roll_deg = [-2., -1., 1., 2., 3., 4., 5., 6.]
                foot_deg = [0., 0., 0., .20, .50, .60, .70, .80]
                for tick in range(32):
                    capture = tick-6
                    feet = np.zeros(2)
                    feet[side] = foot_deg[max(0, capture)//5]*gait.RAD
                    observer.sample(tick, direction*roll_deg[tick//5]*gait.RAD, capture, feet)
                    if tick < 31:
                        self.assertFalse(observer.angles[side])
                self.assertAlmostEqual(observer.angles[side][0], 2.5)
                self.assertFalse(observer.angles[1-side])

    def test_work_schedule_waits_for_both_feet_and_respects_the_driver_limit(self):
        case = machine.Machine(max_command_ma=320.)
        loop = machine.ShortStepControl()
        loop.sensor.angles[0].extend([2.8]*4)
        loop.sensor.angles[1].extend([1.5]*3)
        feet = np.zeros(2)
        loop.command(case, 1, -5, .01, .3, 0., 0., feet)
        self.assertIsNone(loop.observed)
        self.assertEqual(loop.blend, 0.)
        loop.sensor.angles[1].append(1.5)
        request = loop.command(case, 2, -4, .01, .3, 0., 0., feet)
        self.assertEqual(loop.observed, 1.)
        self.assertAlmostEqual(loop.blend, machine.SAMPLE/.30)
        self.assertLessEqual(abs(request), 320.)
        self.assertAlmostEqual(loop.observation['right_release_deg'], -1.5)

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
