import importlib.util
from dataclasses import replace
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch


has_physics = all(importlib.util.find_spec(m) is not None for m in ('mujoco', 'numpy'))
if has_physics:
    import numpy as np
    import pitch_gait_energy as gait
    import pitch_gait_trials as study
    import pitch_machine_run as machine
    import load_transfer_replay as load_replay
    import robust_step_energy as step_energy


@unittest.skipUnless(has_physics, 'install the optional MuJoCo simulator dependencies')
class PitchWheelTests(unittest.TestCase):
    @unittest.skipUnless(Path(gait.plant.SOURCE).exists() if has_physics else False, 'requires walker CAD')
    def test_partial_run_starts_with_measured_wheel_and_body_state(self):
        case = replace(machine.Machine(), free_pitch=True, start_roll_deg=7.9)
        initial_feet = np.radians([2., 1.])
        seen = []

        def capture(model, data, time):
            if time == 0.:
                seen.extend(data.qpos[model.joint(side+'_foot').qposadr[0]] for side in gait.FEET)

        trace = machine.run(case, machine.SELECTED, machine.SAMPLE, gait.plant.SOURCE,
                            initial_encoder_rpm=-554., initial_roll_rate=.02,
                            initial_foot_rad=initial_feet, replay_constraints=capture)
        np.testing.assert_allclose(seen, initial_feet)
        np.testing.assert_allclose(trace[0, [1, 2, 12]], [math.radians(7.9), .02, 554.])

    def test_rear_contact_retreat_preserves_mass_and_landmarks(self):
        if not gait.plant.SOURCE.is_file():
            self.skipTest('requires the supplied walker CAD')
        args = (*gait.plant.read_cad(gait.plant.SOURCE)[:2], .0005, 3, .20, .4, .00015, 1., 120., True, .006)
        full = gait.plant.build(*args, right_heel_relief_mm=.4)
        short = gait.plant.build(*args, right_heel_relief_mm=.4, rear_contact_retreat_mm=8.)
        np.testing.assert_array_equal(full.site_pos, short.site_pos)
        np.testing.assert_array_equal(full.body_mass, short.body_mass)
        for side in ('left', 'right'):
            pads = full.geom_bodyid == full.body(side).id
            a, b = full.geom_pos[pads, 1], short.geom_pos[pads, 1]
            self.assertAlmostEqual(a.max()-b.max(), .008)
            self.assertEqual(a.min(), b.min())
        with self.assertRaises(ValueError):
            gait.plant.build(*args, rear_contact_retreat_mm=56.)

    @unittest.skipUnless(Path(gait.plant.SOURCE).exists() if has_physics else False, 'requires walker CAD')
    def test_measured_reaction_impulse_changes_absolute_wheel_momentum(self):
        case = replace(machine.Machine(), free_pitch=True, wheel_model=machine.FIELD_WHEEL_MODEL)
        torque = [.003, -.002, 0.]
        trace = machine.run(case, machine.SELECTED, 3*machine.SAMPLE, gait.plant.SOURCE,
                            observed_reaction_torque=lambda t: torque[round(t/machine.SAMPLE)])
        np.testing.assert_allclose(trace[:, 15], torque)
        momentum = gait.WHEEL_INERTIA*(trace[:, 12]*gait.RPM_TO_RAD_S+trace[:, 2])
        np.testing.assert_allclose(np.diff(momentum), -machine.SAMPLE*np.array(torque[:-1]))

    def test_signed_bias_moves_whole_com_and_both_soles_independently(self):
        if not gait.plant.SOURCE.is_file():
            self.skipTest('requires the supplied walker CAD')
        args = (*gait.plant.read_cad(gait.plant.SOURCE)[:2], .0005, 3, .20, .4, .00015, 1., 120., True, .006)
        nominal = gait.plant.build(*args)

        def centre_of_mass(model):
            state = gait.plant.mj.MjData(model)
            gait.plant.mj.mj_forward(model, state)
            return np.average(state.xipos, weights=model.body_mass, axis=0)

        for com, height in ((2., 0.), (0., 1.), (-2., -1.)):
            with self.subTest(com=com, height=height):
                model = gait.plant.build(*args, lateral_com_mm=com, sole_height_difference_mm=height)
                np.testing.assert_allclose(centre_of_mass(model)-centre_of_mass(nominal), [com*.001, 0., 0.], atol=1e-10)
                for side, sign in (('left', 1), ('right', -1)):
                    pads = model.geom_bodyid == model.body(side).id
                    delta = model.geom_pos[pads] - nominal.geom_pos[pads]
                    np.testing.assert_allclose(delta[:, 2], sign*height*.0005, atol=1e-10)
                    np.testing.assert_allclose(delta[:, :2], 0., atol=1e-10)

    def test_forward_mechanical_stop_preserves_each_rear_clearance(self):
        if not gait.plant.SOURCE.is_file():
            self.skipTest('requires the supplied walker CAD')
        args=(*gait.plant.read_cad(gait.plant.SOURCE)[:2], .0005, 3, .20, .4, .00015, 1., 120., True, .006)
        open_model=gait.plant.build(*args)
        stopped=gait.plant.build(*args,forward_stop_deg=10.)
        both=gait.plant.build(*args,rear_clearance_deg=.8,forward_stop_deg=10.)
        for side in ('left_foot','right_foot'):
            self.assertFalse(open_model.joint(side).limited[0])
            self.assertTrue(stopped.joint(side).limited[0])
            self.assertLess(stopped.joint(side).range[0], -math.pi)
            self.assertAlmostEqual(stopped.joint(side).range[1], math.radians(10.))
            np.testing.assert_allclose(both.joint(side).range,np.radians([-.8,10.]))

    def test_field_stress_switches_only_the_plant_and_exercises_each_start_direction(self):
        stress = step_energy.field_cases(716043, stress=True)
        self.assertEqual(len(stress), 24)
        self.assertEqual({c.machine.camera_phase_ticks for c in stress}, set(range(5)))
        for band in (.00075, .0015, .003):
            group = [c for c in stress if c.machine.contact_height_band_m == band]
            self.assertEqual([sum(c.machine.sign == sign for c in group) for sign in (-1, 1)], [4, 4])
        for c in stress:
            first, second = c.changes
            self.assertEqual((first.at_s, second.at_s), (0., 15.))
            self.assertAlmostEqual(first.friction+second.friction, .4)
            self.assertAlmostEqual(first.drive_scale+second.drive_scale, 2.)
            self.assertAlmostEqual(first.restoring_scale+second.restoring_scale, 2.)

    def test_heading_lock_requires_both_phases_and_contiguous_valid_samples(self):
        tick = np.array([0, 1, 2, 7, 8, 9, 10, 11, 12])
        roll = np.ones(9)
        work_side = np.array([-1, 1, 1, -1, 1, 1, 0, -1, -1])
        requested = np.ones(9)
        yaw = np.full(9, 2.)
        total = np.full(9, 3.)
        def duration():
            return step_energy.heading_lock_seconds(tick, roll, work_side, requested, yaw, total)
        self.assertEqual(duration(), 3 * step_energy.DT)
        requested[0] = 0.
        roll[3] = -1.
        self.assertEqual(duration(), 0.)

    def test_floor_check_uses_signed_measured_heading_and_leaves_hidden_endpoints_empty(self):
        grid = np.arange(0., 6.1, machine.SAMPLE)
        with tempfile.TemporaryDirectory() as folder, patch.object(load_replay, 'PassiveFeet') as passive:
            file = Path(folder)/'track.csv'
            file.write_text('elapsed_s,floor_x_mm,floor_y_mm,start_yaw_deg\n'
                            '0,0,0,0\n0.03,0,0.3,0\n5.97,0,59.7,0\n6,0,60,0\n', encoding='utf-8')
            foot = passive.return_value
            foot.model.body.return_value.id = 0
            foot.model.joint.return_value.qposadr = [0]
            foot.state.xpos = np.zeros((1, 3))
            foot.state.qpos = np.zeros(1)
            foot.state.warning = []
            def forward_and_left(angle, rate):
                foot.state.xpos[0,:2] -= .001
            foot.advance.side_effect = forward_and_left
            result = load_replay.compare_floor_track(grid, 0.*grid, 0.*grid, None, file,
                         gyro_heading=(grid, np.minimum(90., 90.*grid)))
        first, second = result['windows'][:2]
        self.assertAlmostEqual(first['video_initial_forward_mm'], 59.7)
        self.assertGreater(first['model_initial_forward_mm'], 1100.)
        self.assertLess(first['forward_with_measured_heading_mm'], -900.)
        self.assertEqual(second['status'], 'video_endpoint_not_observed')
        self.assertNotIn('model_initial_forward_mm', second)

    def test_same_phase_floor_progress_uses_two_markers_and_keeps_missing_feet_unknown(self):
        t = np.arange(64)/30.
        floor = np.column_stack((t, np.zeros(len(t)), -10.*t))
        markers = [dict(tracking='both') for _ in t]
        halves = [dict(expected_swing=s, start_s=a, end_s=b, rise_deg=rise) for s, a, b, rise in
                  [('left', .2, .6, 1.), ('right', .6, 1., None),
                   ('left', 1., 1.4, 1.5), ('right', 1.4, 1.8, 2.)]]
        for i in np.flatnonzero(abs(t-1.8) < .1):
            markers[i]['tracking'] = 'right_only'
        report = load_replay.measured_cycle_progress(markers, floor, np.array([0., 1.]), halves)
        first, second = report['cycles']
        for key in ('initial_forward_mm', 'min_one_frame_mm', 'max_one_frame_mm'):
            self.assertAlmostEqual(first[key], -8.)
            self.assertIsNone(second[key])
        self.assertIsNone(first['right_rise_deg'])
        self.assertEqual(second['right_rise_deg'], 2.)
        self.assertEqual(load_replay.measured_cycle_progress(markers, floor, None, halves)['cycles'], [])
        halves[1]['start_s'] = .7
        self.assertEqual(len(load_replay.measured_cycle_progress(markers, floor, np.array([0., 1.]), halves)['cycles']), 1)

    def test_decisions_replay_current_and_wheel_limits_even_without_a_swing(self):
        rows = []
        cfg = step_energy.FROZEN
        controller = step_energy.StepEnergy(cfg, 1, rows.append)
        for tick in range(400):
            rpm = 600. if tick%2 else -600.
            controller.command(tick, -1 if tick<12 else 5, 0., 0., .1, rpm, np.zeros(2))
        data = np.array(rows, dtype=step_energy.DECISION_DTYPE)
        limits = dict(current_ma=800., torque_nm=.016, work_angle_rad=5.*gait.RAD, rpm=550., taper_rpm=95.)
        self.assertTrue(data['current_clipped'].any() and data['rpm_limited'].any())
        self.assertEqual(max(step_energy.check_decisions(data, cfg, 1, limits).values()), 0.)
        spans = step_energy.swing_intervals(data, machine.SAMPLE)
        self.assertEqual(len(spans), 1)
        self.assertEqual(spans[0]['end_s'], 2.)
        self.assertFalse(spans[0]['ended_by_crossing'])
        self.assertEqual(spans[0]['no_image_ticks'], 12)
        data['residual_mj'][17] += .1
        with self.assertRaisesRegex(ValueError, 'tick 17'):
            step_energy.check_decisions(data, cfg, 1, limits)

    def test_step_energy_cannot_use_hidden_plant_or_missing_camera_frames(self):
        case = step_energy.cases(123, 2)[0]
        different = replace(case.machine, mu=.4, left_loss=.05, voltage=6.1, max_rpm=400.)
        a, b = [step_energy.Sensors(c, step_energy.Settings()) for c in (case, replace(case, machine=different))]
        for tick in range(240):
            angle = .1*math.sin(tick*.047)
            state = (tick, tick-6, angle, .9*math.cos(tick*.047), .02*angle, .0003)
            feet = np.array([max(0., angle), max(0., -angle)])
            missed = state[1] >= 0 and state[1]%5 == 0 and (state[1]//5+1)%case.miss_every == 0
            self.assertEqual(a.command(case.machine, *state, feet),
                             b.command(different, *state, feet+1. if missed else feet))

    def test_step_scoring_requires_two_feet_and_distinguishes_turning_from_start_direction(self):
        t = (np.arange(6000)+1)*machine.SAMPLE
        track = np.zeros((len(t), len(machine.TRACE_COLUMNS)))
        track[:, 0] = t
        left = (np.arange(len(t))//50)%2 == 0
        track[:, 6], track[:, 7] = gait.WEIGHT*left, gait.WEIGHT*(~left)
        track[:, 4] = 20.*t
        track[:, 8:10] = (20.*t)[:, None]
        short = step_energy.score(track, 30.)
        self.assertTrue(short['continued'] and short['continued_small_initial'] and short['continued_small_body'])
        self.assertEqual(short['support']['80']['over_8mm_count'], [0, 0])
        track[:, 8:10] = (100.*t)[:, None]
        larger = step_energy.score(track, 30.)
        self.assertTrue(larger['continued'])
        self.assertFalse(larger['continued_small_initial'] or larger['continued_small_body'])
        self.assertEqual(larger['support']['80']['over_8mm_count'], larger['support']['80']['positive_step_count'])
        track[:, 8:10] = 0.
        self.assertFalse(step_energy.score(track, 30.)['continued'])
        track[:, 3] = math.pi/2.
        track[:, 4], track[:, 5] = 0., -20.*t
        track[:, 10:12] = (20.*t)[:, None]
        scores = step_energy.score(track, 30.)
        self.assertTrue(scores['continued_while_turning'])
        self.assertFalse(scores['continued'])
        self.assertTrue(scores['continued_small_body'])
        self.assertFalse(scores['continued_small_initial'])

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

        # At a right-angle heading the earlier support moves 3 mm to the right.
        # The right step's remaining 5 mm are the current separation of the soles.
        a[:, 0] += 1.
        a[20:40, 10] = 3.
        placements = machine.floor_placements(a, .020)
        np.testing.assert_allclose(placements[0][2:], [8., 5., 3.])
        result = machine.evaluate(a, 1.3)['step_components_mean_mm']
        np.testing.assert_allclose([result['right']['separation'], result['right']['old_sole_travel']], [5., 3.])

    def test_right_hinge_dry_friction_is_bounded_about_its_neutral_angle(self):
        self.assertAlmostEqual(machine.right_joint_resistance(.4*gait.RAD), .018)
        for sign in (-1., 1.):
            self.assertAlmostEqual(machine.right_joint_resistance((.4+sign*.75)*gait.RAD), .01375)
            self.assertAlmostEqual(machine.right_joint_resistance((.4+sign*2.)*gait.RAD), .001)

    def test_heel_relief_changes_only_the_right_rear_contact_and_keeps_leg_mass(self):
        if not gait.plant.SOURCE.is_file():
            self.skipTest('requires the supplied walker CAD')
        args = (*gait.plant.read_cad(gait.plant.SOURCE)[:2], .0005, 3, .20, .4, .00015, 1., 120., True, .006)
        flat = gait.plant.build(*args)
        relieved = gait.plant.build(*args, right_heel_relief_mm=.4)
        def positions(model, side):
            return model.geom_pos[model.geom_bodyid == model.body(side).id]
        np.testing.assert_allclose(positions(flat, 'left'), positions(relieved, 'left'))
        np.testing.assert_allclose(flat.body_mass, relieved.body_mass)
        for end, height_change in ((np.min, 0.), (np.max, .0004)):
            def edge(model):
                p = positions(model, 'right')
                return p[np.isclose(p[:, 1], end(p[:, 1])), 2]
            np.testing.assert_allclose(edge(relieved)-edge(flat), height_change, atol=1e-10)

    def test_foot_prediction_compensates_repeated_error_and_can_unwind(self):
        residual = load_replay.FootResidual()
        for _ in range(6):
            residual.observe(1, 15., .5)
        self.assertEqual(residual.predict(1, .5), 4.5)
        self.assertEqual(residual.predict(0, .5), .5)
        for _ in range(4):
            residual.observe(1, -.5, .5)
        self.assertAlmostEqual(residual.predict(1, .5), -.5, delta=.03)

    def test_small_residuals_stay_quiet_with_a_continuous_transition(self):
        residual = load_replay.FootResidual(gain=1.)
        for sign in (-1., 1.):
            for observed, expected in ((.19, 0.), (.2, 0.), (.3, .2), (.4, .4), (1., 1.)):
                residual.observe(0, sign*observed, 0.)
                self.assertAlmostEqual(residual.predict(0, 0.), sign*expected)

    def test_load_fraction_uses_closing_speed_and_requires_valid_gyro_history(self):
        share = gait.plant.support_share
        roll, feet, pitch = gait.RAD, (0., 0.), .4*gait.RAD
        self.assertAlmostEqual(share(roll, 0., 0., feet, pitch), .2810752688)
        self.assertGreater(share(roll, .3, .3, feet, pitch), share(roll, 0., 0., feet, pitch))
        self.assertEqual(share(roll, 10., 10., feet, pitch), 1.)
        self.assertEqual(share(roll, -10., -10., feet, pitch), 0.)
        for interval in (0., float('nan')):
            with self.assertRaises(ValueError):
                share(roll, 0., 0., feet, pitch, interval)

    def test_receiving_event_needs_a_new_rise_and_the_entire_dwell_interval(self):
        hit = load_replay.next_sustained_rise
        self.assertIsNone(hit([.7]*9, .6))
        self.assertIsNone(hit([.2, .7, .7, .7, .7], .6))
        self.assertEqual(hit([.2, .7, .3, .7, .7, .7, .7, .7], .6), 3)

    def test_forecast_leaves_the_imu_replay_state_and_joint_friction_intact(self):
        if not gait.plant.SOURCE.is_file():
            self.skipTest('requires the supplied walker CAD')
        model = load_replay.PassiveFeet(gait.plant.read_cad(gait.plant.SOURCE)[:2], 2.5)
        base = model.state.qpos.copy()
        friction = model.model.dof_frictionloss.copy()
        raw, _ = model.forecast(0, 2.5, -25., 0., 1.)
        only_zero, events = model.forecast(0, 2.5, -25., 0., 1., loads=False)
        self.assertAlmostEqual(raw, only_zero)
        self.assertFalse(events)
        np.testing.assert_array_equal(model.state.qpos, base)
        np.testing.assert_array_equal(model.model.dof_frictionloss, friction)

    def test_saved_walk_reconstructs_capture_and_delivery_without_ground_force_inputs(self):
        trace = np.full((15, len(machine.TRACE_COLUMNS)), np.nan)
        ticks = np.arange(len(trace))
        trace[:, 0] = (ticks+1)*machine.SAMPLE
        trace[:, 1:3] = 0.
        trace[:, 16] = ticks*gait.RAD
        trace[:, 17] = -trace[:, 16]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'walk.npz'
            np.savez(path, samples=trace)
            with patch.object(load_replay, 'replay_observations') as sample:
                load_replay.replay_trace(path, None, foot_delay_s=.055)
        name, _, capture, delivery, (left, right), imu, roll, pitch, rate, _ = sample.call_args.args
        self.assertEqual(name, 'walk')
        np.testing.assert_allclose(capture, [.025, .050])
        np.testing.assert_allclose(delivery-capture, .055)
        np.testing.assert_allclose(left, [4., 9.])
        np.testing.assert_allclose(right, -left)
        np.testing.assert_allclose(imu, ticks*machine.SAMPLE, atol=1e-12)
        self.assertTrue(np.isfinite([roll, pitch, rate]).all())

    def test_return_replay_uses_only_delivered_observations_of_the_same_event_and_side(self):
        def event(label, side, decision, available):
            return dict(label=label, side=side, decision_s=decision, available_s=available,
                        model_deg=0., measured_deg=2.)
        history = [event('zero', 1, 0., .95), event('zero', 1, .8, 1.2),
                   event('60', 1, .85, .99), event('zero', 0, 1., 1.2),
                   event('zero', 1, 1.1, 1.3)]
        score = load_replay.evaluate(history, .75, save_predictions=True)
        self.assertAlmostEqual(score['zero'][1]['mae_deg'], (2.+2.+.5)/3)
        self.assertEqual(score['60'][1]['mae_deg'], 2.)
        self.assertEqual(score['zero'][0]['mae_deg'], 2.)
        self.assertEqual(history[-1]['predicted_deg'], 1.5)
        self.assertEqual(history[1]['applied_bias_deg'], 0.)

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
