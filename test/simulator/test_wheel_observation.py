import importlib.util
import math
from dataclasses import replace
from pathlib import Path
import sys
import unittest


if all(importlib.util.find_spec(m) is not None for m in ('numpy', 'mujoco')):
    import numpy as np
    sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'analysis/simulator'))
    import pitch_machine_run as sim
    import walk_run_diagnostics as diagnostics
else:
    sim = None


@unittest.skipIf(sim is None, 'requires the stride physics environment')
class WheelObservationTests(unittest.TestCase):
    def test_position_window_has_correct_units_sign_and_read_latency(self):
        from wheel_return_room import ShaftPositionSpeed
        for sign in (-1.,1.):
            sensor = ShaftPositionSpeed()
            samples = [sensor.sample(t,sign*(200. if t<8 else 400.)) for t in range(15)]
            self.assertAlmostEqual(samples[5],sign*200.)
            self.assertAlmostEqual(samples[8],sign*200.)
            self.assertAlmostEqual(samples[9],sign*225.)
            self.assertAlmostEqual(samples[-1],sign*400.)

    def test_filter_step_and_register_publication(self):
        register = sim.FieldWheelRegister()
        self.assertEqual(register.sample(0, 0.), 0.)
        width = round(.08/sim.SAMPLE)
        step = [register.sample(i, 600.) for i in range(1, width+1)]
        self.assertEqual(step[0], 0.)
        for tick in range(3, width, 2):
            self.assertEqual(step[tick-1], step[tick-2])
        # The first interval in the simulation goes from 0 to 600 rpm;
        # all subsequent intervals have a constant input of 600.
        first = 300.*(1.-math.exp(-sim.SAMPLE/.08))
        expected = 600.+(first-600.)*math.exp(-(width-1)*sim.SAMPLE/.08)
        self.assertAlmostEqual(step[-1], expected, places=9)

    def test_drive_gains_and_physical_coast(self):
        torque = lambda u,w: sim.field_wheel_torque(u, w, 7.92)
        self.assertEqual(torque(0., 0.), 0.)
        self.assertLess(torque(0., 900.), 0.)
        self.assertAlmostEqual(torque(0., -900.), -torque(0., 900.))
        self.assertGreater(torque(800., 550.), 0.)
        self.assertLess(torque(800., 2000.), 0.)
        self.assertGreater(torque(400., 0.), torque(800., 0.)-torque(400., 0.))
        self.assertAlmostEqual(torque(800., -400.), -torque(-800., 400.))
        self.assertEqual(sim.Machine().wheel_model, 'legacy')

    def test_run_supplies_filtered_driver_sign_to_controller(self):
        cad = sim.gait.plant.SOURCE
        if not cad.is_file():
            self.skipTest('original research CAD not installed')
        class FixedCurrent:
            def __init__(self):
                self.observed = []
            def command(self, machine, tick, capture, angle, rate, yaw, momentum, feet):
                self.observed.append((rate-momentum/sim.gait.WHEEL_INERTIA)/sim.gait.RPM_TO_RAD_S)
                return 800.
        probe = FixedCurrent()
        base = sim.Machine(max_command_ma=800., max_rpm=550., voltage=7.92)
        trace = sim.run(replace(base,wheel_model=sim.FIELD_WHEEL_MODEL),sim.SELECTED,.2,cad,controller=probe)
        true_rpm = -trace[:,sim.TRACE_COLUMNS.index('wheel_model_rpm')]
        register = sim.FieldWheelRegister()
        expect = [register.sample(i,rpm) for i,rpm in enumerate(true_rpm)]
        np.testing.assert_allclose(probe.observed, expect, atol=1e-9)
        self.assertGreater(true_rpm.max(), 750.)
        self.assertLess(probe.observed[-1],true_rpm[-1])

    def test_diagnostic_preserves_position_holes_and_separates_drive(self):
        t = np.arange(301)*.005
        present = (t<.65)|(t>.80)
        raw = dict(position=(t[present],(600.*t[present])[:,None]),
                   encoder=(t[::2],np.full((len(t[::2]),1),100.)),
                   shaft_body_rate=(t,np.zeros((len(t),1))))
        u = np.zeros(len(t));u[52] = np.nan
        report = diagnostics.wheel_field_diagnostics(raw,t,u,np.full(len(t),7.92),{},'test')
        w = report['windows_100ms']
        self.assertIsNone(w[6]['drive_residual_rpm'])
        self.assertIsNone(w[2]['drive_residual_rpm'])
        self.assertNotIn('command_zero',w[2]['groups'])
        self.assertIsNone(w[9]['register_residual']['mae_rpm'])
        self.assertGreater(w[9]['drive_residual_rpm'],0.)
        self.assertAlmostEqual(w[13]['register_residual']['mae_rpm'],0.,places=6)
        self.assertLess(report['matched_register_reads'], len(t[::2])//2)
        self.assertEqual(report['summary']['shaft_still']['register_residual']['count'],0)

    def test_diagnostic_without_position_reports_unavailable(self):
        t=np.array([0.,.005])
        obs=dict(position=(np.array([]),np.empty((0,1))),encoder=(t,np.zeros((2,1))))
        r=diagnostics.wheel_field_diagnostics(obs,t,np.zeros(2),np.full(2,7.92),{},'test')
        self.assertEqual(r['status'],'unavailable')
        self.assertEqual(r['windows_100ms'],[])
