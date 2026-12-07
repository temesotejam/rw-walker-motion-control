import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch


has_physics = all(importlib.util.find_spec(lib) is not None for lib in ('mujoco', 'numpy'))
if has_physics:
    import numpy as np

    sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'analysis/simulator'))
    import walk_run_diagnostics as diag


@unittest.skipUnless(has_physics, 'install optional simulator dependencies')
class WalkRunDiagnosticsTests(unittest.TestCase):
    def test_sensor_gap_and_exact_frame(self):
        t = np.array([.01,.02,.20])
        result = diag.interpolate(t, np.vstack([1.,2.,3.]), np.array([0.,.015,.11,.20,.21]),.025)
        np.testing.assert_allclose(result[:,0], [np.nan,1.5,np.nan,3.,np.nan],equal_nan=True)

    def test_snapshots_bound_an_unobserved_command_and_allow_uint32_rollover(self):
        raw = {'command':(np.array([0., .1,.2]), np.array([[20.,2**32-1,.08],[0.,0,.15],[40.,2,.24]]))}
        result = diag.commands(raw, np.array([-.05,.06,.099,.1,.14,.18,.2]))
        np.testing.assert_allclose(result, [np.nan,20.,20.,0.,0.,np.nan,40.],equal_nan=True)

    def test_encoder_body_relative_rate_and_reaction_work_have_consistent_signs(self):
        grid = np.arange(41)*diag.DT
        torque, passive = .009,.22
        inertia = diag.plant.gait.WHEEL_INERTIA
        acceleration = passive+1000.*diag.plant.WITH_FEET[0]*torque
        rate = acceleration*grid/diag.RAD
        rpm = (torque/inertia+acceleration)*grid/diag.RPM
        with patch.object(diag.plant.WheelHistory,'step',return_value=torque), \
                patch.object(diag.plant,'roll_acceleration',return_value=passive):
            rows = diag.balance_windows(grid,np.ones(len(grid)),rpm,np.full(len(grid),7.4),
                                        grid*0.,rate,np.zeros((len(grid),2)))
        self.assertEqual(len(rows),2)
        for row in rows:
            self.assertAlmostEqual(row['encoder_residual_rpm'],0.)
            self.assertAlmostEqual(row['roll_residual_dps'],0.)
            expected = 1000.*torque*.5*acceleration*(row['end_s']**2-row['start_s']**2)
            self.assertAlmostEqual(row['wheel_work_estimate_mj'],expected,places=4)

    def test_missing_channels_do_not_turn_into_zero_motion_or_an_observed_drive(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            (folder/'header.json').write_text(json.dumps(dict(run_start_us=1000000,run_id=1,format_version=56)))
            (folder/'metadata.json').write_text('{}')
            (folder/'timeseries.csv').write_text('state_id,t_test_ms,log_time_s\n3,0,5\n3,110,5.110\n')
            result = diag.diagnose(folder,folder/'missing.glb','fixture')
        self.assertIsNone(result['periods']['all']['roll_right_above_4deg_s'])
        self.assertIsNone(result['periods']['all']['mean_abs_applied_ma'])
        self.assertEqual(result['periods']['all']['windows_with_unresolved_command'],1)
        self.assertEqual(result['floor_observation']['status'],'unobserved')
        self.assertEqual(result['controller_observation']['recorded_decisions'],'unavailable')


if __name__=='__main__':
    unittest.main()
