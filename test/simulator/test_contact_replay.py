import csv
import importlib.util
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'analysis/simulator'))
AVAILABLE = all(importlib.util.find_spec(name) for name in ('numpy', 'mujoco'))
if AVAILABLE:
    import mujoco as mj
    import numpy as np
    from contact_replay import (configure_contact, drive_and_heading, heading_distance,
                                november_contact_hypothesis, position_rate, replay)
    from foot_release_phase import CAMERA_FLAGS
    from fore_aft_trials import recorded_motion


@unittest.skipUnless(AVAILABLE, 'simulator dependencies required')
class ContactReplayTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which('g++') and all(importlib.util.find_spec(k) for k in ('cv2', 'matplotlib')),
                         'native compiler and simulator dependencies required')
    def test_short_recovery_hands_off_only_after_the_opposite_side_reverses(self):
        from wheel_return_room import release_work_policy
        include = Path(__file__).resolve().parents[2] / 'src/walking'
        program = r'''
#include "step_energy_policy.h"
#include <cassert>
using namespace step_energy;
int main() {
    for (int side : {-1,1}) {
        Policy policy;
        policy.reset(side);
        policy.setAlignedFeet(0.,0.);
        unsigned tick=0;
        auto step=[&](double roll,double rate,double rpm) {
            ++tick;
            Sensors s{tick,int(tick*5000),side*roll*kRad,side*rate*kRad,0.,side*rpm,0.,0.};
            return policy.step(s,whole_body::Motion{},tick*5000);
        };
        // The small launch is intentional. Test the reserve after the ramp.
        const int launch=int(std::lround((kHoldS+kRiseS)/kDt));
        for (int i=0;i<launch+75;++i) step(7.,0.,0.);
        const auto prep=step(7.,0.,0.);
        assert(prep.event & WheelReserve);
        assert(side*prep.output_ma==320.);
        assert(step(7.,0.,490.).event & WheelReserve);
        assert(step(7.,0.,510.).event & ReturnWork);
        assert(step(-1.,6.,100.).event & ReturnWork);
        assert(step(-2.,-6.,100.).event & ReturnWork);
        assert(!(step(-2.,6.,100.).event & (ReturnWork|WheelReserve)));
    }
}
'''
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            header = release_work_policy((include/'step_energy_policy.h').read_text(encoding='utf8'))
            (folder/'step_energy_policy.h').write_text(header,encoding='utf8')
            source = folder/'trial.cpp'
            source.write_text('#include <initializer_list>\n'+program,encoding='utf8')
            binary = folder/'trial.exe'
            subprocess.run(['g++','-std=c++11','-I',str(include),str(source),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)

    @unittest.skipUnless(shutil.which('g++') and all(importlib.util.find_spec(k) for k in ('cv2', 'matplotlib')),
                         'native compiler and simulator dependencies required')
    def test_predicted_surplus_preserves_recovery_current_when_return_slows(self):
        from wheel_return_room import response_policy
        include = Path(__file__).resolve().parents[2] / 'src/walking'
        header = (include/'step_energy_policy.h').read_text(encoding='utf8')
        program = r'''
#include "step_energy_policy.h"
#include <cstdio>
int main() {
    using namespace step_energy;
    Policy p;
    p.reset(1);
    p.setAlignedFeet(0.,0.);
    double angle=9.*kRad;
    const int launch=int(std::lround((kHoldS+kRiseS)/kDt));
    for (int tick=-launch; tick<=230; ++tick) {
        double speed=tick<200 ? 0. : std::fmin(48.,2.*(tick-200));
        if (tick==230) speed=5.;
        angle-=speed*kRad*kDt;
        const unsigned slot=unsigned(tick+launch);
        Sensors s{slot,int(slot*5000),angle,-speed*kRad,0.,500.,0.,0.};
        auto d=p.step(s,whole_body::Motion{},slot*5000);
        if (tick==215 || tick==223 || tick==225 || tick==230) std::printf("%.8f\n",d.output_ma);
    }
}
'''
        def outputs(folder, header_text):
            folder.mkdir()
            (folder/'step_energy_policy.h').write_text(header_text, encoding='utf8')
            (folder/'trial.cpp').write_text(program, encoding='utf8')
            binary = folder/'trial.exe'
            subprocess.run(['g++','-std=c++11','-I',str(include),str(folder/'trial.cpp'),'-o',str(binary)],check=True)
            return list(map(float,subprocess.check_output([str(binary)],text=True).split()))

        with TemporaryDirectory() as tmp:
            baseline = outputs(Path(tmp)/'base',header)
            candidate = outputs(Path(tmp)/'candidate',response_policy(header,'response_predict'))
        self.assertTrue(all(x < 0 for x in baseline))
        self.assertAlmostEqual(candidate[0],baseline[0])
        # At tick 223 the three-sample mean is 44 deg/s, still below the
        # surplus threshold. At 225 all three samples are 48 deg/s.
        self.assertAlmostEqual(candidate[1],baseline[1])
        self.assertAlmostEqual(candidate[2],.5*baseline[2],places=4)
        self.assertAlmostEqual(candidate[3],baseline[3])

    def test_quiet_support_counts_one_visit_and_uses_only_past_samples(self):
        from support_release_work import anchors
        t = np.arange(160)*.005
        angle = np.full(len(t),7.9)
        rate = np.zeros_like(t)
        rate[70:90] = -30.
        angle[70:90] -= np.arange(20)*.15
        angle[90:] -= 3.
        points = anchors(t,angle,rate,0.)
        self.assertEqual([kind for _,kind in points],['turn','dwell','turn','dwell'])
        for length in (10,50,80,100):
            self.assertEqual(anchors(t[:length],angle[:length],rate[:length],0.),
                             [(i,k) for i,k in points if i<length])

    @unittest.skipUnless(all(importlib.util.find_spec(k) for k in ('cv2', 'matplotlib')),
                         'video reconstruction dependencies required')
    def test_energy_shift_only_on_return_and_with_correct_polarity(self):
        from cycle_work_response import return_work
        self.assertEqual(return_work(.1,-1,3,.2),-.4)
        self.assertEqual(return_work(-.1,1,3,.2),.4)
        self.assertEqual(return_work(.1,-1,-1,.2),.2)
        self.assertEqual(return_work(.1,-1,3,.2,'add'),0.)
        self.assertEqual(return_work(-.1,1,3,.2,'trim'),0.)
        for roll, rate in [(.1,1),(-.1,-1),(0.,1),(.1,0.)]:
            self.assertEqual(return_work(roll,rate,3,.2),0.)

    def test_course_replay_places_the_energy_minimum_at_the_build_specific_centre(self):
        from math import radians
        from whole_body_energy import RockerWork
        for heading in (-100., 0., 100.):
            for uncapped in (False, True):
                rows = []
                policy = RockerWork(1, rows.append, uncapped_course=uncapped)
                policy.command(0, 0, 0., 0., 0., 0., (0., 0.), motion=None, decision_us=0)
                policy.heading = [radians(heading - 3.), radians(heading + 3.)]
                offset = .14 * heading if uncapped else max(-4., min(4., .14 * heading))
                policy.command(200, 200, radians(-3. + offset), 0., radians(heading), 0.,
                               (0., 0.), motion=None, decision_us=1000000)
                self.assertAlmostEqual(rows[-1]['energy_mj'], 0.)

    def test_return_trim_can_reduce_a_saturated_request_without_raising_the_limit(self):
        from whole_body_energy import RockerWork
        def command(usable, shift):
            policy = RockerWork(1, lambda row: None)
            policy.set_aligned_feet(0.,0.)
            for tick in (0,800):
                result = policy.command(tick,tick,.02,.35,0.,0.,(0.,0.),motion=None,
                                        decision_us=tick*5000,extra_work_mj=shift if tick else 0.,
                                        from_usable=usable)
            return result
        base = command(False,0.)
        self.assertEqual(command(False,-.4),base)
        self.assertEqual(command(True,.4),base)
        self.assertLess(command(True,-.4),base)

    @unittest.skipUnless(all(importlib.util.find_spec(k) for k in ('cv2', 'matplotlib')),
                         'video reconstruction dependencies required')
    def test_roll_peak_split_respects_side_and_sample_coverage(self):
        from roll_peak_turn import confirmed_positive_peak, split_at_peak
        t = np.arange(6)*.05
        roll = np.deg2rad([0., 3., 4., 2., 1., 0.])
        self.assertEqual(split_at_peak(t, roll, 0., .25, 1), (0., .10, .25))
        self.assertEqual(split_at_peak(t, -roll, 0., .25, -1), (0., .10, .25))
        self.assertIsNone(split_at_peak(t, -roll, 0., .25, 1))
        self.assertIsNone(split_at_peak(t[[0,1,4,5]], roll[[0,1,4,5]], 0., .25, 1))
        # A larger, later peak cannot change a decision already made.
        self.assertIsNone(confirmed_positive_peak(t, roll, 0., .10))
        roll[-1] = np.deg2rad(6.)
        self.assertEqual(confirmed_positive_peak(t,roll,0.,.25), (t[2],t[3]))

    @unittest.skipUnless(all(importlib.util.find_spec(k) for k in ('cv2', 'matplotlib')),
                         'video reconstruction dependencies required')
    def test_cycle_work_prediction_excludes_held_out_run_and_breaks_at_gaps(self):
        from cycle_work_response import response_pairs, validate_field, turn_persistence
        def row(t, work, yaw):
            return dict(start=t, end=t+1, work_difference=work, yaw=yaw)
        train = [row(0,0,2), row(1,1,3), row(2,2,5)]
        test = [row(0,0,-2), row(1,2,-3), row(2,25,-4), row(4,1,70)]
        self.assertEqual(response_pairs(test,'yaw'), [(2,-1)])
        result = validate_field(dict(train=train,test=test),'yaw')['test']
        self.assertEqual((result['n'],result['slope'],result['baseline_mae'],result['work_mae']),
                         (1,2.,1.,5.))
        self.assertEqual(turn_persistence(test,2.)['left'],dict(total=2,same=2))

    @unittest.skipUnless(all(importlib.util.find_spec(k) for k in ('cv2', 'matplotlib')),
                         'video reconstruction dependencies required')
    def test_handoff_requires_old_and_new_dwell_and_does_not_bridge_a_camera_gap(self):
        from return_contact_study import handoff
        t = np.array([0., .04, .06, .08, .25, .28, .30])
        score = np.array([-1., -1., 0., 1., 1., 1., 1.])
        self.assertEqual(handoff(t, score, 0., .30, .3), .25)
        self.assertIsNone(handoff(t, score, 0., .28, .3))
        self.assertIsNone(handoff(t, score, .06, .30, .3))

    @unittest.skipUnless(all(importlib.util.find_spec(k) for k in ('cv2', 'matplotlib')),
                         'video reconstruction dependencies required')
    def test_rolling_prediction_rotates_about_the_same_material_point(self):
        from return_contact_study import rolling_midpoint
        heading = np.array([0., np.pi/2])
        rotations = {'right': np.array([np.eye(3), np.eye(3)])}
        points = {'right': np.array([[2., -5., 0.], [2., 5., 0.]])}
        clouds = {'right': np.array([[1., 1.], [0., 0.]])}
        # Use two identical markers to form the defined midpoint.
        rotations['left'] = rotations['right']
        points['left'] = points['right']
        clouds['left'] = clouds['right']+1.
        tracks, _ = rolling_midpoint(heading, rotations, clouds, {k:p[1] for k,p in points.items()}, points)
        np.testing.assert_allclose(tracks['rear'], 0., atol=1e-10)
        np.testing.assert_allclose(tracks['lowest'], 0., atol=1e-10)
        self.assertGreater(np.linalg.norm(tracks['front'][1]), 1.)

    @unittest.skipUnless(all(importlib.util.find_spec(k) for k in ('cv2', 'matplotlib')),
                         'video reconstruction dependencies required')
    def test_relative_travel_cancels_common_translation_in_peak_heading_frame(self):
        from return_contact_study import footprint
        t = np.array([0., .5, 1.])
        # At the roll peak, grid +X is body-forward, grid -Y is body-left.
        heading = np.array([0., np.pi/2, 0.])
        right = np.array([[0., 0.], [2., 4.], [7., 5.]])
        left = right + np.array([[0., 1.], [0., 1.], [2., 0.]])
        result = footprint(t, dict(right=right, left=left), heading, .5, 1.)
        self.assertAlmostEqual(result['relative']['forward_mm'], 2.)
        self.assertAlmostEqual(result['relative']['left_mm'], 1.)
        self.assertAlmostEqual(result['midpoint']['forward_mm'], 6.)
        self.assertAlmostEqual(result['midpoint']['left_mm'], -.5)

    def test_body_constraints_leave_current_playback_identical_without_foot_data(self):
        fields = ('state_id','t_test_ms','pitch_mekf_abs_deg','roll_mekf_abs_deg','physical_roll_rate_dps',
                  'roller_applied_current_mA','roller_battery_mV','gyro_heading_deg')
        with TemporaryDirectory() as folder, patch('contact_replay.sim.run') as run:
            decoded = Path(folder)
            with (decoded/'timeseries.csv').open('w', newline='') as out:
                w = csv.writer(out)
                w.writerow(fields)
                w.writerows([[3,0,0,0,2,150,7600,0],[3,20,1,0,2,400,7600,0]])
            for mode, roll, pitch in [('none',False,False),('roll',True,False),('roll-pitch',True,True)]:
                with self.subTest(mode=mode):
                    replay(decoded, .020, None, measured_body=mode)
                    refs = run.call_args.kwargs
                    self.assertEqual(callable(refs['observed_roll']), roll)
                    self.assertEqual(callable(refs['observed_pitch']), pitch)
                    self.assertEqual(refs['controller'].command(None, 2), 150)
                    self.assertEqual(refs['controller'].command(None, 4), 400)

    def test_sensor_replay_uses_prestart_pose_and_frame_time_across_clock_wrap(self):
        epoch = 2**32-1000
        with TemporaryDirectory() as folder:
            path = Path(folder)
            (path/'metadata.json').write_text(json.dumps({'step_energy_audit': {
                'epoch_boot_us':epoch, 'initial_left_rad':.1, 'initial_right_rad':-.2}}))
            with (path/'timeseries.csv').open('w', newline='') as out:
                w = csv.writer(out)
                w.writerow(['state_id','body_rate_sample_time_us','pitch_mekf_abs_deg',
                            'roll_mekf_abs_deg','physical_roll_rate_dps'])
                w.writerows([[6,epoch-5000,1,6,12], [3,1000,2,8,14], [3,1000,20,80,140]])
            with (path/'foot_angles.csv').open('w', newline='') as out:
                w = csv.writer(out)
                w.writerow(['state_id','frame_us','left_deg','right_deg',*CAMERA_FLAGS])
                w.writerow([3,2000,10,-5,*([True]*len(CAMERA_FLAGS))])
                w.writerow([3,7000,99,99,False,*([True]*(len(CAMERA_FLAGS)-1))])
            t, roll, pitch, rate, ft, feet = recorded_motion(path, sensor_time=True)
        np.testing.assert_allclose(t, [-.005,.002])
        np.testing.assert_allclose(np.rad2deg([roll,pitch,rate]), [[1,2],[0,-2],[12,14]])
        np.testing.assert_allclose(ft, [.003])
        np.testing.assert_allclose(feet, np.deg2rad([[10,-5]])-[.1,-.2])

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
