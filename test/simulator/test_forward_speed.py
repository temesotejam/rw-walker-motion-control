"""Regression tests for onboard hip speed and the simulated fore/aft degree of freedom."""
from dataclasses import replace
import importlib.util
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch


sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'analysis/simulator'))
AVAILABLE = all(importlib.util.find_spec(k) for k in ('mujoco', 'numpy'))
if AVAILABLE:
    from forward_speed import ForwardSpeed, Pose, forward_increment
    import numpy as np
    import pitch_machine_run as sim
    from whole_body_energy import EventEnergy, Settings


@unittest.skipUnless(AVAILABLE, 'simulator dependencies required')
class SpeedTests(unittest.TestCase):
    def setUp(self):
        self.pose = Pose(0., 0., 0., 0., 0., 0., 0.)

    @unittest.skipUnless(shutil.which('g++'),'C++11 compiler required')
    def test_exact_onboard_observer_with_camera_delay_and_missing_exposures(self):
        harness = r'''#include "walking/whole_body_motion.h"
#include <iostream>
#include <iomanip>
int main(){
    whole_body::Observer observer;
    observer.reset(.03f,.09f,-.02f);
    int now,capture; float roll,rate,yaw,pitch,left,right;
    std::cout<<std::setprecision(12);
    while(std::cin>>now>>capture>>roll>>rate>>yaw>>pitch>>left>>right){
        observer.attitude(now,roll,rate,yaw,pitch);
        observer.feet(capture,left,right);
        const auto m=observer.motion(now);
        std::cout<<m.hip_mm_s<<" "<<m.pitch_ahead_rad<<"\n";
    }
}'''
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source, program = root/'observer.cpp', root/'observer.exe'
            source.write_text(harness,encoding='utf8')
            subprocess.run(['g++','-std=c++11','-O2','-I'+str(Path(__file__).resolve().parents[2]/'src'),
                            str(source),'-o',str(program)],check=True)
            reference, inputs, expected, history = ForwardSpeed(), [], [], {}
            pitch_rate=previous=0.
            capture=-1
            left=.09
            right=-.02
            for tick in range(1000):
                us=tick*5000
                t=us*1e-6
                roll=.10*math.sin(6*t)
                rate=.6*math.cos(6*t)
                pitch=.04*math.sin(2*t)
                yaw=math.remainder(.75*t+2.98,2*math.pi)
                history[us]=(roll,rate,pitch,yaw)
                fresh=tick%5==0 and tick>=10 and (tick<260 or tick>300)
                if fresh:
                    capture=us-25127
                    old=capture*1e-6
                    left=.09+.08*max(0.,math.sin(6*old))
                    right=-.02+.07*max(0.,-math.sin(6*old))
                    a,r,p,y=history[5000*(capture//5000)]
                    reference.observe(Pose(old,a,p,y,left-.09,right+.02,r))
                inputs.append(f'{us} {capture} {roll:.12g} {rate:.12g} {yaw:.12g} {pitch+.03:.12g} {left:.12g} {right:.12g}')
                pitch_rate+=(pitch-previous-.005*pitch_rate)/.065
                previous=pitch
                speed=reference.speed(t)
                expected.append([math.nan if speed is None else speed,pitch+.1*pitch_rate])
            result=subprocess.run([str(program)],input='\n'.join(inputs),text=True,check=True,capture_output=True)
        values=np.fromstring(result.stdout,sep=' ').reshape(-1,2)
        np.testing.assert_allclose(values,expected,rtol=2.e-5,atol=2.e-4,equal_nan=True)

    def test_stationary_and_joint_rotation_about_a_stationary_sole(self):
        same = replace(self.pose, time=.020)
        self.assertEqual(forward_increment(self.pose, same)[:3], (0., 0., 0.))
        together = replace(same, pitch=.08, left=.08, right=.08)
        self.assertEqual(forward_increment(self.pose, together)[:3], (0., 0., 0.))
        advancing = replace(same, pitch=.010)
        self.assertGreater(forward_increment(self.pose, advancing)[0], 0.)
        swinging = replace(same, left=.010, right=.010)
        self.assertLess(forward_increment(self.pose, swinging)[0], 0.)

    def test_changing_edge_does_not_add_a_sole_length(self):
        before = replace(self.pose, pitch=-.0001)
        after = replace(self.pose, time=.020, pitch=.0001)
        self.assertLess(abs(forward_increment(before, after)[0]), .02)

    def test_heading_wrap_and_opposite_supports(self):
        before = replace(self.pose, yaw_left=math.pi-.01)
        after = replace(self.pose, time=.02, yaw_left=-math.pi+.01)
        left, right = forward_increment(before, after)[1:3]
        self.assertGreater(left, 0.)
        self.assertLess(right, 0.)
        self.assertLess(max(abs(left), abs(right)), 1.)

    def test_speed_needs_coverage_freshness_and_monotonic_exposure_times(self):
        obs = ForwardSpeed()
        for tick in range(31):
            obs.observe(replace(self.pose, time=.02*tick))
        self.assertEqual(obs.speed(.63), 0.)
        self.assertIsNone(obs.observe(replace(self.pose, time=.58, left=.2)))
        self.assertEqual(obs.speed(.63), 0.)
        self.assertIsNone(obs.speed(.59))
        self.assertIsNone(obs.speed(.72))
        self.assertIsNone(obs.observe(replace(self.pose, time=.70)))
        self.assertIsNone(obs.speed(.71, .20))
        for tick in range(1, 12):
            obs.observe(replace(self.pose, time=.70+.02*tick))
        self.assertEqual(obs.speed(.93, .20), 0.)
        self.assertIsNone(obs.speed(.93))
        obs.observe(replace(self.pose, time=.95, pitch=math.nan))
        self.assertIsNone(obs.speed(.95, .20))

    def test_partial_coverage_retains_observed_time_without_integrating_the_gap(self):
        tolerant = ForwardSpeed(minimum_coverage=.75)
        strict = ForwardSpeed()

        def steady_motion(before, after):
            elapsed = after.time-before.time
            return (20.*elapsed,) if elapsed <= .075 else None

        with patch('forward_speed.forward_increment', side_effect=steady_motion):
            for t in (0., .05, .10, .15, .20, .25, .40):
                for observer in (tolerant, strict):
                    observer.observe(replace(self.pose,time=t))
            self.assertIsNone(tolerant.speed(.40, width=.30))
            for t in (.45, .50, .55, .60):
                for observer in (tolerant, strict):
                    observer.observe(replace(self.pose,time=t))
        self.assertAlmostEqual(tolerant.speed(.60), 20.)
        self.assertIsNone(strict.speed(.60))
        self.assertIsNone(tolerant.speed(.72))

    def test_mujoco_can_tip_without_imposing_a_forward_leg_stop(self):
        source = sim.gait.plant.SOURCE
        if not source.is_file():
            self.skipTest('local walker CAD unavailable')
        geometry = sim.gait.plant.read_cad(source)[:2]
        args = (*geometry, .0005, 7, .20, .4, .00015, 1., 120., True, .006)
        fixed = sim.gait.plant.build(*args)
        free = sim.gait.plant.build(*args, free_pitch=True, rear_clearance_deg=.8)
        self.assertEqual(free.nv, fixed.nv+1)
        self.assertFalse(bool(free.joint('body_pitch').limited[0]))
        for side in ('left', 'right'):
            joint = free.joint(side+'_foot')
            self.assertAlmostEqual(joint.range[0], math.radians(-.8))
            self.assertGreater(joint.range[1], math.tau)

    def test_work_controller_needs_an_available_camera_sample_and_returns_on_reversal(self):
        controller = EventEnergy(Settings(), 1)
        feet = np.array([0., 0.])
        self.assertEqual(controller.command(0, -1, 0., 0., 0., 0., feet), 0.)
        self.assertEqual(controller.command(1, 3, 0., 0., 0., 0., feet), 0.)
        controller.observe_attitude(0, 0., 0., 0., 0.)
        self.assertAlmostEqual(controller.command(0, 0, 0., 0., 0., 0., feet), 580.)
        for tick in range(40):
            roll = min(tick*.002, .048)
            rate = .25 if tick < 28 else -.10
            controller.observe_attitude(tick, roll, rate, 0., 0.)
            capture = tick-(tick%5)
            current = controller.command(tick, capture, roll, rate, 0., 0., feet)
            self.assertLessEqual(abs(current), 800.)
        self.assertEqual(controller.side, -1)
        self.assertGreater(controller.loss_mj[0], 0.)
        self.assertEqual(controller.command(100, 30, .03, -.2, 0., 0., feet), 0.)

    def test_initial_work_opens_on_body_and_leg_motion_and_allows_braking(self):
        policy = EventEnergy(Settings(), 1)
        feet = np.zeros(2)
        self.assertEqual(policy.starting_current(800., 0., 0., 0., feet), 580.)
        self.assertEqual(policy.starting_current(800., .2, .065, .2, feet), 580.)
        self.assertEqual(policy.starting_current(-750., .21, .065, .2, feet), -750.)
        feet[0] = .03
        self.assertEqual(policy.starting_current(800., .22, .065, .2, feet), 715.)
        self.assertEqual(policy.starting_current(800., .23, .065, .2, feet), 800.)


if __name__ == '__main__':
    unittest.main()
