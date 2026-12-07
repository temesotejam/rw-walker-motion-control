"""Feed identical onboard observations to the Python controller and the firmware header."""
import importlib.util
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


if all(importlib.util.find_spec(m) is not None for m in ('numpy', 'mujoco')):
    import numpy as np
    sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'analysis/simulator'))
    import robust_step_energy as pc
else:
    pc = None


HARNESS = r'''#include "walking/step_energy_policy.h"
#include <iomanip>
#include <iostream>
#include <limits>
int main() {
    step_energy::Policy policy;
    std::cout << std::setprecision(17);
    char action;
    while (std::cin >> action) {
        if (action == 'R') { int sign; std::cin >> sign; policy.reset(sign); continue; }
        if (action == 'A') { double l, r; std::cin >> l >> r; policy.setAlignedFeet(l,r); continue; }
        step_energy::Sensors s{};
        if (!(std::cin >> s.tick >> s.capture_us >> s.angle_rad >> s.rate_rad_s
                      >> s.yaw_right_rad >> s.encoder_rpm >> s.left_rad >> s.right_rad)) return 2;
        if (action == 'N') s.angle_rad = std::numeric_limits<double>::infinity();
        auto d = policy.step(s);
        std::cout << d.valid << ' ' << int(d.swing_side) << ' ' << int(d.input_side) << ' '
          << d.torque_limited << ' ' << d.rpm_limited << ' ' << d.phase_rad << ' ' << d.phase_rate_rad_s << ' '
          << d.step_mm << ' ' << d.target_mj << ' ' << d.energy_mj << ' ' << d.loss_mj << ' ' << d.correction_mj << ' '
          << d.foot_mj << ' ' << d.yaw_mj << ' ' << d.work_mj << ' ' << d.raw_ma << ' ' << d.requested_ma << ' '
          << d.rpm_room << ' ' << d.output_ma << '\n';
    }
}
'''


def compile_harness(directory):
    source = Path(directory, 'step_probe.cpp')
    source.write_text(HARNESS, encoding='utf8')
    binary = Path(directory, 'step_probe.exe')
    headers = Path(__file__).resolve().parents[2] / 'src'
    subprocess.run(['g++','-std=c++11','-O2','-Wall','-Wextra','-Werror','-pedantic',
                    '-I',str(headers),str(source),'-o',str(binary)],check=True,capture_output=True)
    return binary


def probe(binary, commands):
    readout = subprocess.run([str(binary)], input='\n'.join(commands)+'\n',text=True,check=True,capture_output=True)
    return np.fromstring(readout.stdout,sep=' ').reshape(-1,19)


def same_inputs(binary, sessions, aligned=None):
    commands, expected = [], []
    for sign, rows in sessions:
        commands.append(f'R {sign}')
        if aligned is not None:
            commands.append('A '+' '.join(format(n,'.17g') for n in aligned))
        for row in rows:
            capture = -1 if row[1]<0 else round(row[1]*5000)
            commands.append(f'S {row[0]} {capture} '+' '.join(format(n,'.17g') for n in row[6:12]))
            expected.append((True,*row[2:6],*row[12:]))
    actual = probe(binary,commands)
    expected = np.array(expected,dtype=float)
    np.testing.assert_array_equal(actual[:,:5],expected[:,:5])
    np.testing.assert_allclose(actual[:,5:],expected[:,5:],rtol=2e-10,atol=1e-8)
    return np.max(abs(actual-expected),axis=0)


@unittest.skipUnless(pc is not None and shutil.which('g++'), 'needs simulator dependencies and C++11 compiler')
class StepEnergyFirmwareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.files = tempfile.TemporaryDirectory()
        cls.binary = compile_harness(cls.files.name)

    @classmethod
    def tearDownClass(cls):
        cls.files.cleanup()

    def test_both_starts_with_held_camera_energy_correction_and_speed_limits(self):
        sessions = []
        for case in pc.cases(542315,2):
            rows = []
            sensors = pc.Sensors(case,pc.TRANSFER_V2,rows.append)
            for tick in range(6000):
                t = tick*pc.DT
                half = .42
                phase = t*math.pi/half
                # Two weak-amplitude intervals also exercise both signs of the energy residual.
                amplitude = 2.1 if 3.<t<11. or 17.<t<19. else (12. if t>23. else 7.4)
                roll = amplitude*pc.RAD*math.sin(phase)
                rate = amplitude*pc.RAD*math.pi/half*math.cos(phase)
                yaw = 72.*pc.RAD*math.sin(.7*t)
                rpm = 670.*math.sin(phase+.5)
                momentum = pc.sim.gait.WHEEL_INERTIA*(rate-rpm*pc.sim.gait.RPM_TO_RAD_S)
                capture = tick-round(case.machine.foot_delay/pc.DT)
                foot_phase = max(0,capture)*pc.DT*math.pi/half
                feet = pc.RAD*np.array([1.8+9.*max(0.,math.sin(foot_phase)),-2.+4.*max(0.,-math.sin(foot_phase))])
                sensors.command(case.machine,tick,capture,roll,rate,yaw,momentum,feet)
            decisions = np.array(rows)
            self.assertEqual(set(decisions[:,2]),{-1.,0.,1.})
            self.assertEqual(set(decisions[:,3]),{-1.,1.})
            self.assertTrue(np.any(decisions[:,4]) and np.any(decisions[:,5]))
            self.assertLess(decisions[:,18].min(), -2.9)
            self.assertGreater(decisions[:,18].max(), 2.9)
            self.assertGreaterEqual(np.max(abs(decisions[:,-1])), 799.999)
            sessions.append((case.machine.sign,rows))
        same_inputs(self.binary,sessions)

    def test_subtick_frame_timestamps_and_hysteresis_at_signed_angles(self):
        angles = [0.,1.49,0.,-1.49,0.,1.5,2.51,2.5,0.,-1.5,-2.51,-2.5,0.]
        speeds = [455.,550.,550.01,-455.,-550.,-550.01]
        rows = []
        policy = pc.StepEnergy(pc.TRANSFER_V2,-1,rows.append)
        feet = np.array([.02,.01]); capture = -1
        for tick in range(600):
            if tick>=7 and tick%11==0:
                capture = (5000*tick-28641)/5000.
                feet = np.array([.04*math.sin(tick*.13), .08*math.cos(tick*.17)])
            policy.command(tick,capture,angles[tick%len(angles)]*pc.RAD,0.,35.*pc.RAD,
                           speeds[tick%len(speeds)],feet)
        same_inputs(self.binary,[(-1,rows)])

    def test_missing_ticks_coast_phase_and_invalid_input_is_not_committed(self):
        samples = ['R 1','A 0.1 -0.2','S 4 -1 0 0 0 0 0.12 -0.17',
                   'S 4 -1 0 0 0 0 0.12 -0.17','N 5 -1 0 0 0 0 0.12 -0.17',
                   'S 3 -1 0 0 0 0 0.12 -0.17','S 13 51002 0 0 0 0 0.12 -0.17']
        values = probe(self.binary,samples)
        np.testing.assert_array_equal(values[:,0],[1,0,0,0,1])
        np.testing.assert_array_equal(values[1:4,-1],[0,0,0])
        self.assertAlmostEqual(values[0,5],4.*pc.DT*math.pi/pc.TRANSFER_V2.start_half_s)
        self.assertAlmostEqual(values[-1,5],values[0,5]+9.*pc.DT*values[0,6])
        measured = probe(self.binary,[samples[0],samples[1],samples[2],samples[-1]])
        np.testing.assert_array_equal(measured,values[[0,-1]])

    def test_aligned_feet_and_irregular_clock_match_python_throughout_both_sides(self):
        aligned = np.array([.13,-.07])
        rows, unaligned = [], []
        measured = pc.StepEnergy(pc.TRANSFER_V2,-1,rows.append)
        measured.set_aligned_feet(*aligned)
        other = pc.StepEnergy(pc.TRANSFER_V2,-1,unaligned.append)
        last_frame = -1
        feet = aligned+np.array([.025,-.017])
        for tick in range(4,1305):
            if tick%13 in (0,1) or 922<=tick<944:
                continue
            phase = tick*pc.DT*math.pi/.37
            if tick%5==2:
                last_frame = max(-1.,tick-6.73)
                feet = aligned+np.array([.025+.08*max(0.,math.sin(phase)),-.017+.075*max(0.,-math.sin(phase))])
            state = (tick,last_frame,.12*math.sin(phase),1.02*math.cos(phase),.66*math.sin(tick*.005),
                     560.*math.sin(phase+.12), feet)
            measured.command(*state)
            other.command(*state)
        explicit = np.array(rows)
        self.assertGreater(np.max(abs(explicit[:,14]-np.array(unaligned)[:,14])),.3)
        same_inputs(self.binary,[(-1,rows)],aligned)

    def test_cadence_requires_two_fresh_forward_swings_and_two_body_returns(self):
        sessions = []
        for sign in (1,-1):
            for mode in ('both','left_only','fixed_offset','isolated_outliers','stale'):
                rows = []
                policy = pc.StepEnergy(pc.TRANSFER_V2,sign,rows.append)
                policy.set_aligned_feet(0.,0.)
                progress = []
                feet = np.zeros(2)
                capture = -1
                for tick in range(601):
                    phase = .5*math.pi+sign*math.pi/2. + 2.*math.pi*(tick+.1)*pc.DT
                    angle = .12*math.sin(phase)
                    rate = .12*2.*math.pi*math.cos(phase)
                    if tick%5==0:
                        # Forward movement of each swing leg begins after its roll crossing.
                        foot = 0 if angle>0. else 1
                        feet = np.zeros(2)
                        feet[foot] = .15*abs(math.sin(phase))
                        if mode=='left_only':
                            feet[1] = 0.
                        elif mode=='fixed_offset':
                            feet[:] = [.18,.12]
                        elif mode=='isolated_outliers':
                            feet[:] = .12
                            if tick%100 in (20,60):
                                feet[foot] += .15 if tick%100==20 else -.15
                        capture = tick if mode!='stale' else tick-21
                    policy.command(tick,capture,angle,rate,0.,0.,feet)
                    progress.append(policy.cadence_fraction)
                self.assertEqual(max(progress[:200]),0.)
                if mode=='both':
                    self.assertAlmostEqual(progress[-1],1.)
                    self.assertAlmostEqual(policy.nominal_half_s,pc.FROZEN.half_s)
                    # The same image and static posture cannot sustain earlier cadence.
                    for tick in range(601,1080):
                        policy.command(tick,600,-.12,0.,0.,0.,feet)
                    self.assertEqual(policy.cadence_fraction,0.)
                    self.assertEqual(policy.nominal_half_s,pc.TRANSFER_V2.start_half_s)
                else:
                    self.assertEqual(max(progress),0.)
                sessions.append((sign,rows))
        same_inputs(self.binary,sessions,(0.,0.))

    def test_late_motionless_lean_keeps_inward_work_and_yaw_cannot_flip_work(self):
        for lean_sign in (-1,1):
            rows = []
            policy = pc.StepEnergy(pc.TRANSFER_V2,lean_sign,rows.append)
            for tick in range(720):
                policy.command(tick,tick,lean_sign*9.*pc.RAD,0.,lean_sign*45.*pc.RAD,
                               lean_sign*540.,np.zeros(2))
            d = np.array(rows)
            # A normal transfer keeps steering authority. Two missed half-periods
            # protect the remaining rocking work from persistent heading error.
            late = d[:,0]*pc.DT >= 2.*pc.TRANSFER_V2.start_half_s
            base = d[:,21]-d[:,20]
            self.assertTrue(np.all(np.abs(d[late,20]) <= pc.TRANSFER_V2.yaw_share*np.abs(base[late])+1.e-10))
            self.assertFalse(np.any(d[late,21]*base[late] < -1.e-9))
            inward = late&(d[:,3]==-lean_sign)
            self.assertGreater(inward.sum(),20)
            self.assertGreaterEqual(d[inward,21].min(),.5*pc.FROZEN.loss_mj-1.e-10)
            self.assertGreater((-lean_sign*d[inward,25]).max(),100.)
            self.assertEqual(policy.cadence_fraction,0.)
            # A truly moving body can still be braked when its energy exceeds the target.
            for tick in range(720,820):
                policy.command(tick,tick,lean_sign*9.*pc.RAD,lean_sign*3.,0.,0.,np.zeros(2))
            self.assertLess(np.min(np.array(rows)[720:,21]),-1.)
            same_inputs(self.binary,[(lean_sign,rows)])

    def test_initial_work_allows_for_outward_rise_only_while_driving_outward(self):
        for sign in (-1,1):
            for rate in (-1.,0.,1.):
                rows = []
                control = pc.StepEnergy(pc.TRANSFER_V2,sign,rows.append)
                angle = sign*3.*pc.RAD
                control.command(0,0,angle,rate,0.,0.,np.zeros(2))
                d = rows[0]
                mechanical = 500.*(pc.I_ROLL*rate**2+pc.STIFFNESS*angle**2)
                predicted = 0.
                if d[3]*rate>0. and angle*rate>0.:
                    predicted = 500.*pc.STIFFNESS*((angle+pc.TRANSFER_V2.lead_s*rate)**2-angle**2)
                    self.assertGreater(predicted,0.)
                self.assertAlmostEqual(d[16],mechanical+predicted)
                same_inputs(self.binary,[(sign,rows)])


if __name__=='__main__':
    unittest.main()
