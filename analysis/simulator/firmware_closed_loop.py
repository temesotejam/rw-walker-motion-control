"""Call the same walking policy and onboard motion observer as the ESP32 during a PC physics run."""
import ctypes
import os
from pathlib import Path
import shutil
import subprocess
import sys

import robust_step_energy as gait


_STEP3_HEADER = '24828858ec2d61decd17b2d1f4c5d1185437041f:src/walking/step_energy_policy.h'
_BRIDGE = r'''#include "step_energy_policy.h"
#ifdef WALKER_COMPARE_STEP3
#define step_energy archived_v2
#include "step_energy_transfer_v2.h"
#undef step_energy
#endif

struct Trial {
#ifdef WALKER_COMPARE_STEP3
    archived_v2::Policy previous;
#endif
    step_energy::Policy firmware;
    whole_body::Observer motion;
    bool v3;
    int tick = -1;
    double roll = 0., rate = 0., yaw = 0., pitch = NAN;
    Trial(bool version3, int sign) : v3(version3) {
#ifdef WALKER_COMPARE_STEP3
        previous.reset(sign);
#endif
        firmware.reset(sign);
        motion.reset(NAN, NAN, NAN);
    }
};

extern "C" {
Trial* new_trial(int v3, int sign) { return new Trial(v3,sign); }
void end_trial(Trial* trial) { delete trial; }
void observe(Trial* trial, int tick, double roll, double rate, double yaw, double pitch) {
    trial->tick=tick; trial->roll=roll; trial->rate=rate; trial->yaw=yaw; trial->pitch=pitch;
    trial->motion.attitude(tick*5000,roll,rate,-yaw,pitch);
}
void align(Trial* trial, double left, double right) {
#ifdef WALKER_COMPARE_STEP3
    trial->previous.setAlignedFeet(left,right);
#endif
    trial->firmware.setAlignedFeet(left,right);
    trial->motion.reset(trial->pitch,left,right);
    if (trial->tick>=0)
        trial->motion.attitude(trial->tick*5000,trial->roll,trial->rate,-trial->yaw,trial->pitch);
}
int current(Trial* trial, int tick, int capture_us, double angle, double rate, double yaw, double rpm,
            double left, double right) {
    if (trial->v3) {
        trial->motion.feet(capture_us,left,right);
        const step_energy::Sensors s{unsigned(tick),capture_us,angle,rate,yaw,rpm,left,right};
        const auto d=trial->firmware.step(s,trial->motion.motion(tick*5000),tick*5000);
        return d.valid ? int(std::lround(d.output_ma)) : 0;
    }
#ifdef WALKER_COMPARE_STEP3
    const archived_v2::Sensors s{unsigned(tick),capture_us,angle,rate,yaw,rpm,left,right};
    const auto d=trial->previous.step(s);
    return d.valid ? int(std::lround(d.output_ma)) : 0;
#else
    return 0;
#endif
}
}
'''


def build_library(directory, *, compare_step3=True):
    compiler = shutil.which('g++')
    if compiler is None:
        raise RuntimeError('The native closed-loop trial requires a C++11 compiler named g++.')
    directory = Path(directory)
    root = Path(__file__).resolve().parents[2]
    source = directory/'walker.cpp'
    if os.name == 'nt':
        library, flags = directory/'walker.dll', ['-shared','-static-libgcc','-static-libstdc++']
    elif sys.platform == 'darwin':
        library, flags = directory/'walker.dylib', ['-dynamiclib']
    else:
        library, flags = directory/'walker.so', ['-shared','-fPIC']
    if compare_step3:
        # Keep the retired controller in version control history, independent of the active source tree.
        git = shutil.which('git')
        if git is None:
            raise RuntimeError('Comparing native step3 requires Git and the repository history.')
        old = subprocess.run([git,'-c',f'safe.directory={root.as_posix()}','-C',str(root),
                              'show',_STEP3_HEADER],capture_output=True)
        if old.returncode:
            raise RuntimeError(f'The native step3 comparison needs {_STEP3_HEADER} in this checkout. '
                               'The current firmware alone can run with --methods firmware_event idle.')
        (directory/'step_energy_transfer_v2.h').write_bytes(old.stdout)
        flags.append('-DWALKER_COMPARE_STEP3')
    source.write_text(_BRIDGE,encoding='utf-8')
    subprocess.run([compiler,'-std=c++11','-O2',*flags,'-I',str(root/'src/walking'),
                    str(source),'-o',str(library)],check=True)
    return library


class NativePolicy:
    def __init__(self, library, version3, case):
        self.lib = ctypes.CDLL(str(library))
        ptr, i, d = ctypes.c_void_p, ctypes.c_int, ctypes.c_double
        for symbol, args, result in (
            ('new_trial', [i,i], ptr), ('end_trial',[ptr],None), ('align',[ptr,d,d],None),
            ('observe',[ptr,i,d,d,d,d],None), ('current',[ptr,i,i,d,d,d,d,d,d], i)):
            func = getattr(self.lib,symbol)
            func.argtypes, func.restype = args,result
        self.state = self.lib.new_trial(int(version3),case.machine.sign)
        self.yaw_drift = case.yaw_drift_deg_s*gait.RAD

    def set_aligned_feet(self, left, right):
        self.lib.align(self.state,left,right)

    def observe_attitude(self, tick, roll, rate, heading_right, pitch_forward):
        # Both the observer and the policy receive the same drifting IMU heading.
        self.lib.observe(self.state,tick,roll,rate,heading_right+tick*gait.DT*self.yaw_drift,pitch_forward)

    def command(self, tick, capture, roll, rate, heading_right, rpm, feet):
        return self.lib.current(self.state,tick,round(capture*5000),roll,rate,heading_right,rpm,*feet)

    def close(self):
        if self.state:
            self.lib.end_trial(self.state)
            self.state = None
