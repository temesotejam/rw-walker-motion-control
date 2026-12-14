"""PC-only paired tests of allocating wheel headroom before the torso returns."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import partial
import hashlib
import itertools
import json
import subprocess
from pathlib import Path

import numpy as np

import short_step_comparison as suite


# Add outward work while opening the step if the wheel is already spinning in
# the direction needed for the next return. Keep the normal overspeed brake.
PREPARE = """
        if (s.tick-launch_tick_>=600u && !return_side_ && side_*s.angle_rad>2.*kRad &&
            side_*s.angle_rad<10.*kRad && side_*speed>.13 && surplus<=0.) {
            const double reserve_mj=bound((-side_*s.encoder_rpm-(kLimitRpm-2.*kTaperRpm))
                                          /kTaperRpm,0.,1.)*0.40;
            d.raw_ma+=side_*reserve_mj*.001*kMaxMa/(kWorkAngle*kMaxTorqueNm);
        }
"""
# A recovery already in progress can spend its available wheel speed again.
# In that case re-arm even when small rocking repeatedly resets the still timer.
REARM = "(still || inward<4.*kRad)"


def response_policy(src, mode):
    """Gate recovery attenuation on a causal, direction-matched 40 ms IMU change."""
    fields = '    uint32_t response_tick_[8]{};\n    double response_roll_[8]{};\n'
    state = '    void recoverFromStandstill('
    start = '        if (!started_ || s.tick-last_tick_>10u)'
    current = '        d.raw_ma=return_side_*torque*kMaxMa/kMaxTorqueNm+.08*s.encoder_rpm;'
    if any(src.count(k)!=1 for k in (state,start,current)):
        raise ValueError('Cannot identify the recovery policy section')
    record = """        const unsigned slot=s.tick%8u;
        const bool fresh=s.tick>8u && response_tick_[slot]==s.tick-8u;
        const double delta=s.angle_rad-response_roll_[slot];
        response_tick_[slot]=s.tick;
        response_roll_[slot]=s.angle_rad;
"""
    gate = 'fresh && return_side_*delta>=.25*kRad && inward>=4.*kRad'
    if mode=='response_centre':
        gate += ' && return_side_*s.angle_rad>=0.'
    action = """            const double capacity=1000.*kWorkAngle*kMaxTorqueNm;
            const double available=capacity*bound(return_side_*d.raw_ma/kMaxMa,0.,1.);
            const double keep=available-std::fmin(.5*available,kinetic_mj);
            d.raw_ma=return_side_*kMaxMa*keep/capacity;"""
    if mode=='response_cut':
        action = '            d.raw_ma=0.;'
    elif mode=='response_predict':
        fields += '    double response_rate_[8]{};\n'
        record += """        const double previous_rate=response_rate_[slot];
        response_rate_[slot]=s.rate_rad_s;
"""
        # Project only the measured increase during the next 20 ms. The current
        # kinetic energy has already been subtracted in the recovery work request.
        action = action.replace('const double keep=available-std::fmin(.5*available,kinetic_mj);',
            """const double old_inward=std::fmax(0.,return_side_*previous_rate);
            const double old_kinetic=500.*kInertia*old_inward*old_inward;
            const double predicted=kinetic_mj+.5*std::fmax(0.,kinetic_mj-old_kinetic);
            const double surplus=std::fmax(0.,predicted-d.target_mj);
            if (surplus<=0.) return;
            const double keep=available-std::fmin(.5*available,surplus);""")
    trim = '        if ('+gate+' && d.work_mj>0. && return_side_*d.raw_ma>0.) {\n'+action+'\n        }'
    return src.replace(state,fields+state).replace(start,record+start).replace(current,current+'\n'+trim)


def wheel_reserve_policy(src, mode):
    """PC candidates. Leave enough directional wheel speed to work through the next support."""
    state = '    void recoverFromStandstill('
    output = '        d.output_ma=d.requested_ma*bound(d.rpm_room/kTaperRpm,0.,1.);'
    if mode not in ('wheel_lead','wheel_budget') or any(src.count(k)!=1 for k in (state,output)):
        raise ValueError('Cannot identify wheel reserve policy')
    # Track four valid ticks (20 ms). Predict continued wheel acceleration for
    # 40 ms, using the directional rate so braking never reduces speed headroom.
    fields = '    double wheel_speed_history_[4]{};\n    uint32_t wheel_tick_history_[4]{};\n'
    reserve = ('const double reserved=0.;' if mode=='wheel_lead' else
               'const double reserved=2.*kTaperRpm*bound((4.*kRad-return_side_*s.angle_rad)/(8.*kRad),0.,1.);')
    rule = """
        const unsigned slot=s.tick%4u;
        const bool consecutive=s.tick>4u && wheel_tick_history_[slot]==s.tick-4u && started_;
        const double increase=return_side_*(s.encoder_rpm-wheel_speed_history_[slot]);
        wheel_speed_history_[slot]=s.encoder_rpm;
        wheel_tick_history_[slot]=s.tick;
        if (consecutive && return_side_ && !reserving_ && return_side_*d.requested_ma>0. &&
            return_side_*s.rate_rad_s>4.*kRad) {
            RESERVE
            const double room=d.rpm_room-reserved-2.*std::fmax(0.,increase);
            d.output_ma=d.requested_ma*bound(room/kTaperRpm,0.,1.);
        }
"""
    return src.replace(state,fields+state).replace(output,output+rule.replace('RESERVE',reserve))


class ShaftPositionSpeed:
    """Causal 20 ms shaft displacement, with one 5 ms tick for sample availability."""
    def __init__(self, position_weight=1.):
        self.positions = [0.] * 6
        self.angle_deg = 0.
        self.previous_rpm = 0.
        self.position_weight = position_weight
        self.fallback = suite.SIM.FieldWheelRegister()

    def sample(self, tick, physical_rpm):
        fallback = self.fallback.sample(tick,physical_rpm)
        dt = suite.SIM.SAMPLE
        if tick:
            self.angle_deg += 3.*dt*(physical_rpm+self.previous_rpm)
        self.previous_rpm = physical_rpm
        self.positions[tick%6] = round(self.angle_deg,2)
        if tick<5:
            return fallback
        speed = (self.positions[(tick-1)%6]-self.positions[(tick-5)%6])/(24.*dt)
        return fallback+self.position_weight*(speed-fallback)


def audit_position_speed(folder, stop_s):
    """Reconstruct only positions already read by each decision; compare with offline shaft speed."""
    epoch = json.loads((folder/'metadata.json').read_bytes())['step_energy_audit']['epoch_boot_us']
    cols = ('roller_position_sample_time_us','roller_position_read_end_us','roller_position_deg','roller_position_valid')
    shaft = np.genfromtxt(folder/'timeseries.csv',delimiter=',',names=True,usecols=cols)
    shaft = shaft[(shaft[cols[3]]==1) & np.isfinite(shaft[cols[2]]) & np.isfinite(shaft[cols[0]]) & np.isfinite(shaft[cols[1]])]
    shaft = shaft[np.unique(shaft[cols[0]],return_index=True)[1]]
    stamp = (shaft[cols[0]]-epoch)*1e-6
    ready = (shaft[cols[1]]-epoch)*1e-6
    if len(stamp)<2 or np.any(np.diff(ready)<=0):
        raise ValueError('Need chronological shaft readings and their read completion times')
    period = .01*2**32  # Signed centidegree position accumulator.
    angle = np.r_[0.,np.cumsum((np.diff(shaft[cols[2]])+period/2)%period-period/2)]
    rows = np.genfromtxt(folder/'step_energy_decisions.csv',delimiter=',',names=True,
                         usecols=('decision_us','encoder_rpm','valid'))
    time = rows['decision_us']*1e-6
    last = np.maximum(0,ready.searchsorted(time,'right')-1)
    old = np.maximum(0,stamp.searchsorted(stamp[last]-.020,'right')-1)
    span = stamp[last]-stamp[old]
    measured = (angle[last]-angle[old])/(6.*np.where(span>0.,span,np.nan))
    scope = (rows['valid']==1) & (time>.050) & (time<stop_s-.020)
    good = scope & (span>=.020-1.e-8) & (span<=.045) & (ready[last]<=time) & (time-stamp[last]<=.025)
    # Exclude intervals which straddle a logging gap from the offline reference.
    reference = np.zeros(len(time))
    usable = good.copy()
    for offset,sign in ((-.010,-1.),(.010,1.)):
        t = time+offset
        right = np.clip(stamp.searchsorted(t),1,len(stamp)-1)
        usable &= (t>=stamp[0]) & (t<=stamp[-1]) & (stamp[right]-stamp[right-1]<=.025)
        reference += sign*np.interp(t,stamp,angle)/.120
    def error(values):
        return float(np.median(np.abs(values[usable]-reference[usable]))) if np.any(usable) else None
    return dict(decisions=int(sum(scope)),available=int(sum(good)),compared=int(sum(usable)),
                register_median_error_rpm=error(rows['encoder_rpm']),position_median_error_rpm=error(measured))


def release_work_policy(src):
    """Use the next half-cycle once a short return has already turned back."""
    edits = {
        'if (return_side_*s.angle_rad>=4.*kRad)': '''const bool turned_back=return_side_*s.angle_rad>1.5*kRad &&
                               return_side_*s.rate_rad_s< -4.*kRad;
        if (return_side_*s.angle_rad>=4.*kRad || turned_back)''',
        'rpm<=-400.': 'rpm<=-(kLimitRpm-.5*kTaperRpm)',
        'd.raw_ma=-return_side_*160.;': '''// Prepare the opposite shaft direction while static support can take the reaction.
            d.raw_ma=-return_side_*bound(160.+.4*(rpm+400.),160.,400.);''',
    }
    for target, replacement in edits.items():
        if src.count(target)!=1:
            raise ValueError('Recovery policy changed: '+target)
        src = src.replace(target,replacement)
    return src


# These offline experiments patch recovery terms removed from the live
# controller. Pin their baseline so a checkout cannot change the comparison.
RECOVERY_STUDY = '25ee00e6efef1d47de285755ff62c88f8521d6b0'
RAMPED_SWAY = '3f3f8f0700ddb28dae1f11f2ad387d5b5cc26a7a'


def recovery_source(commit=RECOVERY_STUDY):
    return subprocess.check_output(
        ['git', '-c', f'safe.directory={suite.ROOT.as_posix()}', '-C', str(suite.ROOT),
         'show', f'{commit}:src/walking/step_energy_policy.h'], encoding='utf8')


def library(out, mode):
    src = recovery_source()
    if mode in ('response','response_cut','response_centre','response_predict'):
        src = response_policy(src,mode)
    if mode in ('wheel_lead','wheel_budget'):
        src = wheel_reserve_policy(src,mode)
    if mode=='wheel_release':
        src = release_work_policy(src)
    if mode in ('prepare', 'combined'):
        key = '        const double start_limit='
        if src.count(key) != 1:
            raise ValueError('Cannot identify the pre-current-limit policy stage')
        src = src.replace(key, PREPARE+key)
    if mode in ('rearm', 'combined'):
        key = 'rpm>=460. && still && elapsed>.25'
        if src.count(key) != 1:
            raise ValueError('Cannot identify recovery re-arm')
        src = src.replace(key, 'rpm>=460. && '+REARM+' && elapsed>.25')
    if mode == 'handoff':
        key = 'return_side_*s.angle_rad>=4.*kRad'
        if src.count(key) != 1:
            raise ValueError('Cannot identify recovery completion')
        src = src.replace(key,key+' || (return_side_*s.angle_rad>=0. && return_side_*s.rate_rad_s>=20.*kRad)')
    directory = out/mode
    directory.mkdir(parents=True, exist_ok=True)
    (directory/'step_energy_policy.h').write_text(src, encoding='utf8')
    return suite.firmware_closed_loop.build_library(directory, compare_step3=False)


def conditions(holdout):
    terrain = ((0.,0.,None),(.5,0.,None),(-.5,0.,.5),(.5,.15,.5))
    if holdout:
        terrain = ((-.25,-.12,2.),(.25,.08,1.5))
    return itertools.product(terrain, (.28,.52) if holdout else (.35,.65),
                             (-1.,2.5) if holdout else (-1.96,3.71), (-1,1))


def trial(job, support_arm_mm=None):
    mode, lib, condition, loaded = job
    (height, offset, torsion), mu, lean, sign = condition
    sim = suite.SIM
    initial = next(suite.fore_aft_trials.walking_cases(1928039,1,True,november_contact=True))
    machine = replace(suite.contact_replay.NOMINAL, forward_stop_deg=5., sign=sign, start_roll_deg=lean,
                      geometry_offset_deg=0., mu=mu, sole_height_difference_mm=height, rocker_transition_deg=4.,
                      voltage=initial.machine.voltage, free_pitch=True, roll_contact=True,
                      wheel_model=sim.FIELD_WHEEL_MODEL, rear_clearance_deg=.8, sagittal_com_mm=10., bearing_arm_mm=3.,
                      static_support_arm_mm=support_arm_mm)
    case = replace(initial, machine=machine, changes=())
    native = suite.firmware_closed_loop.NativePolicy(lib,True,case)
    sensors = suite.gait.Sensors(case,suite.gait.TRANSFER_V2)
    sensors.control = native
    sensors.observe_attitude = native.observe_attitude

    def contact(model, data, at):
        if at != 0.:
            return
        suite.contact_replay.november_contact_hypothesis(model,data,at,sliding_friction=mu)
        if torsion is not None:
            model.geom_friction[0,1] = 0.
            model.geom_friction[model.geom_bodyid == model.body('right').id,1] = torsion*.001
        if offset:
            model.geom_friction[0,0] = 0.
            for foot, coeff in [('right',mu+offset),('left',mu-offset)]:
                model.geom_friction[model.geom_bodyid == model.body(foot).id,0] = coeff

    try:
        initial_rpm = -np.copysign(554., lean) if loaded else 0.
        register = ShaftPositionSpeed if mode in ('wheel_position','wheel_release') else sim.FieldWheelRegister
        if mode=='wheel_blend':
            register = lambda: ShaftPositionSpeed(.5)
        raw = sim.run(machine,sim.SELECTED,30.,sim.gait.plant.SOURCE,controller=sensors,
                      replay_constraints=contact,initial_encoder_rpm=initial_rpm,wheel_register_factory=register)
    finally:
        native.close()
    trace = suite.fore_aft_trials.before_sagittal_stop(raw)
    score = suite.gait.score(trace,30.)
    return dict(condition=condition, initial_encoder_rpm=initial_rpm, mode=mode, walk=score['continued_small_body'],
                forward_mm=sum(score['body_forward_thirds_mm']), heading_deg=score['yaw_deg'],
                support_gap_s=max(s['gap_s'] for s in score['support'].values()),
                duration_s=float(trace[-1,0]), initial=hashlib.sha256(trace[:1].tobytes()).hexdigest())


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('output',type=Path)
    cli.add_argument('--field-speed',type=Path,metavar='DECODED',help='Audit wheel speed in one decoded field run')
    cli.add_argument('--stop-s',type=float,default=30.,help='Last usable field time in seconds')
    cli.add_argument('--holdout',action='store_true')
    cli.add_argument('--support-arm-mm',type=float,help='Test extra low-speed support resistance, released by body motion')
    cli.add_argument('--loaded',action='store_true',help='Start leaning at rest with the return-direction wheel already at 554 rpm')
    cli.add_argument('--workers',type=int,default=4)
    cli.add_argument('--modes',nargs='+',choices=['base','prepare','rearm','combined','handoff','response','response_cut','response_centre','response_predict','wheel_lead','wheel_budget','wheel_position','wheel_blend','wheel_release'],
                     default=['base','prepare','rearm','combined'])
    args = cli.parse_args()
    if args.field_speed:
        result = audit_position_speed(args.field_speed,args.stop_s)
        args.output.write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf8')
        raise SystemExit(0)
    libs = {m:library(args.output.parent,m) for m in args.modes}
    cases = conditions(args.holdout)
    if args.loaded:
        cases = itertools.product(((0.,0.,None),(.5,.15,.5)),(.35,.65),(-7.9,7.9),(-1,1))
    jobs = [(m,lib,c,args.loaded) for c in cases for m,lib in libs.items()]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(partial(trial,support_arm_mm=args.support_arm_mm),jobs))
    if args.support_arm_mm is not None:
        for row in rows:
            row['support_arm_mm'] = args.support_arm_mm
    args.output.write_text(json.dumps(rows,indent=2,allow_nan=False),encoding='utf8')
