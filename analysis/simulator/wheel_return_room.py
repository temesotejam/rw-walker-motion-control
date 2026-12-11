"""PC-only paired tests of allocating wheel headroom before the torso returns."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import hashlib
import itertools
import json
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


def library(out, mode):
    src = (suite.ROOT/'src/walking/step_energy_policy.h').read_text(encoding='utf8')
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


def trial(job):
    mode, lib, condition, loaded = job
    (height, offset, torsion), mu, lean, sign = condition
    sim = suite.SIM
    initial = next(suite.fore_aft_trials.walking_cases(1928039,1,True,november_contact=True))
    machine = replace(suite.contact_replay.NOMINAL, forward_stop_deg=5., sign=sign, start_roll_deg=lean,
                      geometry_offset_deg=0., mu=mu, sole_height_difference_mm=height, rocker_transition_deg=4.,
                      voltage=initial.machine.voltage, free_pitch=True, roll_contact=True,
                      wheel_model=sim.FIELD_WHEEL_MODEL, rear_clearance_deg=.8, sagittal_com_mm=10., bearing_arm_mm=3.)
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
        raw = sim.run(machine,sim.SELECTED,30.,sim.gait.plant.SOURCE,controller=sensors,
                      replay_constraints=contact,initial_encoder_rpm=initial_rpm)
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
    cli.add_argument('--holdout',action='store_true')
    cli.add_argument('--loaded',action='store_true',help='Start leaning at rest with the return-direction wheel already at 554 rpm')
    cli.add_argument('--workers',type=int,default=4)
    cli.add_argument('--modes',nargs='+',choices=['base','prepare','rearm','combined','handoff'],
                     default=['base','prepare','rearm','combined'])
    args = cli.parse_args()
    libs = {m:library(args.output.parent,m) for m in args.modes}
    cases = conditions(args.holdout)
    if args.loaded:
        cases = itertools.product(((0.,0.,None),(.5,.15,.5)),(.35,.65),(-7.9,7.9),(-1,1))
    jobs = [(m,lib,c,args.loaded) for c in cases for m,lib in libs.items()]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(trial,jobs))
    args.output.write_text(json.dumps(rows,indent=2,allow_nan=False),encoding='utf8')
