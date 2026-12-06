"""Paired, free-yaw trials of the short-step walker on the supplied CAD."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from functools import partial
import json
import math
from pathlib import Path

import numpy as np

import pitch_gait_energy as gait


def roll_potential(angle):
    a = abs(angle)
    shoulder = math.asin(.005/.150)
    r = min(a,shoulder)
    dh = .005*math.sin(r)+.120*(math.cos(r)-1)
    if a>shoulder:
        dh += (math.sqrt(.150**2-.005**2)-.120)*(math.cos(shoulder)-math.cos(a))
    return gait.WEIGHT*dh


class MomentumPitch(gait.PitchController):
    """One experimental energy law. Ground coordinates and contact loads are never inputs."""

    def __init__(self, *args, rpm_limit, period=.32, skew=0., roll_gain=0.,
                 heading_gain=0., foot_gain=0., **kwargs):
        super().__init__(*args, **kwargs)
        self.momentum_limit = gait.WHEEL_INERTIA * rpm_limit * gait.RPM_TO_RAD_S
        self.period = period
        self.duty_bias = skew
        self.roll_gain = roll_gain
        self.heading_gain = heading_gain
        self.foot_gain = foot_gain
        self.start = self.previous = None
        self.yaw = self.average_yaw = 0.
        self.high, self.low = -math.inf, math.inf
        self.cycle = -1
        self.split = 0.
        self.energy_goal = roll_potential(gait.AMP)

    def excess_reach(self, now, side):
        """Extrapolate the foot lead through camera age and motor rise time."""
        if len(self.frames) != 2:
            return 0.
        first, last = self.frames
        interval = last.captured - first.captured
        age = now - last.captured
        foot = 0 if side > 0 else 1
        if not (0 < interval <= .065 and 0 <= age <= .075 and last.angles[foot] > first.angles[foot]):
            return 0.
        lead = gait.SOLE_ARM_MM * (last.angles[foot] - last.angles[1-foot])
        old_lead = gait.SOLE_ARM_MM * (first.angles[foot] - first.angles[1-foot])
        predicted = lead + (lead-old_lead) / interval * (age+self.response)
        return max(0., predicted-self.step_mm)

    def command(self, now, angle, rate, half, applied, centre=0., *, yaw_rate=0., wheel_rate=0.):
        if self.start is None:
            self.start = self.previous = now
        dt = now-self.previous
        self.previous = now
        self.yaw += dt*yaw_rate
        self.average_yaw += dt/(.35+dt) * (self.yaw-self.average_yaw)
        momentum = gait.WHEEL_INERTIA * (wheel_rate+rate)
        elapsed = now-self.start
        if elapsed < .70:
            preload = self.side * .86 * self.momentum_limit
            return gait.clip(18*(momentum-preload), min(self.cap,.005)), 'prepare'

        cycle = int((elapsed-.70)/(2*self.period))
        if cycle != self.cycle:
            middle = .5*(self.high+self.low) if self.cycle >= 0 else 0.
            self.split = gait.clip(self.duty_bias + self.heading_gain*self.average_yaw
                                   - self.side*self.roll_gain*middle, .18)
            self.high, self.low = angle, angle
            self.cycle = cycle
        self.high, self.low = max(self.high,angle), min(self.low,angle)
        phase_time = elapsed-.70-2*cycle*self.period
        side = self.side if phase_time < self.period*(1+self.split) else -self.side
        # Preserve the operation order used to freeze this controller. Tiny changes
        # in a contact impulse can change a later landing on the passive sole.
        remaining_energy = self.energy_goal-roll_potential(angle)-.5*gait.INERTIA*rate**2
        fraction = .45 + remaining_energy/self.energy_goal
        excess = self.excess_reach(now,side) if self.brake and self.foot_gain and side*rate > 0 else 0.
        fraction = min(.92, max(0., fraction-self.foot_gain*excess/self.step_mm))
        target = -side * fraction * self.momentum_limit
        return gait.clip(35*(momentum-target),self.cap), 'foot_brake' if excess > 0 else 'momentum'


# These are comparisons of the same law on the PC. No firmware modes are added.
MOMENTUM_TRIALS = {
    'square': {},
    'asym': dict(skew=-.10),
    'foot': dict(skew=-.10, foot_gain=.3),
    'centre-roll': dict(roll_gain=1.5, foot_gain=.3),
    'centre-other': dict(roll_gain=-1.5, foot_gain=.3),
    'foot-turn': dict(skew=-.06, heading_gain=-.15, foot_gain=.3),
    'foot-turn-alt': dict(skew=-.06, heading_gain=.15, foot_gain=.3),
}

NOMINAL = gait.Case(.52, True, .048, free_yaw=True, second_half=.37)


def measured_case(case, ceiling):
    torque, rise = gait.bench_drive(ceiling)
    return replace(case, cap=torque, lag=rise, current_ceiling_ma=ceiling,
                   release_lag=.073, wheel_drag_nm=.0016, wheel_limit_rpm=1050.,
                   wheel_sample_s=.010, wheel_delay_s=.015)


# Currents, floor friction, hinge friction and initial/sensor conditions were fixed
# before evaluating the selected gains. Each row is one paired experiment.
PHYSICAL = {
    'H1': measured_case(replace(NOMINAL, friction=.17, left_loss=.0045, right_loss=.0005), 400),
    'H2': measured_case(replace(NOMINAL, friction=.24, left_loss=.0035, right_loss=.0008,
                                start_sign=-1, camera_delay=.045), 300),
    'H3': measured_case(replace(NOMINAL, friction=.30, left_loss=.0075, right_loss=.0005,
                                gyro_bias_deg_s=.16), 500),
    'H4': measured_case(replace(NOMINAL, friction=.14, left_loss=.001, right_loss=.0055,
                                start_sign=-1, gyro_bias_deg_s=-.16), 400),
    'H5': measured_case(replace(NOMINAL, friction=.22, left_loss=.002, right_loss=.002), 300),
    'H6': measured_case(replace(NOMINAL, friction=.19, left_loss=.0035, right_loss=.001,
                                camera_delay=.05), 300),
    'H7': measured_case(replace(NOMINAL, friction=.26, left_loss=.005, right_loss=.001,
                                rest_start=True), 400),
    'H8': measured_case(replace(NOMINAL, friction=.19, left_loss=.0005, right_loss=.006,
                                start_sign=-1, rest_start=True), 400),
    'H9': measured_case(replace(NOMINAL, friction=.33, left_loss=.004, right_loss=.0005,
                                rest_start=True), 300),
}

# The fit400 design comparison originally used instantaneous wheel telemetry.
BENCH = {
    'fit400': replace(measured_case(NOMINAL, 400), wheel_sample_s=0., wheel_delay_s=0.),
    'fit400-rest': replace(measured_case(NOMINAL, 400), wheel_sample_s=0., wheel_delay_s=0., rest_start=True),
    'timed400': measured_case(NOMINAL, 400),
    'timed400-rest': measured_case(replace(NOMINAL, rest_start=True), 400),
}


def floor_metrics(rows, case, holds):
    """Independent of roll zero: identify sustained transfers from contact loads."""
    if len(rows)<2:
        return None
    a = np.asarray(rows)
    dt, target = case.dt, case.step_mm
    t = a[:,gait.TIME]-a[0,gait.TIME]
    psi = np.unwrap(a[:,gait.YAW])
    y, x = a[:,gait.HIP_Y]-a[0,gait.HIP_Y], a[:,gait.HIP_X]-a[0,gait.HIP_X]
    forward = y*math.cos(psi[0])+x*math.sin(psi[0])
    left = y*math.sin(psi[0])-x*math.cos(psi[0])
    yaw = -(psi-psi[0])/gait.RAD  # left positive in the report
    loads = a[:,gait.LOAD]
    total = loads.sum(axis=1)
    candidates = []
    for foot in (0,1):
        mask = (total>.5*gait.WEIGHT) & (loads[:,foot]>.60*total)
        candidates.extend((i,foot) for i,j in gait.true_runs(mask) if (j-i)*dt >= .020-1e-10)
    events = []
    steps = []
    strides = [[],[]]
    for i,foot in sorted(candidates):
        if events:
            j,other = events[-1]
            if other==foot:
                continue
            advance = gait.forward_distance(
                a[i,gait.SOLE_Y][foot]-a[j,gait.SOLE_Y][other],
                a[i,gait.SOLE_X][foot]-a[j,gait.SOLE_X][other], psi[i])
            mid_yaw = .5*(psi[j]+psi[i])
            mid_advance = gait.forward_distance(
                a[i,gait.SOLE_Y][foot]-a[j,gait.SOLE_Y][other],
                a[i,gait.SOLE_X][foot]-a[j,gait.SOLE_X][other], mid_yaw)
            steps.append([float(t[i]),foot,float(advance),float(mid_advance)])
        events.append((i,foot))
        if len(events)>=3:
            old = events[-3][0]
            ystep = a[i,gait.SOLE_Y][foot]-a[old,gait.SOLE_Y][foot]
            xstep = a[i,gait.SOLE_X][foot]-a[old,gait.SOLE_X][foot]
            strides[foot].append(.5*gait.forward_distance(ystep,xstep,.5*(psi[old]+psi[i])))
    count = len(steps)
    short = sum(abs(s[2]-target)<=2 for s in steps)
    mid_short = sum(abs(s[3]-target)<=2 for s in steps)
    schedule = (case.half,case.second_half,case.half) if case.second_half else (case.half,)
    boundaries = np.r_[0.,16*np.cumsum(schedule)]
    scheduled_halves = 16*np.arange(len(boundaries))
    phases = []
    for start,end in zip(boundaries,boundaries[1:]):
        stop = min(end,t[-1])
        if start>=stop: break
        phases.append(dict(forward=float(np.interp(stop,t,forward)-np.interp(start,t,forward)),
                           transfers=int(sum(start<s[0]<=stop+1e-9 for s in steps))))
    stamps = [s[0] for s in steps]
    gaps = np.diff([0.,*stamps,t[-1]])
    # Compare both controllers over identical time, including their initial settling.
    # Also score the prespecified uninterrupted-support condition after 0.70 s.
    settle_end = min(.70, t[-1])
    after_settling = [settle_end, *(s for s in stamps if s > settle_end), t[-1]]
    gap_after = max(np.diff(np.interp(after_settling, boundaries, scheduled_halves)))
    hold_xy = []
    for foot,hit,confirm in holds:
        j,k = np.searchsorted(a[:,gait.TIME],[hit,confirm])
        xy = a[j:k+1][:,[gait.SOLE_X.start+foot,gait.SOLE_Y.start+foot]]
        hold_xy.append((foot,float(np.linalg.norm(xy-xy[0],axis=1).max())))
    path_ids = np.unique(np.r_[np.arange(0,len(a),max(1,round(.05/dt))),len(a)-1])
    phase_steps=np.interp([0.,*stamps,t[-1]],boundaries,scheduled_halves)
    return dict(seconds=float(t[-1]),forward=float(forward[-1]),left=float(left[-1]),
                max_lateral=float(max(abs(left))),yaw=float(yaw[-1]),max_yaw=float(max(abs(yaw))),
                transfers=count,short=short,mid_short=mid_short,steps=steps,strides=strides,
                gap_halves_after_prepare=float(gap_after),
                meets_continuity=bool(t[-1]>=boundaries[-1]-dt/2 and gap_after<=2.
                                      and len(phases)==len(schedule) and all(p['forward']>0. for p in phases)
                                      and all(v and np.median(v)>0. for v in strides)),
                last_gap=float(t[-1]-stamps[-1]) if stamps else float(t[-1]),
                max_gap=float(max(gaps)),gap_halves=float(max(np.diff(phase_steps))),phases=phases,hold_xy=hold_xy,
                roll_range_deg=[float(min(a[:,gait.ROLL])/gait.RAD),float(max(a[:,gait.ROLL])/gait.RAD)],
                max_roll_deg=float(max(abs(a[:,gait.ROLL]))/gait.RAD),
                min_rpm=float(min(a[:,gait.WHEEL_RPM])),max_rpm=float(max(a[:,gait.WHEEL_RPM])),
                limited_fraction=float(np.mean(a[:,gait.WHEEL_LIMITED])),
                positive_work_mj=float(np.maximum(a[:,gait.POWER],0).sum()*dt*1000),
                negative_work_mj=float(np.minimum(a[:,gait.POWER],0).sum()*dt*1000),
                path=np.c_[t[path_ids],forward[path_ids],left[path_ids],yaw[path_ids]].round(4).tolist())


def run(job, geometry):
    name,case,setting=job
    rows=[]
    holds=[]
    factory = gait.PitchController
    if setting in MOMENTUM_TRIALS:
        factory = partial(MomentumPitch, rpm_limit=case.wheel_limit_rpm, **MOMENTUM_TRIALS[setting])
    report=gait.simulate(case, geometry, on_sample=lambda row,model,data:rows.append(row),
                         on_hold=lambda foot,hit,load,end,drift:holds.append((foot,hit,end)),
                         controller_factory=factory)
    return dict(scenario=name,case=asdict(case),setting=dict(name=setting, **MOMENTUM_TRIALS.get(setting,{})),
                completed=all(b['complete'] for b in report['blocks']),exit_at=report['left_arc_at_s'],
                blocks=[dict(steps=b.get('steps',[]),streak=b.get('longest_short',0),
                             speed=b['body_mm_s']) for b in report['blocks']],
                ground=floor_metrics(rows,case,holds))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage',choices=['bench','physical'])
    parser.add_argument('--settings',nargs='+',default=['previous','centre-roll'], choices=['previous', *MOMENTUM_TRIALS],
                        help='defaults to the paired previous and selected energy controllers')
    parser.add_argument('--no-boost',action='store_true',help='disable extra work and capture in the original tracking law')
    parser.add_argument('--no-brake',action='store_true',help='offline removal of predictive capture only')
    parser.add_argument('--scenarios',nargs='+')
    parser.add_argument('--refine',action='store_true')
    parser.add_argument('--rpm',type=float,help='relative speed envelope; physical stage defaults to 1050 rpm')
    parser.add_argument('--initial-rpm',type=float,default=0.)
    parser.add_argument('--roll-offset',type=float,default=0.)
    parser.add_argument('--camera-gap',type=int,default=0,help='omit three successive images every N frames')
    parser.add_argument('--drive-gain',type=float,default=1.,help='sensitivity multiplier on deliverable drive')
    parser.add_argument('--drag-return',type=float,default=1.,help='fraction of passive wheel drag reacting on body')
    parser.add_argument('--speed-fade',action='store_true',help='test hypothetical reduction of motoring torque above 400 rpm')
    parser.add_argument('--september-coast',action='store_true',
                        help='use 0.91 mN m coasting drag; recalibrate drive to the same 100 ms measurements')
    parser.add_argument('--workers',type=int,default=4)
    parser.add_argument('--cad',type=Path,default=gait.plant.SOURCE)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    cases = BENCH if args.stage == 'bench' else PHYSICAL
    if args.scenarios and not set(args.scenarios) <= set(cases):
        parser.error('available scenarios are ' + ', '.join(cases))
    if args.scenarios:
        cases={key:cases[key] for key in args.scenarios}
    if (not 0. <= args.drag_return <= 1. or not math.isfinite(args.drive_gain) or args.drive_gain < 0.
            or args.camera_gap < 0 or args.workers < 1 or (args.rpm is not None and args.rpm < 0.)):
        parser.error('check the wheel, camera and worker limits')
    cases={name:replace(case,boost=not args.no_boost,brake=not args.no_brake,
                        wheel_limit_rpm=case.wheel_limit_rpm if args.rpm is None else args.rpm,
                        initial_wheel_rpm=args.initial_rpm,roll_offset_deg=args.roll_offset,
                        drive_gain=args.drive_gain,coast_to_body=args.drag_return,
                        camera_skip=args.camera_gap,speed_fade=args.speed_fade) for name,case in cases.items()}
    if args.september_coast:
        cases = {name: replace(case, wheel_drag_nm=.00091, september_coast=True,
                               cap=gait.bench_drive(case.current_ceiling_ma,gait.SEPTEMBER_DRIVE_NM)[0])
                 for name, case in cases.items()}
    if any(c.wheel_limit_rpm <= 0. for c in cases.values()) and any(s in MOMENTUM_TRIALS for s in args.settings):
        parser.error('the momentum controller needs a positive rpm envelope')
    groups,arcs,sha=gait.plant.read_cad(args.cad)
    jobs=[(name,replace(case,dt=.00025,stations=21) if args.refine else case,s)
          for name,case in cases.items() for s in args.settings]
    args.out.parent.mkdir(parents=True,exist_ok=True)
    output=dict(cad_sha256=sha,mujoco=gait.mj.__version__,stage=args.stage,trials=[])
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for result in pool.map(partial(run,geometry=(groups,arcs)),jobs):
            output['trials'].append(result)
            g=result['ground']
            print(result['scenario'],result['setting']['name'],
                  'early exit' if not result['completed'] else 'complete',
                  (round(g['forward']),round(g['left']),round(g['yaw'],1),g['mid_short'],g['transfers'],
                   round(g['last_gap'],1)) if g else None,flush=True)
    args.out.write_text(json.dumps(output,allow_nan=False,separators=(',',':')),encoding='utf8')


if __name__=='__main__':
    main()
