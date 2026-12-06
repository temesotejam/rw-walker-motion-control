"""Short steps with a passive swing leg. Run against the supplied walker CAD.

Controller angles are radians, energies joules, body torques N m. The controller
sees a roll encoder/IMU and delayed foot angles. Only the evaluator sees the floor.
"""
import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from functools import partial
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np

import roll_stride_physics as plant


RAD = math.pi / 180
AMP = 8 * RAD
DRIVE_AMP = 10 * RAD  # comparison work level and upper roll guard, not the landing condition
PUSH_TRAVEL = AMP/2   # distribute the extra work over the first four degrees
INERTIA = .00379  # kg m², CAD equivalent about a stationary contact at alignment
CARRY = 5 * RAD  # rad/s, nominal roll rate protected at handover
FEET = ('left', 'right')
SOLE_ARM_MM = 80.81111  # CAD hinge to the two sole-centre markers in the vertical direction
STEP_MM = 8.  # representative ground step in the nominal 8° CAD trial at 0.52 s
WEIGHT = plant.MASS * plant.GRAVITY


def clip(value, bound):
    return max(-bound, min(bound, value))


def gravity_slope(angle):
    """d(mgh)/droll in N m for the firmware's nominal aligned-foot rocker."""
    a = abs(angle)
    if a < 1e-10:
        return 0.
    height, radius, inner = .120, .150, .005
    if a <= math.asin(inner/radius):
        derivative = inner*math.cos(a) - height*math.sin(a)
    else:
        derivative = (math.sqrt(radius*radius-inner*inner)-height)*math.sin(a)
    return math.copysign(1., angle)*WEIGHT*derivative


@dataclass(frozen=True)
class Frame:
    captured: float
    angles: tuple


class PitchController:
    """One signed wheel-to-body torque. A capture stays latched through the peak."""
    def __init__(self, cap, response, step_mm=STEP_MM, *, boost=True, brake=True):
        self.cap = cap
        self.response = response
        self.step_mm = step_mm
        self.boost = boost
        self.brake = brake  # disabled only for the offline intervention comparison
        self.side = 1
        self.capture = None
        self.frames = deque(maxlen=2)
        self.last_time = None
        self.phase = 0.

    def observe(self, frame):
        if not math.isfinite(frame.captured) or not all(math.isfinite(x) for x in frame.angles):
            self.frames.clear()
        elif not self.frames or frame.captured > self.frames[-1].captured:
            self.frames.append(frame)

    def command(self, now, angle, rate, half, applied, centre=0.):
        x = angle-centre
        side = self.side
        # Deadband keeps tiny reversals at the neutral point from starting a step.
        if side*x < -RAD and side*rate < 0:
            self.side, self.capture = -side, None
        side = self.side
        outward = side*rate > 0 and side*x >= -RAD
        foot = 0 if side > 0 else 1
        omega = math.pi/half
        if self.last_time is not None:
            self.phase = (self.phase+omega*(now-self.last_time))%math.tau
        self.last_time = now
        k = INERTIA*omega**2
        kinetic = .5*INERTIA*rate**2
        ref = AMP*math.sin(self.phase)
        ref_rate = AMP*omega*math.cos(self.phase)
        # Energy shaping about a moving roll trajectory. Its phase remembers
        # the next support direction even if a foot momentarily sticks.
        tracking_time = .085
        stiffness = INERTIA/tracking_time**2
        damping = 2*INERTIA/tracking_time
        nominal = gravity_slope(angle)-k*ref+stiffness*(ref-x)+damping*(ref_rate-rate)
        extra = 0.
        remaining_time = None
        # The linear term upper-bounds tau*log(1+opposing torque/cap) for
        # current reversal. Add one time constant for the braking torque to build.
        delay = self.response*(1.+max(0., side*applied)/self.cap)
        if self.boost and outward and len(self.frames) == 2:
            last, recent = self.frames
            age, interval = now-recent.captured, recent.captured-last.captured
            if 0 <= age <= .075 and 0 < interval <= .065:
                # Both camera angles increase forward. The common moving hip
                # cancels in the longitudinal separation on the level floor.
                lead_mm = SOLE_ARM_MM*(recent.angles[foot]-recent.angles[1-foot])
                old_mm = SOLE_ARM_MM*(last.angles[foot]-last.angles[1-foot])
                advance_rate = (lead_mm-old_mm)/interval
                room = max(0., DRIVE_AMP-side*x-side*rate*delay)
                excess_kinetic = max(0., kinetic-.5*INERTIA*CARRY**2)
                if 0 <= side*x < PUSH_TRAVEL and self.capture is None:
                    # Reserve the nominal peak inertial torque I*omega²*A for return.
                    spare = max(0., self.cap-k*AMP)
                    extra = min(.5*k*(DRIVE_AMP**2-AMP**2), spare*PUSH_TRAVEL,
                                max(0., self.cap*room-excess_kinetic))
                if advance_rate > 0 and recent.angles[foot] > last.angles[foot]:
                    remaining_time = (self.step_mm-lead_mm)/advance_rate-age
                    # Distance to remove excess K at torque cap, converted to
                    # an equivalent time at today's rate for the passive foot forecast.
                    lead = delay+excess_kinetic/(self.cap*side*rate)
                    if remaining_time <= lead and self.capture is None and self.brake:
                        self.capture = 'foot'
        if self.brake and self.boost and outward and side*x+side*rate*delay >= DRIVE_AMP and self.capture is None:
            self.capture = 'roll'

        if self.capture is not None and outward:
            # Drain the lateral kinetic energy above the handover reserve. Natural
            # uphill work along this short interval helps brake; do not count it twice.
            travel = max(0., DRIVE_AMP-side*x-side*rate*delay)
            if remaining_time is not None:
                travel = min(travel, max(0., side*rate*(remaining_time-delay)))
            travel = max(RAD, travel)  # below one degree the requested torque is simply bounded
            gravity = side*gravity_slope(angle)
            remove = max(0., kinetic-.5*INERTIA*CARRY**2-gravity*travel)
            return -side*min(self.cap, max(remove/travel,-side*nominal)), self.capture+'_brake'
        torque = nominal+side*extra/PUSH_TRAVEL
        return clip(torque, self.cap), 'drive' if extra>0 else 'nominal'


@dataclass(frozen=True)
class Case:
    half: float
    boost: bool
    cap: float = .024
    lag: float = .032
    free_yaw: bool = False
    friction: float = .20
    left_loss: float = .006
    dt: float = .0005
    stations: int = 11
    brake: bool = True
    second_half: float = 0.
    step_mm: float = STEP_MM


def true_runs(mask):
    edges = np.diff(np.r_[False, mask, False].astype(int))
    return zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1))


# Trace columns. Each per-foot slice has left first, then right.
TIME, ROLL, RATE = 0, 1, 2
LOAD, GAP, SOLE_Y = slice(3,5), slice(5,7), slice(7,9)
HIP_Y, YAW, POWER, BRAKING, HIP_X = range(9,14)
SOLE_X = slice(14,16)
DRIVING, FOOT_BRAKING = 16, 17


def forward_distance(forward, lateral, yaw):
    return forward*np.cos(yaw)+lateral*np.sin(yaw)


def sole_drift(track, foot):
    y, x = track[:,SOLE_Y][:,foot], track[:,SOLE_X][:,foot]
    return float(np.max(np.abs(forward_distance(y-y[0], x-x[0], track[0,YAW]))))


def simulate(case, geometry, *, on_sample=None, on_hold=None):
    """Optional observers read pre-integration world poses and scored floor events."""
    dt = case.dt
    model = plant.build(*geometry, dt, case.stations, case.friction, 0., .00015,
                        1., 120., case.free_yaw, case.left_loss)
    data = mj.MjData(model)
    hip = model.body('hip').id
    roll = model.joint('roll').dofadr[0]
    hinges = [model.joint(s+'_foot').qposadr[0] for s in FEET]
    sites = [model.site(s+'_centre').id for s in FEET]
    bodies = [model.body(s).id for s in FEET]
    pads = [slice(model.body_geomadr[b], model.body_geomadr[b]+model.body_geomnum[b]) for b in bodies]
    force = np.zeros(6)
    pending = deque()
    controller = PitchController(case.cap, case.lag, case.step_mm, boost=case.boost, brake=case.brake)
    torque = 0.
    ramp = -math.expm1(-dt/case.lag) if case.lag > 0 else 1.
    warm = 4.16  # exactly eight common 0.52 s halves, both legs passive throughout
    schedule = [case.half,case.second_half,case.half] if case.second_half else [case.half]
    ends = warm+16*np.cumsum(schedule)
    segment = 0
    duration = ends[-1]
    rows = []
    end_arc = None
    frame_ticks = round(.025/dt)
    for tick in range(round(duration/dt)+1):
        t = tick*dt
        mj.mj_step1(model, data)
        x, v = data.qpos[roll], data.qvel[roll]
        if abs(x) >= math.asin(.045/.150):
            end_arc = t
            break
        if tick%frame_ticks == 0:
            pending.append(Frame(t, tuple(data.qpos[hinges])))
        while pending and pending[0].captured+.030 <= t+1e-10:
            controller.observe(pending.popleft())
        if t < warm:
            omega = math.pi/.52
            scale = .5*(1-math.cos(math.pi*min(1., t/1.04)))
            scale_rate = .5*math.pi/1.04*math.sin(math.pi*t/1.04) if t<1.04 else 0.
            desired = AMP*scale*math.sin(omega*t)
            rate = AMP*(scale*omega*math.cos(omega*t)+scale_rate*math.sin(omega*t))
            torque = 60*(desired-x)+.17*(rate-v)
            mode = 'warm'
        else:
            if segment+1 < len(schedule) and t >= ends[segment]-1e-10:
                segment += 1
            torque = clip(torque,case.cap)
            command, mode = controller.command(t, x, v, schedule[segment], torque)
            torque += ramp*(command-torque)
        data.qfrc_applied[roll] = torque
        # After step2 the contact forces correspond to the pre-integration pose.
        mj.mj_step2(model, data)
        if t >= warm-1e-9:
            loads = [0., 0.]
            for n in range(data.ncon):
                contact = data.contact[n]
                foot = model.geom_bodyid[contact.geom2 if contact.geom1==0 else contact.geom1]
                mj.mj_contactForce(model, data, n, force)
                loads[bodies.index(foot)] += force[0]
            gap = [1000*np.min(data.geom_xpos[p,2]-model.geom_size[p,0]) for p in pads]
            # The forward axis of a free-yaw hip is (sin(yaw),-cos(yaw)) even when rolled.
            yaw = math.atan2(-data.xmat[hip,1],data.xmat[hip,4]) if case.free_yaw else 0.
            rows.append((t, x, v, *loads, *gap, *(-1000*data.site_xpos[sites,1]),
                         -1000*data.xpos[hip,1], yaw, torque*v, float(mode.endswith('_brake')),
                         1000*data.xpos[hip,0], *(1000*data.site_xpos[sites,0]),
                         float(mode=='drive'), float(mode=='foot_brake')))
            if on_sample is not None:
                on_sample(rows[-1], model, data)
    if any(w.number for w in data.warning):
        raise RuntimeError('MuJoCo solver warning')
    a = np.array(rows).reshape(-1, FOOT_BRAKING+1)
    blocks = []
    for half,end in zip(schedule,ends):
        subset = a[(a[:,TIME] >= end-12*half-1e-9) & (a[:,TIME] <= end+1e-9)]
        block = score(subset, dt, case.step_mm, on_hold=on_hold)
        block['complete'] = end_arc is None or end_arc > float(end)
        if not block['complete']:
            block['body_mm_s'] = block['world_mm_s'] = None
        blocks.append(block)
    first = a[a[:,TIME] < warm+case.half]
    result = {**vars(case), 'left_arc_at_s': end_arc, **blocks[0]}
    if len(first):
        y, x = first[:,SOLE_Y], first[:,SOLE_X]
        separation = forward_distance(y[:,0]-y[:,1], x[:,0]-x[:,1], first[:,YAW])
        braked = np.flatnonzero(first[:,BRAKING])
        touched = np.flatnonzero(separation >= case.step_mm)
        result['first_swing'] = dict(max_lead_mm=float(separation.max()),
            at_target_ms=float((first[touched[0],TIME]-warm)*1000) if len(touched) else None,
            brake_ms=float((first[braked[0],TIME]-warm)*1000) if len(braked) else None,
            net_drive_mJ=float(np.sum(first[:,POWER]*first[:,DRIVING])*dt*1000),
            net_brake_mJ=float(np.sum(first[:,POWER]*first[:,BRAKING])*dt*1000))
        if len(touched) and touched[0]+round(.040/dt) < len(first):
            j = touched[0]
            w = first[j:j+round(.040/dt)+1]
            result['first_swing']['floor_drift_40ms_at_target_mm'] = sole_drift(w,0)
    if len(blocks)>1:
        result['blocks'] = blocks
    return result


def score(rows, dt, step_mm, *, on_hold=None):
    """Use only achieved motion. Missing events break the placement sequence."""
    if len(rows) < 2:
        return {'actual_halves': 0, 'steps': []}
    a = np.asarray(rows)
    t, roll = a[:,TIME], a[:,ROLL]
    yaw = np.unwrap(a[:,YAW])
    y, x = a[:,SOLE_Y], a[:,SOLE_X]
    gap, forces = a[:,GAP], a[:,LOAD]
    total_load = forces.sum(axis=1)
    cross = np.flatnonzero(np.diff(np.signbit(roll)))+1
    halves = []
    for start,end in zip(cross,cross[1:]):
        peak = start+int(np.argmax(abs(roll[start:end])))
        if t[end]-t[start] >= .15 and abs(roll[peak]) >= 2*RAD:
            halves.append((start,end,peak,0 if roll[peak]>0 else 1))
    steps, touches, placements, target_holds = [], [], [], []
    previous = None
    run = longest = brake_windows = effective_windows = foot_windows = 0
    short_streak = longest_short = 0
    for (start,end,peak,foot),(next_start,next_end,next_peak,other) in zip(halves, halves[1:]):
        if end!=next_start or foot==other:
            previous = None
            run = short_streak = 0
            continue
        window = slice(peak,next_peak+1)
        dominant = (forces[window,foot] > .60*total_load[window]) & (total_load[window] > .5*WEIGHT)
        load = next((peak+i for i,j in true_runs(dominant) if (j-i)*dt >= .020-1e-10),None)
        if load is None:
            previous = None
            run = short_streak = 0
        else:
            if previous is not None:
                j,old = previous
                step = forward_distance(y[load,foot]-y[j,old], x[load,foot]-x[j,old], yaw[load])
                steps.append((foot,step))
                run += 1
                longest = max(longest,run)
                short_streak = short_streak+1 if abs(step-step_mm)<=2 else 0
                longest_short = max(longest_short,short_streak)
            previous = (load,foot)
            after = min(len(a),load+round(.040/dt)+1)
            lead = forward_distance(y[load,foot]-y[load,other], x[load,foot]-x[load,other], yaw[load])
            placements.append((foot, lead, sole_drift(a[load:after],foot),
                               float(-math.copysign(1,roll[peak])*a[load,RATE]/RAD)))
            # A full-width step can be recorded even if the sole still slides.
            # At the first target crossing, freeze the floor frame and follow the
            # same material point until the 20 ms receiving-load confirmation.
            window = slice(start,load+1)
            separation = forward_distance(y[window,foot]-y[window,other],
                                          x[window,foot]-x[window,other], yaw[window])
            hits = np.flatnonzero((separation[1:] >= step_mm) & (separation[:-1] < step_mm))
            if len(hits):
                hit = start+1+hits[0]
                w = a[hit:load+round(.020/dt)]
                target_holds.append((foot,sole_drift(w,foot),(t[load]-t[hit])*1000))
                if on_hold is not None:
                    on_hold(foot, t[hit], t[load], w[-1,TIME], target_holds[-1][1])
        top = start+int(np.argmax(gap[start:end,foot]))
        if gap[top,foot] >= .15:
            hits = np.flatnonzero((gap[top:next_end,foot] <= 0) & (forces[top:next_end,foot] > .005*WEIGHT))
            if len(hits):
                hit = top+hits[0]
                after = hit+round(.040/dt)
                if after < len(a):
                    touches.append((foot,forward_distance(y[after,foot]-y[hit,foot],
                                                          x[after,foot]-x[hit,foot],yaw[hit])))
        mask = a[start:peak+1,BRAKING] > 0
        if mask.any():
            brake_windows += 1
            foot_windows += int(a[start:peak+1,FOOT_BRAKING].any())
            if a[start:peak+1,POWER][mask].sum()*dt < 0:
                effective_windows += 1
    distance = forward_distance(np.diff(a[:,HIP_Y]),np.diff(a[:,HIP_X]),yaw[:-1])
    return dict(actual_halves=len(halves), steps=steps, longest=longest, longest_short=longest_short,
                touches=touches, placements=placements,target_holds=target_holds,
                body_mm_s=distance.sum()/(t[-1]-t[0]), world_mm_s=(a[-1,HIP_Y]-a[0,HIP_Y])/(t[-1]-t[0]),
                yaw_deg=(yaw[-1]-yaw[0])/RAD, brake_windows=brake_windows, foot_triggered_windows=foot_windows,
                negative_work_windows=effective_windows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--half',type=float,nargs='+',default=[.30,.35,.37,.40,.45,.52,.60,.70])
    parser.add_argument('--cap',type=float,nargs='+',default=[.024])
    parser.add_argument('--lag',type=float,default=.032)
    parser.add_argument('--friction',type=float,default=.20)
    parser.add_argument('--step-mm',type=float,default=STEP_MM,help='forward sole lead at capture')
    parser.add_argument('--cad',type=Path,default=plant.SOURCE,help='path to the original walker assembly GLB')
    parser.add_argument('--left-loss',type=float,default=.006)
    parser.add_argument('--free-yaw',action='store_true')
    parser.add_argument('--refine',action='store_true')
    parser.add_argument('--contrast',action='store_true',help='also test overdrive with capture disabled offline')
    parser.add_argument('--change-to',type=float,default=0.,help='apply low-high-low cadence without resets')
    parser.add_argument('--workers',type=int,default=2)
    parser.add_argument('--out',type=Path,required=True)
    args = parser.parse_args()
    positive = args.half+args.cap+[args.step_mm,args.workers]
    nonnegative = [args.lag,args.change_to,args.friction,args.left_loss]
    if not all(math.isfinite(v) and v>0 for v in positive) or not all(math.isfinite(v) and v>=0 for v in nonnegative):
        parser.error('timings and torque must be positive; lag, secondary period and losses must be nonnegative')
    geometry = plant.read_cad(args.cad)
    modes = [(False,False),(True,True)]+([(True,False)] if args.contrast else [])
    cases = [Case(half,boost,cap,args.lag,args.free_yaw,args.friction,args.left_loss,
                  .00025 if args.refine else .0005,21 if args.refine else 11,brake,args.change_to,args.step_mm)
             for half in args.half for cap in args.cap for boost,brake in modes]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = list(pool.map(partial(simulate,geometry=geometry[:2]),cases))
    args.out.parent.mkdir(exist_ok=True,parents=True)
    output = {'cad_sha256':geometry[2], 'mujoco_version':mj.__version__, 'cases':results}
    args.out.write_text(json.dumps(output,indent=2,allow_nan=False),encoding='utf8')
    for r in results:
        widths = np.array([v for _,v in r['steps']])
        ok = int(np.count_nonzero(abs(widths-r['step_mm'])<=2))
        speed = f"{r['body_mm_s']:.2f} mm/s" if r.get('body_mm_s') is not None else 'incomplete'
        print(r['half'],r['boost'],r['brake'],r['cap'],speed,
              f"{ok}/{len(widths)} short steps",'short streak',r.get('longest_short',0),
              'arc exit',r['left_arc_at_s'],
              'work',r.get('negative_work_windows',0),'/',r.get('brake_windows',0),flush=True)


if __name__ == '__main__':
    main()
