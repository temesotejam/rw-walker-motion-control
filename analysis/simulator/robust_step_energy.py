"""One sensor-feedback law for uncertain passive feet. PC comparisons use paired plants."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path

import numpy as np

import left_support_trial as trials
import pitch_machine_run as sim


RAD = sim.gait.RAD
DT = sim.SAMPLE
I_ROLL = 1. / (1000.*sim.WITH_FEET[0])
STIFFNESS = I_ROLL * sim.WITH_FEET[2]
TARGET_MM = 8.
CURRENT_LIMIT = 800.
WORK_ANGLE = 5.*RAD
DRIVE_TORQUE = .016
RPM_LIMIT = 550.
TAPER_RPM = 95.


@dataclass(frozen=True)
class Settings:
    half_s: float = .36
    lead_s: float = .055
    peak_deg: float = 8.
    sync: float = 5.
    loss_mj: float = 1.2
    foot_mj_mm: float = .16
    yaw_mj_deg: float = .025
    memory: float = .30
    turn_timing: float = 0.


# Frozen on development seed 37211, before the independent test or disturbance runs.
FROZEN = Settings(half_s=.417, lead_s=.067, peak_deg=7.3, sync=4.6, loss_mj=1.5,
                  foot_mj_mm=.15, yaw_mj_deg=.12, memory=.19, turn_timing=-.040)

@dataclass(frozen=True)
class TransferSettings(Settings):
    start_half_s: float = .47
    yaw_share: float = .50


TRANSFER_V2 = TransferSettings(**asdict(FROZEN))


class StepEnergy:
    """Lock the energy input to the observed roll and update each side on return."""

    def __init__(self, settings, start_sign, decision_sink=None):
        self.cfg = settings
        self.decision_sink = decision_sink
        self.phase = 0. if start_sign > 0 else math.pi
        self.side = 0
        self.previous_roll = 0.
        self.reached = False
        self.peak = 0.
        self.peak_lead = 0.
        self.return_lead = None
        self.length_mm = {1: TARGET_MM, -1: TARGET_MM}
        self.correction_mj = {1: 0., -1: 0.}
        self.initial_feet = None
        self.last_capture = -1
        self.lead_mm = self.lead_rate = 0.
        self.previous_yaw = self.yaw_rate = 0.
        self.last_tick = -1
        self.adaptive = isinstance(settings,TransferSettings)
        self.nominal_half_s = settings.start_half_s if self.adaptive else settings.half_s
        self.last_phase_rate = math.pi/self.nominal_half_s
        self.cadence_fraction = self.return_work_mj = 0.
        self.cross_tick = 0
        self.completed_motion = {1:0.,-1:0.}
        self.motion_tick = {1:0,-1:0}
        self.foot_minimum = None
        self.motion_mm = 0.
        self.motion_capture_us = -1
        self.previous_foot = 0.

    def set_aligned_feet(self, left, right):
        """Use the measured pre-start aligned pose until the first accepted IMU sample."""
        if self.last_tick < 0 and math.isfinite(left) and math.isfinite(right):
            self.initial_feet = np.array((left, right), dtype=float)

    def foot_lead(self, tick, capture, feet):
        if self.initial_feet is None:
            self.initial_feet = feet.copy()
        if capture > self.last_capture:
            change = feet - self.initial_feet
            gap = sim.gait.SOLE_ARM_MM*(change[0]-change[1])
            elapsed = (capture-self.last_capture)*DT
            self.lead_rate = sim.gait.clip((gap-self.lead_mm)/elapsed, 160.) if self.last_capture >= 0 else 0.
            self.last_capture = capture
            self.lead_mm = gap
        age = min(.050, max(0., (tick-self.last_capture)*DT))
        return self.lead_mm + age*self.lead_rate

    def observe_swing(self, angle, gap, target):
        crossed = 1 if self.previous_roll <= 0. < angle else -1 if self.previous_roll >= 0. > angle else 0
        if crossed and (not self.side or (self.reached and crossed != self.side)):
            if self.side:
                side = self.side
                observed = .5*(self.peak_lead + (self.return_lead if self.return_lead is not None else side*gap))
                self.length_mm[side] += .5*(observed-self.length_mm[side])
                peak_energy = 500.*STIFFNESS*self.peak**2
                innovation = target-peak_energy
                self.correction_mj[side] = sim.gait.clip(.85*self.correction_mj[side] + self.cfg.memory*innovation, 3.)
            self.side = crossed
            self.peak = self.peak_lead = 0.
            self.return_lead = None
            self.reached = False
        if self.side:
            self.peak = max(self.peak, self.side*angle)
            self.peak_lead = max(self.peak_lead, self.side*gap)
            self.reached |= self.peak >= 1.5*RAD
            if self.side*self.previous_roll > 2.5*RAD >= self.side*angle:
                self.return_lead = self.side*gap
        self.previous_roll = angle

    def command(self, tick, capture, angle, rate, yaw, rpm, feet):
        if tick <= self.last_tick or not all(map(math.isfinite,(angle,rate,yaw,rpm,*feet))):
            return 0.
        skipped = tick-self.last_tick-1
        if skipped:
            self.phase = (self.phase+self.last_phase_rate*(skipped*DT)) % math.tau
        elapsed = (skipped+1)*DT
        cfg = self.cfg
        amplitude = cfg.peak_deg*RAD
        target = 500.*STIFFNESS*amplitude**2
        old_side = self.side
        new_image = capture>self.last_capture
        self.observe_swing(angle, self.foot_lead(tick, capture, feet), target)
        if self.adaptive:
            self.observe_transfer(tick,capture,feet,new_image,old_side)
        omega = math.pi/(self.nominal_half_s if self.adaptive else cfg.half_s)
        sine, cosine = math.sin(self.phase), math.cos(self.phase)
        # The signed phase error is linear in the observed angle and angular rate.
        phase_error = (angle*cosine - rate*sine/omega)/amplitude
        sync = cfg.sync*(cfg.half_s/self.nominal_half_s) if self.adaptive else cfg.sync
        speed = omega + sync*sim.gait.clip(phase_error, 1.)
        self.yaw_rate += (yaw-self.previous_yaw-elapsed*self.yaw_rate)/(.25+elapsed)
        self.previous_yaw = yaw
        projected_yaw = (yaw+.4*self.yaw_rate)/RAD
        # Lengthen one unloading phase and shorten the other as measured heading drifts.
        steer_timing = sim.gait.clip(cfg.turn_timing*projected_yaw, .50)
        speed *= 1.+sine*steer_timing
        push = math.cos(self.phase+speed*cfg.lead_s)
        side = 1 if push >= 0. else -1
        energy = 500.*(I_ROLL*rate**2 + STIFFNESS*angle**2)
        if self.adaptive and side*rate>0. and angle*rate>0.:
            # While adding work outward, allow for further rise during the measured drive lead.
            # Its weight falls as both feet demonstrate the target excursion and body return.
            future_angle = angle + cfg.lead_s*rate
            further_rise = 500.*STIFFNESS*(future_angle**2 - angle**2)
            energy += (1.-self.cadence_fraction)*max(0.,further_rise)
        foot_work = cfg.foot_mj_mm*sim.gait.clip(TARGET_MM-self.length_mm[side], 10.)
        yaw_work = side*cfg.yaw_mj_deg*sim.gait.clip(yaw/RAD, 35.)
        loss = cfg.loss_mj
        if self.adaptive:
            base = target-energy+loss+self.correction_mj[side]+foot_work
            late = max(0.,min(1.,(tick-self.cross_tick)*DT/cfg.start_half_s-1.))
            # During a missed return, retain the cost of crossing toward centre.
            # Braking on either side can draw at most the measured kinetic energy.
            kinetic = 500.*I_ROLL*rate**2
            floor = (cfg.loss_mj if side*angle<0. else 0.)-kinetic
            self.return_work_mj = late*max(0.,floor-base)
            loss += self.return_work_mj
            limited_yaw = sim.gait.clip(yaw_work,cfg.yaw_share*abs(base+self.return_work_mj))
            yaw_work += late*(limited_yaw-yaw_work)
        work = target-energy + loss + self.correction_mj[side] + foot_work + yaw_work
        torque = .001*work*push/WORK_ANGLE
        requested = CURRENT_LIMIT*sim.gait.clip(torque/DRIVE_TORQUE, 1.)
        direction = 1. if requested >= 0. else -1.
        room = max(0., RPM_LIMIT-direction*rpm)
        output = requested*min(1., room/TAPER_RPM)
        if self.decision_sink is not None:
            self.decision_sink((tick, capture, self.side, side, abs(torque)>DRIVE_TORQUE, bool(requested and room<TAPER_RPM),
                                angle, rate, yaw, rpm, *feet, self.phase, speed,
                                self.length_mm[side], target, energy, loss, self.correction_mj[side],
                                foot_work, yaw_work, work, CURRENT_LIMIT*(torque/DRIVE_TORQUE), requested, room, output))
        self.phase = (self.phase+speed*DT) % math.tau
        self.last_tick, self.last_phase_rate = tick, speed
        return output

    def observe_transfer(self,tick,capture,feet,new_image,old_side):
        """A completed excursion is certified by a real foot advance followed by a roll crossing."""
        cfg=self.cfg
        if old_side!=self.side:
            if old_side:
                self.completed_motion[old_side]=max(0.,min(1.,(self.motion_mm-1.)/(TARGET_MM-1.)))
                self.motion_tick[old_side]=tick
            self.cross_tick=tick
            self.motion_mm=0.
            self.foot_minimum=None
            self.motion_capture_us=-1
        capture_us=round(capture*5000)
        if self.side and new_image and self.cross_tick*5000<=capture_us<=tick*5000 and tick*5000-capture_us<=75000:
            foot=feet[0 if self.side>0 else 1]
            if self.motion_capture_us<0 or capture_us-self.motion_capture_us>75000:
                self.foot_minimum=None
            else:
                # Two consecutive raw images must support both the trough and the rise.
                trough=max(self.previous_foot,foot)
                self.foot_minimum=trough if self.foot_minimum is None else min(self.foot_minimum,trough)
                advance=min(self.previous_foot,foot)-self.foot_minimum
                self.motion_mm=max(self.motion_mm,sim.gait.SOLE_ARM_MM*advance)
            self.previous_foot=foot
            self.motion_capture_us=capture_us
        age=(tick-min(self.motion_tick.values()))*DT
        recent=max(0.,min(1.,3.-age/cfg.start_half_s))
        self.cadence_fraction=recent*min(self.completed_motion.values())
        self.nominal_half_s=cfg.start_half_s+(cfg.half_s-cfg.start_half_s)*self.cadence_fraction


@dataclass(frozen=True)
class Case:
    name: str
    machine: sim.Machine
    changes: tuple
    yaw_drift_deg_s: float
    miss_every: int


def cases(seed, count, switch=False, fine=False):
    """Stratify each unknown independently about the existing nominal; never use outcomes."""
    rng = np.random.default_rng(seed)
    columns = np.array([(rng.permutation(count)+rng.random(count))/count for _ in range(15)]).T
    sample = []
    for i, row in enumerate(2.*columns-1.):
        mu = .20+.03*row[0]
        drive, restoring = 1.+.08*row[10], 1.+.05*row[11]
        machine = replace(trials.NOMINAL, mu=mu, left_loss=.006+.0011*row[1],
                          right_heel_relief_mm=.40+.08*row[2], right_resistance_width_deg=1.8+.15*row[3],
                          geometry_offset_deg=-2.+.18*row[4], pitch_deg=.4+.12*row[5],
                          voltage=7.39+.21*row[6], foot_delay=.035+.010*row[7],
                          max_rpm=550.+30.*row[8], start_roll_deg=.55*row[9], sign=1 if i%2==0 else -1,
                          wheel_delay=.0075+.0025*row[14],
                          dt=.00025 if fine else .0005, sole_stations=21 if fine else 11)
        changes = [sim.PlantChange(0., mu, drive, restoring)]
        if switch:
            changes.append(sim.PlantChange(15., .40-mu, 2.-drive, 2.-restoring))
        sample.append(Case(f'{seed}-{i:02}', machine, tuple(changes), .065*row[12], round(19.+6.*row[13])))
    return sample


def field_cases(seed, stress=False):
    """Pair old and new policies on identical plants, without exposing plant parameters to either."""
    n = 24 if stress else 32
    result = []
    for i, case in enumerate(cases(seed, n, switch=stress)):
        m = case.machine
        changes = case.changes
        machine = replace(m, wheel_model=sim.FIELD_WHEEL_MODEL, voltage=m.voltage+(7.92-7.39),
                          roll_contact=True, camera_phase_ticks=4)
        if stress:
            # Extend previously sampled ranges and reverse friction, drive, and restoring strength at 15 s.
            changes = tuple(replace(c, friction=.20+2.*(c.friction-.20), drive_scale=1.+2.*(c.drive_scale-1.),
                                    restoring_scale=1.+2.*(c.restoring_scale-1.)) for c in changes)
            machine = replace(machine, mu=changes[0].friction, voltage=7.92+2.*(m.voltage-7.39),
                              left_loss=.006+2.*(m.left_loss-.006), start_roll_deg=2.*m.start_roll_deg,
                              foot_delay=.035+2.*(m.foot_delay-.035), camera_phase_ticks=i%5,
                              contact_height_band_m=(.00075, .0015, .003)[i%3])
        result.append(replace(case, machine=machine, changes=changes))
    return result


class Sensors:
    """Identical measurements for both policies. Neither receives the case parameters."""

    def __init__(self, case, settings, decision_sink=None):
        self.design = replace(trials.NOMINAL, sign=case.machine.sign)
        self.old = sim.ShortStepControl() if settings is None else None
        self.control = StepEnergy(settings, case.machine.sign, decision_sink) if settings is not None else None
        self.drift = case.yaw_drift_deg_s*RAD
        self.miss = case.miss_every
        self.capture = -1
        self.feet = None

    def command(self, machine, tick, captured, angle, rate, heading, momentum, feet):
        if self.feet is None:
            self.feet = feet.copy()
            if machine.camera_phase_ticks is not None and self.control is not None:
                self.control.set_aligned_feet(*self.feet)
        frame_phase = machine.camera_phase_ticks or 0
        if captured >= 0 and captured % 5 == frame_phase and (captured//5+1) % self.miss != 0:
            self.feet = feet.copy()
            self.capture = captured
        if machine.camera_phase_ticks is not None and self.capture < 0:
            return 0.
        yaw = heading + tick*DT*self.drift
        if self.old is not None:
            return self.old.command(self.design, tick, self.capture, angle, rate, yaw, momentum, self.feet)
        rpm = (rate-momentum/sim.gait.WHEEL_INERTIA)/sim.gait.RPM_TO_RAD_S
        return self.control.command(tick, self.capture, angle, rate, yaw, rpm, self.feet)


def score(trace, seconds):
    """Require a forward left and right step in the same third; count only completed pairs."""
    boundaries = np.linspace(0., seconds, 4)
    heading = .5*(trace[:-1, 3]+trace[1:, 3])
    body_segments = sim.gait.forward_distance(np.diff(trace[:, 4]), -np.diff(trace[:, 5]), heading)
    body_track = np.r_[0., np.cumsum(body_segments)]
    body_thirds = np.diff(np.interp(boundaries, trace[:, 0], body_track))
    metrics = {}
    for support_ms in (20, 80):
        criteria = sim.evaluate(trace, seconds, support_ms*.001)
        rows = trials.intervals(trace, support_ms*.001)
        counts = [0, 0, 0]
        body_pairs = [0, 0, 0]
        small_pairs = [0, 0, 0]
        small_body_pairs = [0, 0, 0]
        positive_widths = [[r['width'] for r in rows if r['side'] == side and r['width'] > 0.]
                           for side in (0, 1)]
        for left, right in zip(rows, rows[1:]):
            if left['side'] != 0 or right['side'] != 1 or min(left['width'], right['width']) <= 1.:
                continue
            block = min(2, int(3*left['start']/seconds))
            if right['time'] > boundaries[block+1]+1.e-9:
                continue
            small = max(left['width'], right['width']) <= 8.
            if min(left['hip_forward'], right['hip_forward']) > 0.:
                counts[block] += 1
                small_pairs[block] += int(small)
            times = [round(t/DT)-1 for t in (left['start'], left['time'], right['time'])]
            if np.all(np.diff(body_track[times]) > 0.):
                body_pairs[block] += 1
                small_body_pairs[block] += int(small)
        metrics[str(support_ms)] = dict(pairs=counts, body_pairs=body_pairs, gap_s=criteria['max_gap_s'],
                                       small_pairs=small_pairs, small_body_pairs=small_body_pairs,
                                       positive_step_count=[len(widths) for widths in positive_widths],
                                       over_8mm_count=[sum(1 for width in widths if width > 8.) for widths in positive_widths],
                                       width_mm=criteria['step_median_mm'], in_target=criteria['target_fraction'],
                                       full_target=criteria['passed'])
    required = 2 if seconds >= 30. else 1
    weakest = min(min(m['pairs']) for m in metrics.values())
    complete = trace[-1,0] >= seconds-.01
    forward = criteria['forward_thirds_mm']
    regular_support = complete and max(m['gap_s'] for m in metrics.values()) <= 1.
    passes = regular_support and min(forward)>=5.*seconds/30. and weakest>=required
    turns_allowed = (regular_support and min(body_thirds)>=5.*seconds/30. and
                     all(min(m['body_pairs']) >= required for m in metrics.values()))
    return dict(continued=bool(passes), continued_while_turning=bool(turns_allowed),
                continued_small_initial=bool(passes and all(min(m['small_pairs']) >= required for m in metrics.values())),
                continued_small_body=bool(turns_allowed and all(min(m['small_body_pairs']) >= required for m in metrics.values())),
                complete=bool(complete), weakest_pairs=weakest,
                forward_thirds_mm=forward, forward_mm=criteria['forward_mm'], yaw_deg=criteria['max_yaw_deg'],
                body_forward_thirds_mm=body_thirds.tolist(), lateral_mm=criteria['max_lateral_mm'],
                support=metrics, mean_command_ma=criteria['mean_abs_command_ma_2_to_14'])


def heading_lock_seconds(tick, roll, phase, requested, heading_work, total_work):
    """Longest same-lean, same-demand run across both phases with heading dominant. Break at missing ticks."""
    if not len(tick):
        return 0.
    eligible = np.isin(phase, (-1, 1)) & (abs(heading_work) > abs(total_work-heading_work))
    lean = np.sign(roll)
    demand = np.sign(requested)
    changes = (np.diff(tick) != 1) | (lean[1:] != lean[:-1]) | (demand[1:] != demand[:-1]) | (eligible[1:] != eligible[:-1])
    edges = np.flatnonzero(np.r_[True, changes, True])
    longest = max((hi-lo for lo,hi in zip(edges,edges[1:])
                   if eligible[lo] and abs(lean[lo])==1 and abs(demand[lo])==1 and np.any(phase[lo:hi]!=phase[lo])), default=0)
    return float(longest*DT)


def field_metrics(trace, decisions):
    """Compare the control failure with physical lean and floor progress in the same run."""
    roll = trace[:, 1]
    longest_lean = max((end-start for sign in (-1, 1) for start,end in sim.gait.true_runs(sign*roll > 0.)), default=0)
    first_second = trace[:, 0] <= 1.
    result = dict(longest_one_sided_lean_s=float(longest_lean*DT),
                  first_second_max_roll_deg=float(np.max(abs(roll[first_second]))/RAD),
                  first_second_max_yaw_deg=float(np.max(abs(trace[first_second, 3]))/RAD))
    rows = np.array(decisions, dtype=DECISION_DTYPE)
    first = rows['tick']*DT < 1.
    result.update(longest_heading_lock_s=heading_lock_seconds(rows['tick'], rows['roll_rad'], rows['work_side'],
                      rows['current_clipped_ma'], rows['yaw_mj'], rows['work_mj']),
                  first_second_max_register_rpm=float(np.max(abs(rows['encoder_rpm'][first]))) if np.any(first) else None)
    return result


def run_one(job):
    case, settings, secs, cad = job
    decisions = [] if case.machine.wheel_model == sim.FIELD_WHEEL_MODEL else None
    sensor = Sensors(case, settings, decisions.append if decisions is not None else None)
    trace = sim.run(case.machine, sim.SELECTED, secs, cad, controller=sensor, changes=case.changes)
    result = dict(case=case.name, settings=asdict(settings) if settings is not None else None, **score(trace, secs))
    if decisions is not None:
        result.update(start_sign=case.machine.sign, plant=sim.FIELD_WHEEL_MODEL, **field_metrics(trace, decisions))
    return result


def ranking(rows):
    # Continuation first, then shortage of useful pairs in the poorly performing trials.
    tail = max(1, math.ceil(len(rows)*.25))
    def lower(values):
        return float(np.mean(sorted(values)[:tail]))
    return (sum(r['continued'] for r in rows), sum(r['complete'] for r in rows),
            lower(r['weakest_pairs'] for r in rows), np.mean([r['weakest_pairs'] for r in rows]),
            lower(min(r['forward_thirds_mm']) for r in rows),
            -float(np.median([r['yaw_deg'] for r in rows])))


def batch(jobs, workers, out):
    with ProcessPoolExecutor(workers) as pool:
        rows = list(pool.map(run_one, jobs))
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(rows, allow_nan=False, indent=2), encoding='utf-8')
    return rows


def ordered(rows):
    groups = {}
    for row in rows:
        if row['settings'] is not None:
            key = Settings(**row['settings'])
            groups.setdefault(key, []).append(row)
    return sorted(groups, key=lambda k: ranking(groups[k]), reverse=True)


def screen_settings():
    rng = np.random.default_rng(25913)
    settings = [Settings()]
    for _ in range(47):
        settings.append(Settings(half_s=rng.uniform(.27,.48), lead_s=rng.uniform(.015,.12),
                                 peak_deg=rng.uniform(6.4,11.5), sync=rng.uniform(1.,9.),
                                 loss_mj=rng.uniform(.4,3.2), foot_mj_mm=rng.uniform(.06,.36),
                                 yaw_mj_deg=rng.uniform(-.075,.075), memory=rng.uniform(.1,.55)))
    return settings


def round_settings(k):
    return Settings(round(k.half_s, 3), round(k.lead_s, 3), round(k.peak_deg, 1),
                    round(k.sync, 1), round(k.loss_mj, 1), round(k.foot_mj_mm, 2),
                    round(k.yaw_mj_deg, 3), round(k.memory, 2))


def timing_settings(anchors):
    settings = list(anchors)
    for base in anchors:
        for timing in (-.040, -.014, .014, .040):
            for steer in (base.yaw_mj_deg, -.12, .12):
                settings.append(replace(base, yaw_mj_deg=steer, turn_timing=timing))
    return list(dict.fromkeys(settings))


def steering_settings(ranked):
    anchors = [ranked[0], next(k for k in ranked if abs(k.half_s-ranked[0].half_s) > .08)]
    settings = list(anchors)
    for base in anchors:
        for timing in (-.025, -.065, .025):
            for steer in (.18, .30, .50):
                settings.append(replace(base, yaw_mj_deg=steer, turn_timing=timing))
    return list(dict.fromkeys(settings))


DECISION_DTYPE = np.dtype([('tick', '<i4'), ('camera_tick', '<i4'), ('swing_side', 'i1'), ('work_side', 'i1'),
                           ('current_clipped', '?'), ('rpm_limited', '?')] + [(name, '<f8') for name in (
    'roll_rad', 'roll_rate_rad_s', 'right_yaw_rad', 'encoder_rpm', 'left_foot_rad', 'right_foot_rad',
    'phase_rad', 'phase_rate_rad_s', 'foot_proxy_mm', 'target_mj', 'energy_mj', 'loss_mj', 'residual_mj',
    'foot_mj', 'yaw_mj', 'work_mj', 'unclipped_ma', 'current_clipped_ma', 'wheel_room_rpm', 'output_ma')])


def check_decisions(rows, settings, start_sign, limits):
    """Replay saved sensors, then independently reconstruct current from work, phase and wheel speed."""
    expected = []
    replay = StepEnergy(settings, start_sign, expected.append)
    commands = []
    reconstructed = []
    for row in rows:
        feet = np.array([row['left_foot_rad'], row['right_foot_rad']])
        commands.append(replay.command(int(row['tick']), int(row['camera_tick']), row['roll_rad'],
                                      row['roll_rate_rad_s'], row['right_yaw_rad'], row['encoder_rpm'], feet))
        for field, value in zip(DECISION_DTYPE.names, expected.pop()):
            if row[field] != value:
                raise ValueError(f"Sensor replay disagrees on {field} at tick {row['tick']}")
        work = row['target_mj']-row['energy_mj'] + row['loss_mj'] + row['residual_mj'] + row['foot_mj'] + row['yaw_mj']
        push = math.cos(row['phase_rad'] + row['phase_rate_rad_s']*settings.lead_s)
        torque = .001*work*push/limits['work_angle_rad']
        demand = limits['current_ma']*(torque/limits['torque_nm'])
        current = np.clip(demand, -limits['current_ma'], limits['current_ma'])
        direction = 1 if current >= 0. else -1
        room = max(0., limits['rpm']-direction*row['encoder_rpm'])
        if (work != row['work_mj'] or demand != row['unclipped_ma'] or current != row['current_clipped_ma'] or
                (1 if push >= 0. else -1) != row['work_side'] or
                bool(abs(torque)>limits['torque_nm']) != row['current_clipped'] or
                bool(current and room<limits['taper_rpm']) != row['rpm_limited'] or room != row['wheel_room_rpm']):
            raise ValueError(f"Inconsistent work or limiting decision at tick {row['tick']}")
        reconstructed.append(current*min(1., room/limits['taper_rpm']))
    return dict(sensor_replay_max_error_ma=float(np.max(abs(commands-rows['output_ma']))),
                work_replay_max_error_ma=float(np.max(abs(reconstructed-rows['output_ma']))))


def swing_intervals(rows, dt):
    """Keep initial waiting and unfinished swings, including a whole run without any crossing."""
    boundaries = np.r_[0, np.flatnonzero(np.diff(rows['swing_side']))+1, len(rows)]
    intervals = []
    for lo, hi in zip(boundaries, boundaries[1:]):
        chunk = rows[lo:hi]
        intervals.append(dict(start_s=float(chunk['tick'][0]*dt), end_s=float((chunk['tick'][-1]+1)*dt),
                              swing_side=int(chunk['swing_side'][0]), ended_by_crossing=bool(hi<len(rows)),
                              current_limited_ticks=int(chunk['current_clipped'].sum()),
                              rpm_limited_ticks=int(chunk['rpm_limited'].sum()),
                              no_image_ticks=int((chunk['camera_tick']<0).sum())))
    return intervals


def audit_one(directory, cad):
    case = cases(63069, 12, switch=True)[0]
    limits = dict(current_ma=CURRENT_LIMIT, torque_nm=DRIVE_TORQUE, work_angle_rad=WORK_ANGLE,
                  rpm=RPM_LIMIT, taper_rpm=TAPER_RPM)
    rows = []
    def run(sink):
        return sim.run(case.machine, sim.SELECTED, 30., cad, controller=Sensors(case, FROZEN, sink), changes=case.changes)
    plain, recorded = run(None), run(rows.append)
    directory.mkdir(parents=True, exist_ok=True)
    archive = directory/'decisions.npz'
    np.savez_compressed(archive, decisions=np.array(rows, dtype=DECISION_DTYPE), settings=json.dumps(asdict(FROZEN)),
                        limits=json.dumps(limits), start_sign=case.machine.sign, sample_s=DT, case=case.name)
    with np.load(archive, allow_pickle=False) as saved:
        data = saved['decisions']
        errors = check_decisions(data, Settings(**json.loads(saved['settings'].item())),
                                 int(saved['start_sign']), json.loads(saved['limits'].item()))
    if (plain.shape != (round(30./DT), len(sim.TRACE_COLUMNS)) or plain.tobytes() != recorded.tobytes() or
            data['output_ma'].tobytes() != recorded[:,13].tobytes()):
        raise AssertionError('Decision recording changed a command or the closed-loop trace')
    if max(errors.values())>1e-9 or not np.array_equal(data['tick'], np.arange(len(plain))):
        raise AssertionError('Decision replay lost a command or tick')
    ages = (data['tick']-data['camera_tick'])*DT
    summary = dict(case=case.name, rows=len(data), trace_columns=recorded.shape[1], sample_s=DT,
                   trace_identical=True, applied_command_identical=True, **errors, archive_bytes=archive.stat().st_size,
                   current_limited_ticks=int(data['current_clipped'].sum()), rpm_limited_ticks=int(data['rpm_limited'].sum()),
                   missing_image_ticks=int((data['camera_tick']<0).sum()),
                   max_valid_camera_age_ms=float(1000.*ages[data['camera_tick']>=0].max()),
                   change_s=[change.at_s for change in case.changes], intervals=swing_intervals(data, DT))
    (directory/'audit.json').write_text(json.dumps(summary, indent=2, allow_nan=False), encoding='utf-8')
    print(len(data), 'decisions;', errors, 'trace identical')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', nargs='?', default='field',
                        choices=('field','field-stress','screen','design','timing','steering','check','switch','steady','coarse','fine','validation','audit'),
                        help='Default: compare the two deployed controllers on the field-calibrated plant; other stages reproduce the earlier study.')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--from-results', type=Path)
    parser.add_argument('--workers', type=int, default=5)
    parser.add_argument('--field-seed', type=int, help='Override the fixed seed of the paired field study.')
    parser.add_argument('--reverse-field-start', action='store_true',
                        help='Repeat the field study with the opposite start on each identical physical condition.')
    parser.add_argument('--cad', type=Path, default=sim.gait.plant.SOURCE)
    args = parser.parse_args()
    if args.workers < 1:
        parser.error('at least one worker is required')
    if args.reverse_field_start and args.stage not in ('field', 'field-stress'):
        parser.error('--reverse-field-start applies to the field studies')
    if args.stage in ('field','field-stress'):
        stress = args.stage == 'field-stress'
        seed = args.field_seed if args.field_seed is not None else (716043 if stress else 20261208)
        plants = field_cases(seed, stress)
        if args.reverse_field_start:
            plants = [replace(c, machine=replace(c.machine, sign=-c.machine.sign)) for c in plants]
        batch([(p, k, 30., args.cad) for p in plants for k in (FROZEN, TRANSFER_V2)], args.workers, args.out)
        return
    if args.stage == 'audit':
        audit_one(args.out, args.cad)
        return
    if args.stage in ('design','timing','steering') and not args.from_results:
        parser.error('this development stage needs --from-results from the preceding stage')
    development = cases(37211, 10)
    if args.stage == 'screen':
        plants, policies, secs = development[:5], [None, *screen_settings()], 12.
    elif args.stage == 'design':
        policies = [None, *[round_settings(k) for k in ordered(json.loads(
            args.from_results.read_text(encoding='utf-8')))[:7]]]
        plants, secs = development, 30.
    elif args.stage == 'timing':
        anchors = ordered(json.loads(args.from_results.read_text(encoding='utf-8')))[:3]
        plants, policies, secs = development, timing_settings(anchors), 30.
    elif args.stage == 'steering':
        ranked = ordered(json.loads(args.from_results.read_text(encoding='utf-8')))
        plants, policies, secs = development, steering_settings(ranked), 30.
    else:
        policies, secs = [None, FROZEN], 30.
        suites = dict(check=cases(91673, 32), steady=cases(63069, 12), switch=cases(63069, 12, switch=True),
                      coarse=cases(72837, 8), fine=cases(72837, 8, fine=True))
        if args.stage == 'validation':
            for label, group in suites.items():
                jobs = [(p, k, secs, args.cad) for k in policies for p in group]
                batch(jobs, args.workers, args.out / (label+'.json'))
                print(label, len(jobs), 'runs', flush=True)
            return
        plants = suites[args.stage]
    jobs = [(p, k, secs, args.cad) for k in policies for p in plants]
    rows = batch(jobs, args.workers, args.out)
    print(len(rows), 'runs;', len(plants), 'plants for each control law')


if __name__ == '__main__':
    main()
