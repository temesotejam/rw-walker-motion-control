"""PC experiment on available wheel work before left support, using the walking CAD.

The intervention reads the delayed foot camera, body IMU, and wheel encoder.
Forces, sole positions and hip position are used only to score a completed run.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import json
import math
from pathlib import Path

import numpy as np

import pitch_machine_run as sim


RAD = sim.gait.RAD
DT = sim.SAMPLE
CAMERA_FIT = sim.Machine(max_command_ma=800., right_neutral_resistance=True,
                         geometry_offset_deg=-2.)
NOMINAL = replace(CAMERA_FIT, right_heel_relief_mm=.4, right_resistance_width_deg=1.8)
# The four development and thirteen evaluation plants from the foot-return study.
DEVELOPMENT = {
    'load': NOMINAL, 'release': CAMERA_FIT,
    'other': replace(CAMERA_FIT, right_neutral_resistance=False, geometry_offset_deg=-1.),
    'angle': replace(NOMINAL, geometry_offset_deg=-1.7),
}
EVALUATION = {
    'reverse': replace(NOMINAL, sign=-1),
    'floor': replace(NOMINAL, mu=.25, left_loss=.0045),
    'low-friction': replace(NOMINAL, mu=.15, left_loss=.0075),
    'mismatch': replace(CAMERA_FIT, right_neutral_resistance=False),
    'heel': replace(NOMINAL, right_heel_relief_mm=.8, right_resistance_width_deg=2.3),
    'lag': replace(NOMINAL, foot_delay=.045, wheel_delay=.010),
    'oldreverse': replace(CAMERA_FIT, sign=-1),
    'side_tilt': replace(NOMINAL, geometry_offset_deg=-2.18, pitch_deg=.28),
    'slick': replace(NOMINAL, right_heel_relief_mm=.30, right_resistance_width_deg=1.65, mu=.17),
    'sticky': replace(NOMINAL, right_heel_relief_mm=.50, right_resistance_width_deg=1.95, mu=.23),
    'asym': replace(NOMINAL, left_loss=.007, sign=-1),
    'rollbias': replace(NOMINAL, geometry_offset_deg=-1.85, foot_delay=.035),
    'battery': replace(NOMINAL, voltage=7.05, start_roll_deg=-.20),
}
# Paired variations at intermediate values and with a tighter wheel limit.
STRESS = {
    'less-grip': replace(NOMINAL, mu=.175, voltage=7.24),
    'more-grip': replace(NOMINAL, mu=.225, left_loss=.0065),
    'earlier-camera': replace(NOMINAL, foot_delay=.025, start_roll_deg=-.10),
    'later-camera': replace(NOMINAL, foot_delay=.050, geometry_offset_deg=-1.9),
    'less-wheel-room': replace(NOMINAL, max_rpm=490., voltage=7.18),
    'opposite-start': replace(NOMINAL, sign=-1, pitch_deg=.30, geometry_offset_deg=-2.08),
    'heel-lower': replace(NOMINAL, right_heel_relief_mm=.34, left_loss=.00525),
    'heel-higher': replace(NOMINAL, right_heel_relief_mm=.48, right_resistance_width_deg=1.9),
}


class RightLean(sim.ShortStepControl):
    """Reserve positive wheel momentum on the approach and briefly delay the return."""

    def __init__(self, hold_ms, reserve_rpm, only_episode=None):
        super().__init__()
        self.hold_s = hold_ms / 1000.
        self.reserve = reserve_rpm
        self.only_episode = only_episode
        self.episode = 0
        self.armed = False
        self.in_left_lean = False
        self.until = 0.
        self.arms = []
        self.starts = []
        self.held_ticks = 0
        self.reserved_ticks = 0

    def command(self, machine, tick, capture, angle, rate, heading, momentum, feet):
        base = super().command(machine, tick, capture, angle, rate, heading, momentum, feet)
        now = tick * DT
        # Arm at most once per excursion from left to right, including reverse starts.
        if angle < -2.*RAD:
            if not self.in_left_lean:
                self.episode += 1
                self.armed = self.only_episode in (None, self.episode)
                self.arms.append((self.episode, tick))
            self.in_left_lean = True
        elif angle > 0.:
            self.in_left_lean = False
        cap = min(machine.max_command_ma, 700. + 100.*self.blend)
        rpm = (rate - momentum/sim.gait.WHEEL_INERTIA) / sim.gait.RPM_TO_RAD_S
        foot_delta = feet - self.initial_feet
        lead_mm = sim.gait.SOLE_ARM_MM * (foot_delta[0] - foot_delta[1])
        if self.armed and angle >= 2.5*RAD and rate <= 20.*RAD:
            self.armed = False
            self.starts.append((self.episode, now))
            if lead_mm < 8.:
                self.until = now + self.hold_s
        if lead_mm >= 8. or angle <= 0.:
            self.until = 0.
        if now < self.until - 1.e-10:
            self.held_ticks += 1
            # Pause the baseline clock, then resume its original waveform.
            omega = math.pi / (.43 + self.blend*(.356-.43))
            self.phase_offset -= DT * omega
            target = 8.*RAD
            effective_inertia = 1. / (1000.*sim.WITH_FEET[0])
            stiffness = effective_inertia * sim.WITH_FEET[2]
            # First-order potential-energy deficit about the 8-degree reference.
            work = stiffness * target * (target-angle)
            passive = sim.roll_acceleration(sim.WITH_FEET, target, 0., feet, 0.)
            torque = (work/(4.*RAD) - effective_inertia*passive
                      - effective_inertia*sim.SELECTED.roll_frequency*rate)
            maximum = sim.motor_goal(cap, machine.voltage)[0]
            direction = 1. if torque >= 0. else -1.
            room = max(0., machine.max_rpm - direction*rpm)
            return cap * sim.gait.clip(torque/maximum, 1.) * min(1., room/140.)
        if self.reserve and self.armed and rate > 0. and base > 0.:
            room = max(0., machine.max_rpm - self.reserve - rpm)
            limited = min(base, cap*min(1., room/140.))
            self.reserved_ticks += int(limited < base-1.e-8)
            return limited
        return base


def intervals(trace, support_s):
    """Include work actually delivered, and displacement along the initial heading."""
    placements = sim.floor_placements(trace, support_s)
    total = trace[:, 6] + trace[:, 7]
    rows = []
    for old, new in zip(placements, placements[1:]):
        t, side, width, separation, travel = new
        if old[0] < 1.:
            continue
        i, j = (round(point[0]/DT)-1 for point in (old, new))
        segment = trace[i:j]
        light = (total[i:j] > .5*sim.gait.WEIGHT) & (segment[:, 6+side] < .20*total[i:j])
        angle = segment[:, 1] * (1. if side == 0 else -1.)
        work = 1000.*segment[:, 15]*np.diff(trace[i:j+1, 1])
        outward = (1. if side == 0 else -1.) * np.diff(trace[i:j+1, 1]) > 0.
        rows.append(dict(start=old[0], time=t, side=side, width=width, separation=separation, old_sole=travel,
                         heading_deg=trace[j, 3]/RAD, turn_deg=(trace[j, 3]-trace[i, 3])/RAD,
                         max_heading_deg=np.max(abs(trace[i:j+1, 3]))/RAD,
                         hip_forward=trace[j, 4]-trace[i, 4],
                         lean_ms=1000.*DT*np.count_nonzero(angle >= 4.*RAD),
                         light_ms=1000.*DT*np.count_nonzero(light),
                         outward_work_mj=float(np.maximum(0., work[light & outward]).sum())))
    return rows


def summarize_intervals(rows):
    left = [r for r in rows if r['side'] == 0]
    pairs = [(a, b) for a, b in zip(rows, rows[1:]) if a['side'] == 0 and b['side'] == 1]
    def advancing(a, b):
        return bool(min(a['width'], b['width']) > 1. and min(a['hip_forward'], b['hip_forward']) > 0.)
    return dict(left_intervals=len(left), pairs=len(pairs),
                forward_pairs=sum(advancing(a, b) for a, b in pairs),
                target_pairs=sum(advancing(a, b) and all(6. <= s['width'] <= 10. for s in (a, b))
                                 for a, b in pairs),
                left_mean={key:float(np.mean([r[key] for r in left])) if left else None
                           for key in ('lean_ms', 'light_ms', 'outward_work_mj', 'separation', 'old_sole')})


def simulate(job):
    name, machine, hold, reserve, seconds, cad, save_trace = job
    ctrl = RightLean(hold, reserve)
    a = sim.run(machine, sim.SELECTED, seconds, cad, controller=ctrl)
    result = score_trace(a, machine, seconds)
    result.update(plant=name, hold_ms=hold, reserve_rpm=reserve,
                  gates=len(ctrl.starts), held_s=ctrl.held_ticks*DT, reserved_s=ctrl.reserved_ticks*DT)
    if save_trace:
        np.savez_compressed(save_trace, samples=a, columns=sim.TRACE_COLUMNS)
    return result


def score_trace(a, machine, seconds):
    if np.max(abs(a[:, 13])) > machine.max_command_ma + 1.e-7:
        raise AssertionError('driver command exceeded the common limit')
    return dict(seconds=seconds, ordinary=sim.evaluate(a, seconds), sustained=sim.evaluate(a, seconds, .080),
                intervals_20=summarize_intervals(intervals(a, .020)),
                intervals_80=summarize_intervals(intervals(a, .080)))


class EnergyReferenceOffset:
    """Shift peak energies and widen the right lean without pausing the gait clock."""

    def __init__(self, shift_deg, shoulder_deg):
        self.shift = shift_deg*RAD
        self.shoulder = shoulder_deg*RAD

    def __call__(self, time, phase, omega):
        # Common start for every trial; smooth one-second engagement after 6 s.
        u = min(1., max(0., time-6.))
        blend = u**3 * (10. - 15.*u + 6.*u*u)
        blend_rate = 30.*u*u*(1.-u)**2
        blend_accel = 60.*u*(1.-u)*(1.-2.*u)
        offset = self.shift + self.shoulder*math.cos(phase)**2
        rate = -self.shoulder*omega*math.sin(2.*phase)
        accel = -2.*self.shoulder*omega**2*math.cos(2.*phase)
        return (blend*offset, blend*rate + blend_rate*offset,
                blend*accel + 2.*blend_rate*rate + blend_accel*offset)


def simulate_profile(job):
    name, machine, shift, shoulder, seconds, cad, save_trace = job
    offset = EnergyReferenceOffset(shift, shoulder) if shift or shoulder else None
    a = sim.run(machine, sim.SELECTED, seconds, cad, controller=sim.ShortStepControl(offset))
    result = score_trace(a, machine, seconds)
    result.update(plant=name, shift_deg=shift, shoulder_deg=shoulder)
    if save_trace:
        np.savez_compressed(save_trace, samples=a, columns=sim.TRACE_COLUMNS)
    return result


def ablations(hold, reserve):
    return list(dict.fromkeys([(0, 0), (hold, 0), (0, reserve), (hold, reserve)]))


def select_combined(screen, profile=False):
    """Choose solely on the four development plants. Use the unchanged walk criteria."""
    groups = {}
    for row in screen:
        key = (row['shift_deg'], row['shoulder_deg']) if profile else (row['hold_ms'], row['reserve_rpm'])
        eligible = min(key) >= 0 and max(key) > 0 if profile else min(key) > 0
        if eligible:
            groups.setdefault(key, []).append(row)
    def order(item):
        params, rows = item
        assert {r['plant'] for r in rows} == set(DEVELOPMENT)
        scores = [r['ordinary'] for r in rows]
        pairs = [r['intervals_80'] for r in rows]
        return (sum(s['passed'] for s in scores),
                sum(s['duration_s'] >= r['seconds']-.01 for r, s in zip(rows, scores)),
                np.mean([min(s['target_fraction']) for s in scores]),
                np.mean([p['forward_pairs']/max(1, p['pairs']) for p in pairs]),
                -np.mean([s['max_yaw_deg'] for s in scores]), -params[0], -params[1])
    return max(groups.items(), key=order)[0]


def following_pair(rows, trigger):
    """Match the first sustained left support after the trigger and the following right."""
    for a, b in zip(rows, rows[1:]):
        if a['time'] > trigger+.40:
            break
        if a['side'] == 0 and trigger <= a['time'] and b['side'] == 1 and b['time']-a['time'] <= .85:
            return a, b
    return None


def single_intervention(job):
    episode, arm_tick, original, base_pair, hold, reserve, cad = job
    runner = RightLean(hold, reserve, only_episode=episode)
    duration = base_pair[1]['time'] + .95
    track = sim.run(NOMINAL, sim.SELECTED, duration, cad, controller=runner)
    if not np.array_equal(track[:arm_tick], original[:arm_tick]):
        raise AssertionError('different state before intervention')
    trigger = dict(runner.starts).get(episode)
    pair = following_pair(intervals(track, .080), trigger) if trigger is not None else None
    return dict(episode=episode, identical_before_s=arm_tick*DT, trigger_s=trigger,
                baseline=base_pair, changed=pair)


def holding_torque(trace, machine):
    """Static holding demand at the observed right-crest foot poses, in mN m."""
    peaks = np.flatnonzero((trace[:-1, 0] > 1.) & (trace[:-1, 1] > 2.5*RAD) &
                           (trace[:-1, 2] > 0.) & (trace[1:, 2] <= 0.))
    motor = sim.WheelHistory(correct_moderate=True)
    for _ in range(400):  # 2 s at maximum positive command, before evaluating one 5 ms interval
        motor.step(machine.max_command_ma, 0., machine.voltage)
    state = motor.positive
    def available(rpm):
        motor.positive, motor.negative = state, 0.
        net = motor.step(machine.max_command_ma, rpm, machine.voltage)
        return 1000.*sim.gait.limit_wheel_torque(net, -rpm*sim.gait.RPM_TO_RAD_S,
                                                 machine.max_rpm*sim.gait.RPM_TO_RAD_S, DT)
    envelope = max(available(rpm) for rpm in np.linspace(-machine.max_rpm, machine.max_rpm, 2201))
    need = {}
    for degrees in (4., 6., 8.):
        demand = [-sim.roll_acceleration(sim.WITH_FEET, degrees*RAD, 0., trace[i, 16:18], 0.)
                  /sim.WITH_FEET[0] for i in peaks]
        need[degrees] = dict(min=min(demand), median=float(np.median(demand)), max=max(demand))
    return dict(peaks=len(peaks), required_mnm=need, best_available_mnm=envelope,
                available_at_peaks_median_mnm=float(np.median([available(-trace[i, 12]) for i in peaks])))


def mechanics(job):
    name, machine, cad, output = job
    a = sim.run(machine, sim.SELECTED, 30., cad, short_step=True)
    result = dict(plant=name, intervals_80=intervals(a, .080))
    if name == 'load':
        result['static_at_peaks'] = holding_torque(a, machine)
    if output is not None:
        result.update(intervals_20=intervals(a, .020), ordinary=sim.evaluate(a, 30.))
        if name.endswith('-original'):
            np.savez_compressed(output.with_name(name+'.npz'), samples=a, columns=sim.TRACE_COLUMNS)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('screen', 'check', 'resolution', 'single',
                                         'stress', 'mechanics', 'contact-check'))
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--cad', type=Path, default=sim.gait.plant.SOURCE)
    parser.add_argument('--hold-ms', type=int, default=80)
    parser.add_argument('--reserve-rpm', type=int, default=240)
    parser.add_argument('--selection', type=Path, help='Select combined settings from the development screen')
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--profile', action='store_true', help='Keep cadence and adjust the target before handover')
    parser.add_argument('--offset', type=float, nargs=2, metavar=('SHIFT_DEG', 'SHOULDER_DEG'),
                        help='A fixed pair of reference offsets and their two isolated effects')
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    if args.stage in ('mechanics', 'contact-check'):
        if args.stage == 'mechanics':
            plants = dict(load=NOMINAL, **EVALUATION, **STRESS)
            output = None
        else:
            plants = {}
            for name, case in [('heel-lower', STRESS['heel-lower']), ('oldreverse', EVALUATION['oldreverse'])]:
                for tag, step, stations in [('original', .0005, 11), ('time', .00025, 11),
                                            ('mesh', .0005, 21), ('both', .00025, 21)]:
                    plants[f'{name}-{tag}'] = replace(case, dt=step, sole_stations=stations)
            output = args.out
        with ProcessPoolExecutor(args.workers) as pool:
            rows = list(pool.map(mechanics, [(k, p, args.cad, output) for k, p in plants.items()]))
        args.out.write_text(json.dumps(rows, allow_nan=False, indent=2), encoding='utf-8')
        print(f'{len(rows)} baseline contact histories')
        return
    if args.profile and args.stage != 'screen' and not (args.selection or args.offset):
        parser.error('supply --selection from the profile screen or --offset')
    if args.offset and (not args.profile or args.selection):
        parser.error('--offset requires --profile and cannot be used with --selection')
    if args.profile and args.stage == 'single':
        parser.error('single-event matching is for the event-triggered hold')
    hold, reserve = (select_combined(json.loads(args.selection.read_text(encoding='utf-8')), args.profile)
                     if args.selection else (args.hold_ms, args.reserve_rpm))
    if args.offset:
        hold, reserve = args.offset
    params = ablations(hold, reserve)
    seconds = 30.
    if args.stage == 'screen':
        params = [(h, r) for h in (0, 40, 80, 120, 160) for r in (0, 120, 240, 360)]
        if args.profile:
            params = [(b, d) for b in (0., 1., 2., 3., 4.) for d in (0., 1.5, 3., 4.5)]
            params.extend([(-2., 0.), (0., -3.)])
        plants, seconds = DEVELOPMENT, 16.
    elif args.stage == 'check':
        plants = dict(DEVELOPMENT, **EVALUATION)
    elif args.stage == 'stress':
        plants = STRESS
    elif args.stage == 'single':
        baseline = RightLean(0, 0)
        trace = sim.run(NOMINAL, sim.SELECTED, seconds, args.cad, controller=baseline)
        contacts = intervals(trace, .080)
        jobs = []
        for episode, trigger in baseline.starts:
            if not 6. <= trigger < 16.:
                continue
            pair = following_pair(contacts, trigger)
            if pair is not None:
                arm = dict(baseline.arms)[episode]
                jobs.append((episode, arm, trace[:arm], pair, hold, reserve, args.cad))
        with ProcessPoolExecutor(args.workers) as pool:
            rows = list(pool.map(single_intervention, jobs))
        args.out.write_text(json.dumps(rows, allow_nan=False, indent=2), encoding='utf-8')
        print(f'{len(rows)} same-state left/right pairs, hold {hold} ms, reserve {reserve} rpm')
        return
    else:
        plants = {'time': replace(NOMINAL, dt=.00025),
                  'mesh': replace(NOMINAL, sole_stations=21),
                  'both': replace(NOMINAL, dt=.00025, sole_stations=21)}
    prefix = 'profile' if args.profile else 'load'
    jobs = [(k, p, h, r, seconds, args.cad,
             args.out.with_name(f'{prefix}-h{h}-r{r}.npz') if args.stage == 'check' and k == 'load' else None)
            for k, p in plants.items() for h, r in params]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(simulate_profile if args.profile else simulate, jobs))
    args.out.write_text(json.dumps(rows, allow_nan=False, indent=2), encoding='utf-8')
    print(f'{len(rows)} paired-condition runs written to {args.out}')


if __name__ == '__main__':
    main()
