"""PC-only short-step trial using the measured motor and a freely evolving roll.

Uses the existing CAD's two passive legs and flat contact surface. Fore-aft
pitch is fixed. Roll acceleration comes from a model trained on 12 recordings;
the coupling force in MuJoCo makes the CAD follow this predicted coordinate.
It is not an additional actuator available on the physical walker.
"""
import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np

import pitch_gait_energy as gait


@dataclass(frozen=True)
class Gains:
    half_period: float = .435
    target_deg: float = 8.4
    centre_deg: float = .8
    advance_s: float = .032
    roll_frequency: float = 13.
    damping_ratio: float = .92
    energy: float = .62
    foot: float = .42
    momentum: float = 5.
    heading: float = -.12


COMPARISON = Gains()
SELECTED = Gains(half_period=.458, target_deg=6.1, centre_deg=.2, advance_s=.041,
                 roll_frequency=12.2, damping_ratio=1., energy=.38, momentum=3., heading=0.)


@dataclass(frozen=True)
class Machine:
    max_rpm: float = 550.
    max_command_ma: float = 320.
    voltage: float = 7.39
    mu: float = .20
    left_loss: float = .006
    right_loss: float = 0.
    pitch_deg: float = .4
    start_roll_deg: float = .38
    geometry_offset_deg: float = -1.
    sign: int = 1
    foot_delay: float = .030
    wheel_delay: float = .005
    roll_model: str = 'with-feet'
    motor_model: str = 'history'
    dt: float = .0005
    sole_stations: int = 11
    pulse_period_s: float = 0.
    max_duty: float = 1.
    pulse_phase: float = 0.


SAMPLE = .005
TRACE_COLUMNS = ('time_s', 'roll_rad', 'roll_rate_rad_s', 'heading_right_rad',
                 'hip_forward_mm', 'hip_left_mm', 'left_load_n', 'right_load_n',
                 'left_sole_forward_mm', 'right_sole_forward_mm',
                 'left_sole_right_mm', 'right_sole_right_mm', 'wheel_model_rpm',
                 'command_ma', 'net_torque_before_limit_nm', 'body_torque_nm',
                 'left_foot_rad', 'right_foot_rad')
# Slot length and phase selected on short runs separately for each budget.
# A fraction of 1.0 is the continuous-command reference, without pulse windows.
DUTY_TRIALS = {
    .175: (.180, .25), .25: (.105, .25), .35: (.065, .75),
    .50: (.065, 0.), .65: (.085, .50), .80: (.065, .50), 1.: (0., 0.),
}
PULSE_DUTY_TRIALS = {
    .175: (.155, 0.), .25: (.065, .25), .35: (.065, .50),
    .50: (.105, 0.), .65: (.085, .75), .80: (.085, 0.), 1.: (0., 0.),
}
# Signed roll acceleration in rad/s². Motor gain uses reaction torque in mN m.
# The remaining angular variables use radians and rad/s. Whole runs held out.
WITH_FEET = (0.24919524904456966, -0.6745906501424496, 113.73155224703181,
             1.5017701633149887, 26.429805479752158, -51.72846704204309,
             13.774477325073159, 0.6841400999500921)
ROLL_ONLY = (0.14153651213781349, -1.4173640575904314, 70.23257119769639, 1.643334484747539)


def roll_acceleration(coefficients, angle, rate, feet, torque):
    gain, offset, slope, friction = coefficients[:4]
    value = (gain * torque * 1000. + offset - slope * angle
             - friction * gait.clip(rate / (8. * gait.RAD), 1.))
    if len(coefficients) == 8:
        left, right, plus_angle, plus_rate = coefficients[4:]
        value += left * feet[0] + right * feet[1]
        value += plus_angle * max(angle, 0.) + plus_rate * max(rate, 0.)
    return value


def motor_goal(command_ma, voltage):
    torque, rise = gait.bench_drive(command_ma)
    high = min(1., max(0., (abs(command_ma) - 500.) / 700.))
    voltage_scale = 1. + (voltage - 7.38) * 46.254 / 324.
    return ((torque * (1. - high) + math.copysign(.01725, command_ma) * high) * voltage_scale,
            rise * (1. - high) + .02575 * high)


def motor_interval(command_ma, voltage, previous):
    """Mean torque over this sample and electrical torque at its end."""
    goal, rise = motor_goal(command_ma, voltage)
    tau = .073 if goal * previous < 0 or abs(goal) < abs(previous) else rise
    average = goal + (previous - goal) * (tau / SAMPLE) * (-math.expm1(-SAMPLE / tau))
    end = goal + (previous - goal) * math.exp(-SAMPLE / tau)
    return average, end


class WheelHistory:
    """Two signed drive states and a speed-dependent load, fitted on 12 runs.

    The nine coefficients predict encoder acceleration in rpm/s. The returned
    reaction on the body includes coasting drag. Positive driver commands
    accelerate the positive encoder and give a positive roll reaction.
    """

    def __init__(self):
        self.positive = self.negative = 0.

    @staticmethod
    def advance(previous, target, rise):
        tau = rise if target > previous else .100
        fraction = -math.expm1(-SAMPLE/tau)
        return (previous + (target-previous)*fraction,
                target + (previous-target)*tau*fraction/SAMPLE)

    def step(self, command, encoder_rpm, voltage):
        magnitude = abs(command)
        if magnitude <= 300.:
            goal = magnitude*.83/300.
        else:
            goal = min(1., .83+(1.-.83)*(magnitude-300.)/900.)
        rise = .061 if 0. < magnitude <= 300. else .038
        self.positive, pos = self.advance(self.positive, goal if command > 0. else 0., rise)
        self.negative, neg = self.advance(self.negative, goal if command < 0. else 0., rise)
        rp = max(0., encoder_rpm/500.)
        rn = max(0., -encoder_rpm/500.)
        # Positive and negative drive, dry and viscous losses, motoring at
        # speed, and voltage relative to the 7.6 V training reference.
        terms = (pos, -neg, -min(1.,rp*25.), min(1.,rn*25.), -rp, rn,
                 -pos*rp, neg*rn, (voltage-7.6)*(pos-neg))
        coefficients = (7176.082448733852, 8118.54451043978, 103.52504179054226,
                        480.03269040768373, 1008.8650769168366, 727.8717942467505,
                        1510.064644176991, 1174.3478692279373, 707.2207903807536)
        rpm_acceleration = sum(c*f for c,f in zip(coefficients, terms))
        return gait.WHEEL_INERTIA*gait.RPM_TO_RAD_S*rpm_acceleration


class PulseWindow:
    """Send the requested fraction as a bounded constant-current pulse in each slot."""

    def __init__(self, machine):
        self.period = machine.pulse_period_s
        self.duty = machine.max_duty
        self.amplitude = machine.max_command_ma
        self.phase = machine.pulse_phase
        self.slot = -1
        self.until = 0.
        self.current = 0.
        self.remainder = 0.

    def sample(self, t, command):
        if self.period <= 0.:
            return command
        slot = math.floor(t / self.period + self.phase + 1e-10)
        if slot != self.slot:
            self.slot = slot
            width = min(.085, self.period*self.duty*abs(command)/self.amplitude)
            # Carry sub-sample time across slots. Rounding each short pulse up
            # would systematically exceed the requested electrical duty.
            allocated = width + self.remainder
            ticks = math.floor(allocated/SAMPLE + 1e-10)
            self.remainder = allocated - ticks*SAMPLE
            self.until = t + ticks*SAMPLE
            self.current = math.copysign(self.amplitude, command)
        return self.current if t < self.until-1e-10 else 0.


def requested_torque(gains, machine, t, angle, rate, heading, momentum, feet):
    """Advance known roll dynamics by the motor lag and regulate mechanical work."""
    omega = math.pi / gains.half_period
    phase = t * omega
    ramp = min(1., t)
    amplitude = gains.target_deg * gait.RAD * ramp
    centre = (gains.centre_deg + gait.clip(gains.heading * heading / gait.RAD, 2.)) * gait.RAD * ramp
    reference = centre + machine.sign * amplitude * math.sin(phase)
    reference_rate = omega * amplitude * (machine.sign * math.cos(phase))
    future_phase = phase + omega*gains.advance_s
    future_angle = centre + machine.sign*amplitude*math.sin(future_phase)
    future_rate = omega*amplitude*(machine.sign*math.cos(future_phase))
    future_accel = -omega**2*amplitude*(machine.sign*math.sin(future_phase))
    passive = roll_acceleration(WITH_FEET, future_angle, future_rate, feet, 0.)
    # Difference in kinetic and potential energy per effective roll inertia.
    # WITH_FEET is always the design model, including when testing a different plant.
    deficit = .5 * (reference_rate**2 - rate**2
                    + WITH_FEET[2]*((reference-centre)**2 - (angle-centre)**2))
    accel = (future_accel-passive + gains.roll_frequency**2*(reference-angle)
             + 2.*gains.roll_frequency*gains.damping_ratio*(reference_rate-rate))
    accel += (gains.energy * gait.clip(deficit/max(amplitude,.055), 6.)
              * gait.clip(reference_rate/.18, 1.))
    swing = 0 if reference_rate >= 0. else 1
    other = 1 - swing
    reach = gait.SOLE_ARM_MM * (feet[swing] - feet[other])
    if reach > 8. and reference_rate*rate > 0.:
        accel -= math.copysign(1., rate)*gains.foot*(reach-8.)
    return accel/(1000.*WITH_FEET[0]) + gains.momentum*momentum


def floor_steps(track):
    """Signed placements against the preceding opposite support in the local heading."""
    total = track[:, 6] + track[:, 7]
    starts = []
    for side in (0, 1):
        supported = (total > .5 * gait.WEIGHT) & (track[:, 6 + side] > .60 * total)
        starts.extend((i, side) for i, end in gait.true_runs(supported) if (end-i)*SAMPLE >= .020-1e-12)
    sequence = []
    for start in sorted(starts):
        if not sequence or start[1] != sequence[-1][1]:
            sequence.append(start)
    steps = []
    for (i, old), (j, new) in zip(sequence, sequence[1:]):
        forward = track[j, 8 + new] - track[i, 8 + old]
        right = track[j, 10 + new] - track[i, 10 + old]
        direction = .5 * (track[i, 3] + track[j, 3])
        steps.append((track[j, 0], new, float(gait.forward_distance(forward, right, direction))))
    return steps


def evaluate(a, duration):
    steps = floor_steps(a)
    widths = [[w for t, side, w in steps if t >= 1. and side == f] for f in (0, 1)]
    events = [t for t, _, _ in steps if t > 1.]
    gap = max(np.diff([min(1., a[-1, 0]), *events, a[-1, 0]]))
    medians = [float(np.median(w)) if w else None for w in widths]
    positive = [float(np.mean(np.asarray(w) > 1.)) if w else 0. for w in widths]
    inside = [float(np.mean((np.asarray(w) >= 6.) & (np.asarray(w) <= 10.))) if w else 0. for w in widths]
    progress = np.diff(np.interp([0., duration/3, 2*duration/3, duration], a[:, 0], a[:, 4]))
    forward, side = a[-1, 4], np.max(np.abs(a[:, 5]))
    turn = np.max(np.abs(a[:, 3])) / gait.RAD
    active = a[:, 0] >= 1.
    return dict(duration_s=float(a[-1, 0]), transfers=len(steps), step_median_mm=medians,
                positive_fraction=positive, target_fraction=inside, max_gap_s=float(gap),
                forward_mm=float(forward), max_lateral_mm=float(side), max_yaw_deg=float(turn),
                commanded_fraction=float(np.mean(abs(a[active, 13]) > 0.)) if np.any(active) else 0.,
                encoder_rpm_range=[float(np.min(-a[:, 12])), float(np.max(-a[:, 12]))],
                passed=bool(a[-1, 0] > duration-.01 and gap <= 1. and min(positive) >= .8
                            and min(inside) >= .5 and min(progress) > 0.
                            and side <= max(15., .2*forward) and turn <= 15.))


def run(machine, gains, duration, cad):
    m = gait.plant.build(*gait.plant.read_cad(cad)[:2], machine.dt, machine.sole_stations,
                         machine.mu, machine.pitch_deg, .00015, 1., 120., True,
                         machine.left_loss, machine.right_loss)
    d = mj.MjData(m)
    roll = m.joint('roll').dofadr[0]
    heading = m.joint('heading').dofadr[0]
    body = m.body('hip').id
    hinges = [m.joint(s+'_foot').qposadr[0] for s in gait.FEET]
    sites = [m.site(s+'_centre').id for s in gait.FEET]
    geom_side = np.full(m.ngeom, -1)
    for j, name in enumerate(gait.FEET):
        geom_side[m.geom_bodyid == m.body(name).id] = j
    angle, rate = machine.start_roll_deg * gait.RAD, 0.
    d.qpos[roll] = angle
    mj.mj_step(m, d, nstep=round(.20/machine.dt))
    origin = d.xpos[body, :2].copy()
    heading_zero = d.qpos[heading]
    wheel_abs, held_speed = d.qvel[roll], 0.
    feet = d.qpos[hinges].copy()
    held_feet = feet.copy()
    wheel_history = np.zeros(64)
    foot_history = np.tile(feet, (64, 1))
    electric = 0.
    maximum = motor_goal(machine.max_command_ma, machine.voltage)[0]
    coeffs = WITH_FEET if machine.roll_model == 'with-feet' else ROLL_ONLY
    force = np.zeros(6)
    window = PulseWindow(machine)
    history = WheelHistory() if machine.motor_model == 'history' else None
    samples = []
    for i in range(round(duration / SAMPLE)):
        t = i * SAMPLE
        if abs(angle) >= math.asin(.045/.150):
            break
        yaw = d.qpos[heading] - heading_zero
        wheel = wheel_abs - rate
        if i % 2 == 0:
            held_speed = wheel
        wheel_history[i % 64] = held_speed
        sensed = wheel_history[(i-round(machine.wheel_delay/SAMPLE)) % 64]
        if i % 5 == 0:
            held_feet = d.qpos[hinges].copy()
        foot_history[i % 64] = held_feet
        captured = i - round(machine.foot_delay / SAMPLE)
        if captured % 5 == 0:
            feet = foot_history[captured % 64].copy()
        request = requested_torque(gains, machine, t, angle, rate, yaw,
                                   gait.WHEEL_INERTIA*(sensed+rate), feet)
        command = window.sample(t, machine.max_command_ma * gait.clip(request/maximum, 1.))
        if history is None:
            average, electric = motor_interval(command, machine.voltage, electric)
            drag = .0016 * gait.clip(wheel/(30.*gait.RPM_TO_RAD_S), 1.)
            net = average + drag
        else:
            net = history.step(command, -wheel/gait.RPM_TO_RAD_S, machine.voltage)
        delivered = gait.limit_wheel_torque(net, wheel, machine.max_rpm*gait.RPM_TO_RAD_S, SAMPLE)
        wheel_abs -= delivered * SAMPLE / gait.WHEEL_INERTIA
        acceleration = roll_acceleration(coeffs, angle, rate, d.qpos[hinges], delivered)
        target = angle + machine.geometry_offset_deg*gait.RAD
        d.qfrc_applied[roll] = 60.*(target-d.qpos[roll]) + .17*(rate-d.qvel[roll])
        mj.mj_step(m, d, nstep=round(SAMPLE/machine.dt))
        loads = [0., 0.]
        for j in range(d.ncon):
            c = d.contact[j]
            side = geom_side[c.geom2 if c.geom1 == 0 else c.geom1]
            if side >= 0:
                mj.mj_contactForce(m, d, j, force)
                loads[side] += force[0]
        y, x = -1000.*(d.xpos[body, 1]-origin[1]), 1000.*(d.xpos[body, 0]-origin[0])
        cs, sn = math.cos(heading_zero), math.sin(heading_zero)
        sy, sx = -1000.*d.site_xpos[sites, 1], 1000.*d.site_xpos[sites, 0]
        samples.append((t+SAMPLE, angle, rate, yaw, y*cs+x*sn, y*sn-x*cs,
                        *loads, *(sy*cs+sx*sn), *(sx*cs-sy*sn), wheel/gait.RPM_TO_RAD_S,
                        command, net, delivered, *d.qpos[hinges]))
        angle += SAMPLE * (rate + .5*SAMPLE*acceleration)
        rate += SAMPLE * acceleration
    if any(w.number for w in d.warning):
        raise RuntimeError('MuJoCo numerical warning')
    return np.asarray(samples)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cad', type=Path, default=gait.plant.SOURCE)
    parser.add_argument('--seconds', type=float, default=30.)
    parser.add_argument('--rpm-limit', type=float, default=550.)
    parser.add_argument('--current-limit-ma', type=float,
                        help='Maximum absolute driver command (320 mA for the selected setting)')
    parser.add_argument('--duty', type=float, choices=DUTY_TRIALS, default=1.,
                        help='Maximum fraction per pulse slot. 1 allows a continuous command.')
    parser.add_argument('--reference-settings', action='store_true',
                        help='Reproduce the 8.4 degree command-budget comparison with the same law')
    parser.add_argument('--reverse', action='store_true')
    parser.add_argument('--roll-model', choices=('with-feet', 'roll-only'), default='with-feet')
    parser.add_argument('--motor', choices=('history','pulse'), default='history',
                        help='Full walking command history or the independent single-pulse calibration')
    parser.add_argument('--samples', type=Path, help='Optional local NPZ containing the simulated trace')
    args = parser.parse_args()
    gains = COMPARISON if args.reference_settings else SELECTED
    current_limit = args.current_limit_ma
    if current_limit is None:
        current_limit = 1200. if args.reference_settings else Machine.max_command_ma
    if args.seconds < 1. or args.rpm_limit <= 0. or not 0. < current_limit <= 1200.:
        parser.error('use positive rpm, a current limit up to 1200 mA, and at least one second')
    slots = DUTY_TRIALS if args.motor == 'history' else PULSE_DUTY_TRIALS
    period, phase = slots[args.duty]
    case = Machine(max_rpm=args.rpm_limit, max_command_ma=current_limit,
                   sign=-1 if args.reverse else 1,
                   roll_model=args.roll_model, motor_model=args.motor, pulse_period_s=period,
                   max_duty=args.duty, pulse_phase=phase)
    trace = run(case, gains, args.seconds, args.cad)
    if args.samples:
        np.savez_compressed(args.samples, samples=trace, columns=TRACE_COLUMNS)
    print(json.dumps(evaluate(trace, args.seconds), indent=2))
