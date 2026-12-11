"""PC-only short-step trial using the measured motor and a freely evolving roll.

Uses the existing CAD's two passive legs and flat contact surface. Fore-aft
pitch is fixed by default; an optional passive joint allows tipping. Roll acceleration comes from a model trained on 12 recordings;
the coupling force in MuJoCo makes the CAD follow this predicted coordinate.
It is not an additional actuator available on the physical walker.
"""
import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Optional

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
FIELD_WHEEL_MODEL = 'field-20261207'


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
    motor_model: str = 'corrected'
    dt: float = .0005
    sole_stations: int = 11
    pulse_period_s: float = 0.
    max_duty: float = 1.
    pulse_phase: float = 0.
    right_neutral_resistance: bool = False
    right_heel_relief_mm: float = 0.
    right_resistance_width_deg: float = 1.5
    wheel_model: str = 'legacy'
    camera_phase_ticks: Optional[int] = None  # First exposure on the 5-tick frame clock; None replays preloaded images.
    roll_contact: bool = False
    contact_height_band_m: float = .0015  # Effective pad-height tolerance, identified on twelve older runs.
    free_pitch: bool = False  # Allow the torso to tip about its fore-aft pitch joint.
    sagittal_com_mm: float = 0.  # Whole-assembly COM along CAD +Y (rear) relative to the leg axis.
    bearing_arm_mm: float = 0.   # Effective load-dependent hinge friction torque per N (mm).
    unloaded_hinge_fraction: float = 1.  # Fraction of neutral friction remaining with the foot in the air.
    bearing_viscous_m_s: float = 0.  # Passive viscous loss per N of ground load, N m s / (rad N).
    rear_clearance_deg: Optional[float] = None  # Effective backward leg clearance between arm and housing.
    sole_contact_time_s: float = .003  # Compliant normal-contact time constant for both soles.
    forward_stop_deg: Optional[float] = None  # Physical forward stop on both passive legs.
    rocker_transition_deg: Optional[float] = None  # Body roll where the single-sole restoring slope takes over.
    lateral_com_mm: float = 0.  # Whole-machine CAD +X (right) offset from its nominal lateral COM.
    sole_height_difference_mm: float = 0.  # Differential contact-face thickness, right minus left.
    rear_contact_retreat_mm: float = 0.  # Exclude a rear strip from the effective contact surface.
    swap_hinge_friction: bool = False  # Swap just the left/right dry-friction laws in a sensitivity trial.
    static_support_arm_mm: Optional[float] = None  # Sensitivity hypothesis: body motion releases the resisting moment.


@dataclass(frozen=True)
class PlantChange:
    """Unobserved plant parameters applied at a sample boundary, with no state reset."""

    at_s: float
    friction: float
    drive_scale: float = 1.
    restoring_scale: float = 1.


SAMPLE = .005
SOLE_RADIUS_M = .150
COM_HEIGHT_M = .120
ARC_END_RAD = math.asin(.045/SOLE_RADIUS_M)  # End of the curved surface, measured from its circle centre.
EDGE_MODEL_LIMIT_RAD = math.radians(30.)  # The feet-only model cannot simulate a torso impact.
TRACE_COLUMNS = ('time_s', 'roll_rad', 'roll_rate_rad_s', 'heading_right_rad',
                 'hip_forward_mm', 'hip_left_mm', 'left_load_n', 'right_load_n',
                 'left_sole_forward_mm', 'right_sole_forward_mm',
                 'left_sole_right_mm', 'right_sole_right_mm', 'wheel_model_rpm',
                 'command_ma', 'net_torque_before_limit_nm', 'body_torque_nm',
                 'left_foot_rad', 'right_foot_rad')
FREE_PITCH_COLUMNS = TRACE_COLUMNS + ('body_pitch_rad', 'body_pitch_rate_rad_s')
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


def roll_acceleration(coefficients, angle, rate, feet, torque, rocker_transition_rad=None, geometry_offset_rad=0.):
    gain, offset, slope, friction = coefficients[:4]
    value = (gain * torque * 1000. + offset - slope * angle
             - friction * gait.clip(rate / (8. * gait.RAD), 1.))
    if len(coefficients) == 8:
        left, right, plus_angle, plus_rate = coefficients[4:]
        value += left * feet[0] + right * feet[1]
        value += plus_angle * max(angle, 0.) + plus_rate * max(rate, 0.)
    if rocker_transition_rad is not None and abs(angle) > rocker_transition_rad:
        # Keep torque continuous on both sides. For a round sole the gravity
        # stiffness is mg(R-h), using the plant's 150 mm radius and 120 mm COM
        # height. The empirical near-centre fit has two different slopes.
        near_slope = slope - (coefficients[6] if angle > 0. and len(coefficients) == 8 else 0.)
        far_slope = 1000. * gain * gait.WEIGHT * (SOLE_RADIUS_M - COM_HEIGHT_M)
        value += (near_slope - far_slope) * (angle - math.copysign(rocker_transition_rad, angle))
    if rocker_transition_rad is not None:
        physical_angle = angle + geometry_offset_rad
        beyond = abs(physical_angle) - ARC_END_RAD
        if beyond > 0.:
            # Relative to an unbounded circle the finite outer edge moves the
            # support inward by R sin(beyond). Gravity can still restore here.
            edge_acceleration = 1000. * gain * gait.WEIGHT * SOLE_RADIUS_M * math.sin(beyond)
            value += math.copysign(edge_acceleration, physical_angle)
    return value


class RollContact:
    """Low-speed holding moment from two nearly co-height sole contacts on a flat floor."""

    moving_rate = 8.*gait.RAD  # Existing roll fit's transition to sliding friction.

    def __init__(self, model, machine):
        self.height_band_m = machine.contact_height_band_m
        self.support_arm_mm = machine.static_support_arm_mm
        if self.support_arm_mm is not None and (not math.isfinite(self.support_arm_mm) or self.support_arm_mm<0.):
            raise ValueError('Static support arm must be finite and nonnegative')
        if self.height_band_m <= 0.:
            raise ValueError('Contact height tolerance must be positive')
        self.pads = tuple(model.geom_pos[model.geom_bodyid == model.body(side).id].T.copy()
                          for side in gait.FEET)
        self.offset = machine.geometry_offset_deg*gait.RAD
        self.pitch = machine.pitch_deg*gait.RAD

    def support_moment_nm(self, roll, feet):
        # All sole pads have the same radius. Comparing their centre heights
        # therefore includes the simulated heel relief and each actual CAD edge.
        phi = roll+self.offset
        sine, cosine = math.sin(phi), math.cos(phi)
        contacts = []
        for (x, y, z), foot in zip(self.pads, feet):
            beta = self.pitch-foot
            local_z = math.sin(beta)*y + math.cos(beta)*z
            height = cosine*local_z - sine*x
            j = int(np.argmin(height))
            contacts.append((height[j], cosine*x[j]+sine*local_z[j]))
        (hl, xl), (hr, xr) = contacts
        closeness = max(0., 1.-abs(hl-hr)/self.height_band_m)
        return .5*gait.WEIGHT*abs(xr-xl)*closeness

    def acceleration(self, roll, rate, feet, foot_rates, free_acceleration, torque_gain):
        speed = abs(rate) if self.support_arm_mm is not None else max(abs(rate), abs(foot_rates[0]), abs(foot_rates[1]))
        if speed >= self.moving_rate:
            return free_acceleration
        moment = self.support_moment_nm(roll,feet)
        if self.support_arm_mm is not None:
            moment += self.support_arm_mm*.001*gait.WEIGHT
        capacity = torque_gain*1000.*moment*(1.-speed/self.moving_rate)
        # A support reaction can remove only available angular momentum. If the
        # applied moment exceeds that capacity the body breaks away in this step.
        return free_acceleration-gait.clip(rate/SAMPLE+free_acceleration, capacity)


def right_joint_resistance(angle, width_deg=1.5):
    """Passive right-hinge friction in N m, estimated with imposed measured body roll."""
    off_centre = (math.degrees(angle)-.4)/width_deg
    return .001*(1.+17.*max(0., 1.-off_centre*off_centre))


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
    """Two signed drive states and speed-dependent load, fitted on 12 high-current runs.

    The optional moderate-command scaling uses a separate 23-run fit. The
    nine coefficients predict encoder acceleration in rpm/s. The returned
    reaction on the body includes coasting drag. Positive driver commands
    accelerate the positive encoder and give a positive roll reaction.
    """

    def __init__(self, correct_moderate=False):
        self.positive = self.negative = 0.
        self.correct_moderate = correct_moderate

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
        if self.correct_moderate:
            # Independent walking pulses give relative drive gains of 0.55
            # at 300 mA and 0.80 at 400 mA. Preserve the 1200 mA reference.
            to_four_hundred = min(1., max(0., (magnitude-300.)/100.))
            to_full_drive = min(1., max(0., (magnitude-400.)/800.))
            goal *= (1.-to_full_drive)*(.55+(.80-.55)*to_four_hundred) + to_full_drive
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


def field_wheel_torque(command_ma, encoder_rpm, voltage):
    """Effective body reaction torque, signed in driver coordinates, including coast.

    Fit to accepted commands and changes in position-derived shaft speed on run
    87390277. The first 400 mA and the remaining demand have distinct slopes.
    The terms opposing shaft speed represent coasting loss and the loss of
    available drive at speed. Voltage sensitivity is inherited from the prior
    12-run drive fit, referenced to the calibration run's median 7.92 V.
    """
    demand = command_ma / 800.
    low = gait.clip(demand, .5)
    drive = 13540.6*low + 7963.4*(demand-low) + 707.2*(voltage-7.92)*demand
    loss = (1.0304 + 6.2522*abs(demand))*encoder_rpm
    return gait.WHEEL_INERTIA*gait.RPM_TO_RAD_S*(drive-loss)


class FieldWheelRegister:
    """80 ms first-order speed observation, published every 10 ms; driver sign."""

    def __init__(self):
        self.previous_rpm = 0.
        self.filtered_rpm = 0.
        self.held_rpm = 0.
        self.fraction = -math.expm1(-SAMPLE/.080)

    def sample(self, tick, physical_rpm):
        if tick == 0:
            self.filtered_rpm = physical_rpm
        else:
            mean_rpm = .5*(self.previous_rpm+physical_rpm)
            self.filtered_rpm += self.fraction*(mean_rpm-self.filtered_rpm)
        self.previous_rpm = physical_rpm
        if tick % 2 == 0:
            self.held_rpm = self.filtered_rpm
        return self.held_rpm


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
    return energy_torque(gains, angle, rate, momentum, feet, centre, amplitude,
                         (reference, reference_rate), (future_angle, future_rate, future_accel))


def energy_torque(gains, angle, rate, momentum, feet, centre, amplitude, reference_state,
                  predicted_state):
    reference, reference_rate = reference_state
    future_angle, future_rate, future_accel = predicted_state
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


@dataclass(frozen=True)
class TransferWindow:
    """Apply extra body work while the coming foot is short, saving shaft speed for that interval."""

    centre_deg: float
    half_width_deg: float
    extra_mnm: float
    reserve_rpm: float
    taper_rpm: float
    prediction_s: float = .045

    def command(self, machine, maximum_torque, base_torque, angle, rate, encoder_rpm, foot_lead_mm,
                limit_ma=None):
        direction = 1. if rate >= 0. else -1.
        projected_deg = direction*(angle+self.prediction_s*rate)/gait.RAD
        weight = max(0., 1.-abs(projected_deg-self.centre_deg)/self.half_width_deg)
        missing_mm = min(12., max(0., 8.-direction*foot_lead_mm))
        torque = base_torque + direction*.001*self.extra_mnm*weight*missing_mm/8.
        limit = machine.max_command_ma if limit_ma is None else limit_ma
        current = limit*gait.clip(torque/maximum_torque, 1.)
        drive_sign = 1. if current >= 0. else -1.
        room = machine.max_rpm-drive_sign*encoder_rpm
        if drive_sign != direction or projected_deg < self.centre_deg:
            room -= self.reserve_rpm
        return current*min(1., max(0., room/self.taper_rpm))


# SELECTED retains the earlier 320 mA comparison.
SHORT_STEP_LIMIT_MA = 800.


class FootReleaseAngles:
    """Read roll at camera exposure when a foot advances 0.35 degrees for two images."""

    def __init__(self):
        self.roll_history = np.zeros(64)
        self.angles = [deque(maxlen=4), deque(maxlen=4)]
        self.previous_roll = None
        self.previous_frame = -1
        self.previous_feet = None
        self.direction = 0
        self.entered = False
        self.pending = None
        self.confirmed = False

    def sample(self, tick, roll, capture, feet):
        self.roll_history[tick % 64] = math.degrees(roll)
        if capture < 0 or capture % 5 or capture == self.previous_frame:
            return
        angle = self.roll_history[capture % 64]
        current = np.degrees(feet)
        if self.previous_roll is not None:
            crossed = 1 if self.previous_roll <= 0. < angle else -1 if self.previous_roll >= 0. > angle else 0
            if crossed and (not self.direction or (self.entered and crossed != self.direction)):
                self.direction = crossed
                self.entered = self.confirmed = False
                self.pending = None
                self.baseline = self.previous_feet[0 if crossed > 0 else 1]
                self.previous_delta = 0.
            if self.direction:
                side = 0 if self.direction > 0 else 1
                delta = current[side]-self.baseline
                fresh = capture - self.previous_frame <= 12
                self.entered |= self.direction*angle >= 1.
                if self.pending is not None and fresh and delta >= .35:
                    self.angles[side].append(self.pending)
                    self.confirmed = True
                self.pending = None
                if (fresh and not self.confirmed and self.previous_delta < .35 <= delta
                        and self.direction*(angle-self.previous_roll) > 0.):
                    fraction = (.35-self.previous_delta)/(delta-self.previous_delta)
                    event = self.direction*(self.previous_roll + fraction*(angle-self.previous_roll))
                    if event >= 0.:
                        self.pending = event
                self.previous_delta = delta
        self.previous_roll, self.previous_feet, self.previous_frame = angle, current, capture


class ShortStepControl:
    """Schedule one roll-energy loop by the two observed foot-release angles."""

    def __init__(self, reference_offset=None):
        self.reference_offset = reference_offset
        self.sensor = FootReleaseAngles()
        self.observed = None
        self.observation = None
        self.blend = 0.
        self.phase_offset = 0.
        self.initial_feet = None
        self.swing_side = None
        self.swing_peak_mm = 0.
        self.advance_mm = [8., 8.]

    def command(self, machine, tick, capture, angle, rate, heading, momentum, feet):
        t = tick*SAMPLE
        if self.observed is None:
            self.sensor.sample(tick, angle, capture, feet)
            if min(map(len, self.sensor.angles)) >= 4:
                left, right = (float(np.median(observations)) for observations in self.sensor.angles)
                self.observed = max(0., min(1., (left-2.22)/.51, (right-.68)/.47))
                self.observation = dict(time_s=t, left_release_deg=left, right_release_deg=-right,
                                        fraction=self.observed)
        self.blend += SAMPLE/.30*((self.observed or 0.)-self.blend)
        g = self.blend
        omega0 = math.pi/.43
        phase = t*omega0+self.phase_offset
        omega = math.pi/(.43+g*(.356-.43))
        self.phase_offset += SAMPLE*(omega-omega0)
        side = 0 if machine.sign*math.sin(phase) >= 0. else 1
        if self.initial_feet is None:
            self.initial_feet = feet.copy()
        if side != self.swing_side:
            if self.swing_side is not None:
                prev = self.swing_side
                self.advance_mm[prev] += .5*(self.swing_peak_mm-self.advance_mm[prev])
            self.swing_side, self.swing_peak_mm, self.foot_start = side, 0., feet[side]
        self.swing_peak_mm = max(self.swing_peak_mm, gait.SOLE_ARM_MM*(feet[side]-self.foot_start))
        left_mm, right_mm = self.advance_mm
        mean_error = 8.-(left_mm+right_mm)/2.
        ramp = min(1., t)*gait.RAD
        amp = (9.+g*(3.3+gait.clip(.22*mean_error, 2.)))*ramp
        asym = -.7*g*ramp
        centre = (1.-1.2*g+gait.clip((-.20+.02*g)*heading/gait.RAD, 2.+3.*g))*ramp

        def reference(ph, ahead=0.):
            s, c = machine.sign*math.sin(ph), machine.sign*math.cos(ph)
            state = (centre+amp*s+asym*s*s, omega*(amp+2.*asym*s)*c,
                     omega*omega*(-amp*s+2.*asym*(c*c-s*s)))
            if self.reference_offset is None:
                return state
            offset = self.reference_offset(t+ahead, ph, omega)
            return tuple(a+b for a, b in zip(state, offset))

        ref, speed, _ = reference(phase)
        torque = energy_torque(SELECTED, angle, rate, momentum, feet, centre, amp, (ref, speed),
                               reference(phase+omega*.041, .041))
        cap = min(machine.max_command_ma, 700.+100.*g)
        window = TransferWindow(1., 2.4+.1*g, 20.-4.*g, 300.-220.*g, 140.)
        encoder_rpm = (rate-momentum/gait.WHEEL_INERTIA)/gait.RPM_TO_RAD_S
        aligned = feet-self.initial_feet
        lead = gait.SOLE_ARM_MM*(aligned[0]-aligned[1])
        return window.command(machine, motor_goal(cap, machine.voltage)[0], torque, angle, rate,
                              encoder_rpm, lead, cap)


def floor_placements(track, support_s):
    """Measure each step and separate the two displacements along the same heading."""
    total = track[:, 6] + track[:, 7]
    starts = []
    for side in (0, 1):
        supported = (total > .5 * gait.WEIGHT) & (track[:, 6 + side] > .60 * total)
        starts.extend((i, side) for i, end in gait.true_runs(supported) if (end-i)*SAMPLE >= support_s-1e-12)
    sequence = []
    for start in sorted(starts):
        if not sequence or start[1] != sequence[-1][1]:
            sequence.append(start)
    steps = []
    for (i, old), (j, new) in zip(sequence, sequence[1:]):
        forward = track[j, 8 + new] - track[i, 8 + old]
        right = track[j, 10 + new] - track[i, 10 + old]
        direction = .5 * (track[i, 3] + track[j, 3])
        step = float(gait.forward_distance(forward, right, direction))
        separation = float(gait.forward_distance(track[j, 8+new]-track[j, 8+old],
                                                  track[j, 10+new]-track[j, 10+old], direction))
        # The old sole centre can move through rolling or slipping during support.
        steps.append((track[j, 0], new, step, separation, step-separation))
    return steps


def floor_steps(track, support_s=.020):
    """Signed placements against the previous opposite support, after sustained loading."""
    return [row[:3] for row in floor_placements(track, support_s)]


def evaluate(a, duration, support_s=.020):
    steps = floor_placements(a, support_s)
    by_side = [[row for row in steps if row[0] >= 1. and row[1] == f] for f in (0, 1)]
    widths = [[row[2] for row in side] for side in by_side]
    components = {
        name: dict(separation=float(np.mean([row[3] for row in side])),
                   old_sole_travel=float(np.mean([row[4] for row in side])))
        if side else None for name, side in zip(gait.FEET, by_side)
    }
    events = [row[0] for row in steps if row[0] > 1.]
    gap = max(np.diff([min(1., a[-1, 0]), *events, a[-1, 0]]))
    medians = [float(np.median(w)) if w else None for w in widths]
    positive = [float(np.mean(np.asarray(w) > 1.)) if w else 0. for w in widths]
    inside = [float(np.mean((np.asarray(w) >= 6.) & (np.asarray(w) <= 10.))) if w else 0. for w in widths]
    progress = np.diff(np.interp([0., duration/3, 2*duration/3, duration], a[:, 0], a[:, 4]))
    forward, side = a[-1, 4], np.max(np.abs(a[:, 5]))
    turn = np.max(np.abs(a[:, 3])) / gait.RAD
    active = a[:, 0] >= 1.
    budget = (a[:, 0] >= 2.) & (a[:, 0] < 14.)
    return dict(duration_s=float(a[-1, 0]), support_s=support_s, transfers=len(steps), step_median_mm=medians,
                step_components_mean_mm=components, positive_fraction=positive, target_fraction=inside, max_gap_s=float(gap),
                forward_mm=float(forward), max_lateral_mm=float(side), max_yaw_deg=float(turn),
                forward_thirds_mm=progress.tolist(),
                mean_abs_command_ma_2_to_14=float(np.mean(abs(a[budget, 13]))) if np.any(budget) else None,
                commanded_fraction=float(np.mean(abs(a[active, 13]) > 0.)) if np.any(active) else 0.,
                encoder_rpm_range=[float(np.min(-a[:, 12])), float(np.max(-a[:, 12]))],
                passed=bool(a[-1, 0] > duration-.01 and gap <= 1. and min(positive) >= .8
                            and min(inside) >= .5 and min(progress) > 0.
                            and side <= max(15., .2*forward) and turn <= 15.))


def run(machine, gains, duration, cad, short_step=False, diagnostics=None, controller=None, changes=(),
        observed_roll=None, observed_pitch=None, replay_constraints=None, initial_encoder_rpm=0.,
        initial_foot_rad=None, initial_roll_rate=0., wheel_register_factory=FieldWheelRegister,
        observed_reaction_torque=None):
    transition = machine.rocker_transition_deg
    if transition is not None:
        if not math.isfinite(transition) or not 0. < transition <= math.degrees(ARC_END_RAD):
            raise ValueError('rocker transition must lie in the positive sole arc')
        transition *= gait.RAD
    roll_limit = ARC_END_RAD if transition is None else EDGE_MODEL_LIMIT_RAD
    geometry_offset = machine.geometry_offset_deg * gait.RAD
    if machine.wheel_model not in ('legacy', FIELD_WHEEL_MODEL):
        raise ValueError('Unknown wheel model: '+machine.wheel_model)
    fixed_losses = (machine.left_loss, machine.right_loss)
    if machine.swap_hinge_friction:
        fixed_losses = fixed_losses[::-1]
    m = gait.plant.build(*gait.plant.read_cad(cad)[:2], machine.dt, machine.sole_stations,
                         machine.mu, machine.pitch_deg, .00015, 1., COM_HEIGHT_M * 1000., True,
                         *fixed_losses, machine.right_heel_relief_mm,
                         free_pitch=machine.free_pitch, sagittal_com_mm=machine.sagittal_com_mm,
                         lateral_com_mm=machine.lateral_com_mm, sole_height_difference_mm=machine.sole_height_difference_mm,
                         rear_clearance_deg=machine.rear_clearance_deg, sole_contact_time_s=machine.sole_contact_time_s,
                         rear_contact_retreat_mm=machine.rear_contact_retreat_mm,
                         forward_stop_deg=machine.forward_stop_deg)
    d = mj.MjData(m)
    roll = m.joint('roll').dofadr[0]
    heading = m.joint('heading').dofadr[0]
    pitch = m.joint('body_pitch').dofadr[0] if machine.free_pitch else None
    if observed_pitch is not None and pitch is None:
        raise ValueError('Replaying measured pitch requires a fore/aft joint')
    if observed_pitch is not None:
        pitch_joint = m.joint('body_pitch')
        m.jnt_stiffness[pitch_joint.id] = 30.
        m.dof_damping[pitch] = .14
    body = m.body('hip').id
    hinges = [m.joint(s+'_foot').qposadr[0] for s in gait.FEET]
    contact = RollContact(m, machine) if machine.roll_contact else None
    hinge_rates = [m.joint(s+'_foot').dofadr[0] for s in gait.FEET] if contact else None
    right_hinge = m.joint('right_foot').dofadr[0]
    left_hinge = m.joint('left_foot').dofadr[0]
    variable_side = 0 if machine.swap_hinge_friction else 1
    hinge_ids = (left_hinge, right_hinge)
    sites = [m.site(s+'_centre').id for s in gait.FEET]
    geom_side = np.full(m.ngeom, -1)
    for j, name in enumerate(gait.FEET):
        geom_side[m.geom_bodyid == m.body(name).id] = j
    angle, rate = machine.start_roll_deg * gait.RAD, initial_roll_rate
    d.qpos[roll] = angle
    if initial_foot_rad is not None:
        d.qpos[hinges] = initial_foot_rad
    d.qvel[roll] = rate
    if machine.right_neutral_resistance:
        m.dof_frictionloss[hinge_ids[variable_side]] = .001
    if pitch is None:
        mj.mj_step(m, d, nstep=round(.20/machine.dt))
    else:
        # The operator releases the upright machine with both legs aligned.
        d.qpos[roll] = angle + geometry_offset
        mj.mj_forward(m,d)
        pads = np.isin(m.geom_bodyid,[m.body(s).id for s in gait.FEET])
        d.qpos[m.joint('vertical').qposadr[0]] -= np.min(d.geom_xpos[pads,2]-m.geom_size[pads,0])
        mj.mj_forward(m,d)
    origin = d.xpos[body, :2].copy()
    heading_zero = d.qpos[heading]
    wheel_abs, held_speed = d.qvel[roll] - initial_encoder_rpm*gait.RPM_TO_RAD_S, 0.
    feet = d.qpos[hinges].copy()
    held_feet = feet.copy()
    frame_phase = machine.camera_phase_ticks or 0
    wheel_history = np.zeros(64)
    register = wheel_register_factory() if machine.wheel_model == FIELD_WHEEL_MODEL else None
    foot_history = np.tile(feet, (64, 1))
    electric = 0.
    maximum = motor_goal(machine.max_command_ma, machine.voltage)[0]
    nominal_coeffs = WITH_FEET if machine.roll_model == 'with-feet' else ROLL_ONLY
    coeffs = nominal_coeffs
    drive_scale = 1.
    transitions = {round(change.at_s/SAMPLE): change for change in changes}
    force = np.zeros(6)
    window = PulseWindow(machine)
    control = controller
    if control is None and short_step:
        control = ShortStepControl()
    history = None if register is not None or machine.motor_model == 'pulse' else WheelHistory(machine.motor_model == 'corrected')
    samples = []
    loads = [.5*gait.WEIGHT, .5*gait.WEIGHT]
    observe_attitude = getattr(control, 'observe_attitude', None)
    for i in range(round(duration / SAMPLE)):
        t = i * SAMPLE
        if observed_roll is not None:
            # Identification only: isolate ground/leg dynamics under measured lateral motion.
            angle, rate = observed_roll(t)
        if abs(angle) >= roll_limit:
            break
        # Once tipped this feet-only collision mesh cannot model torso impact.
        if pitch is not None and abs(d.qpos[pitch]+machine.pitch_deg*gait.RAD) >= 30.*gait.RAD:
            break
        if i in transitions:
            change = transitions[i]
            m.geom_friction[:, 0] = change.friction
            drive_scale = change.drive_scale
            coeffs = (*nominal_coeffs[:2], nominal_coeffs[2]*change.restoring_scale, *nominal_coeffs[3:])
        yaw = d.qpos[heading] - heading_zero
        if observe_attitude is not None:
            body_pitch = machine.pitch_deg*gait.RAD + (d.qpos[pitch] if pitch is not None else 0.)
            observe_attitude(i, angle, rate, yaw, body_pitch)
        wheel = wheel_abs - rate
        if register is not None:
            sensed = -gait.RPM_TO_RAD_S*register.sample(i, -wheel/gait.RPM_TO_RAD_S)
        else:
            if i % 2 == 0:
                held_speed = wheel
            wheel_history[i % 64] = held_speed
            sensed = wheel_history[(i-round(machine.wheel_delay/SAMPLE)) % 64]
        if i % 5 == frame_phase:
            held_feet = d.qpos[hinges].copy()
        foot_history[i % 64] = held_feet
        captured = i - round(machine.foot_delay / SAMPLE)
        if captured % 5 == frame_phase:
            feet = foot_history[captured % 64].copy()
        momentum = gait.WHEEL_INERTIA*(sensed+rate)
        if control is None:
            request = requested_torque(gains, machine, t, angle, rate, yaw, momentum, feet)
            wanted_current = machine.max_command_ma * gait.clip(request/maximum, 1.)
        else:
            wanted_current = control.command(machine, i, captured, angle, rate, yaw, momentum, feet)
        command = window.sample(t, wanted_current)
        if register is not None:
            net = field_wheel_torque(command, -wheel/gait.RPM_TO_RAD_S, machine.voltage)
        elif history is None:
            average, electric = motor_interval(command, machine.voltage, electric)
            drag = .0016 * gait.clip(wheel/(30.*gait.RPM_TO_RAD_S), 1.)
            net = average + drag
        else:
            net = history.step(command, -wheel/gait.RPM_TO_RAD_S, machine.voltage)
        net *= drive_scale
        # The controller sees its speed register and tapers its own current.
        # Only legacy replays also imposed a physical clamp at the policy limit.
        delivered = net if register is not None else gait.limit_wheel_torque(net, wheel, machine.max_rpm*gait.RPM_TO_RAD_S, SAMPLE)
        if observed_reaction_torque is not None:
            # Diagnostic input: mean body reaction over [t, t+SAMPLE], in N m.
            delivered = observed_reaction_torque(t)
            if not math.isfinite(delivered):
                raise ValueError('Missing measured wheel impulse')
        wheel_abs -= delivered * SAMPLE / gait.WHEEL_INERTIA
        foot_pose = d.qpos[hinges]
        acceleration = roll_acceleration(coeffs, angle, rate, foot_pose, delivered, transition, geometry_offset)
        if machine.lateral_com_mm:
            # Roll is integrated separately from the contact solver. Project the
            # added gravitational moment about CAD +Y into that same equation.
            acceleration += coeffs[0]*gait.WEIGHT*machine.lateral_com_mm*math.cos(angle+geometry_offset)
        if contact and d.ncon:
            if pitch is not None:
                contact.pitch = machine.pitch_deg*gait.RAD + d.qpos[pitch]
            acceleration = contact.acceleration(angle, rate, foot_pose, d.qvel[hinge_rates], acceleration, coeffs[0])
        target = angle + geometry_offset
        d.qfrc_applied[roll] = 60.*(target-d.qpos[roll]) + .17*(rate-d.qvel[roll])
        if observed_pitch is not None:
            # Diagnostic replay to isolate leg/ground mismatch under measured torso pose.
            ref, ref_rate = observed_pitch(t)
            m.qpos_spring[pitch_joint.qposadr[0]] = ref
            d.qfrc_applied[pitch] = m.dof_damping[pitch]*ref_rate
        base_losses = list(fixed_losses)
        if machine.right_neutral_resistance:
            base_losses[variable_side] = right_joint_resistance(d.qpos[hinges[variable_side]], machine.right_resistance_width_deg)
            m.dof_frictionloss[hinge_ids[variable_side]] = base_losses[variable_side]
        if machine.bearing_arm_mm or machine.unloaded_hinge_fraction != 1. or machine.bearing_viscous_m_s:
            for hinge,load,base in zip(hinge_ids,loads,base_losses):
                contact_share = min(1.,max(0.,2.*load/gait.WEIGHT))
                fraction = machine.unloaded_hinge_fraction + (1.-machine.unloaded_hinge_fraction)*contact_share
                m.dof_frictionloss[hinge] = base*fraction + .001*machine.bearing_arm_mm*load
                m.dof_damping[hinge] = .00015 + machine.bearing_viscous_m_s*load
        if replay_constraints is not None:
            # Identification only: impose additional measured coordinates on the same ground solver.
            replay_constraints(m, d, t)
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
        if pitch is not None:
            samples[-1] += (d.qpos[pitch]+machine.pitch_deg*gait.RAD, d.qvel[pitch])
        angle += SAMPLE * (rate + .5*SAMPLE*acceleration)
        rate += SAMPLE * acceleration
    if any(w.number for w in d.warning):
        raise RuntimeError('MuJoCo numerical warning')
    if short_step and diagnostics is not None:
        diagnostics['first_four_swing_starts_per_foot'] = control.observation
    return np.asarray(samples)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cad', type=Path, default=gait.plant.SOURCE)
    parser.add_argument('--seconds', type=float, default=30.)
    parser.add_argument('--rpm-limit', type=float, default=550.)
    parser.add_argument('--current-limit-ma', type=float,
                        help='Override the maximum absolute driver command in mA')
    parser.add_argument('--duty', type=float, choices=DUTY_TRIALS, default=1.,
                        help='Maximum fraction per pulse slot. 1 allows a continuous command.')
    previous = parser.add_mutually_exclusive_group()
    previous.add_argument('--previous-settings', action='store_true',
                          help='Reproduce the earlier 320 mA, 458 ms short-step controller')
    previous.add_argument('--reference-settings', action='store_true',
                          help='Reproduce the historical 8.4 degree command-budget comparison')
    parser.add_argument('--reverse', action='store_true')
    parser.add_argument('--roll-model', choices=('with-feet', 'roll-only'), default='with-feet')
    parser.add_argument('--rocker-transition-deg', type=float,
                        help='Body roll beyond which the restoring slope follows a single rounded sole')
    parser.add_argument('--motor', choices=('corrected','history','pulse'), default=Machine.motor_model,
                        help='Drive variant when replaying the legacy wheel')
    parser.add_argument('--wheel-model', choices=('legacy',FIELD_WHEEL_MODEL), default=Machine.wheel_model,
                        help='Wheel dynamics and speed-register model')
    parser.add_argument('--plant', choices=('load-fit', 'camera-fit', 'original'),
                        help='Effective loaded heel, historical foot-release fit, or original passive legs')
    parser.add_argument('--geometry-offset-deg', type=float,
                        help='Offset from estimated body roll to CAD roll, in degrees')
    parser.add_argument('--support-ms', type=float, default=20.,
                        help='Minimum continuous load on a receiving foot for scoring (default 20 ms)')
    parser.add_argument('--right-neutral-resistance', action='store_true',
                        help='Test the passive right-hinge loss inferred from the foot-camera recordings')
    parser.add_argument('--samples', type=Path, help='Optional local NPZ containing the simulated trace')
    args = parser.parse_args()
    gains, short_step, default_ma = SELECTED, True, SHORT_STEP_LIMIT_MA
    if args.previous_settings:
        short_step, default_ma = False, 320.
    elif args.reference_settings:
        gains, short_step, default_ma = COMPARISON, False, 1200.
    current_limit = default_ma if args.current_limit_ma is None else args.current_limit_ma
    if args.seconds < 1. or args.rpm_limit <= 0. or not 0. < current_limit <= 1200. or args.support_ms <= 0.:
        parser.error('use positive rpm and support time, a current limit up to 1200 mA, and at least one second')
    slots = PULSE_DUTY_TRIALS if args.wheel_model == 'legacy' and args.motor == 'pulse' else DUTY_TRIALS
    period, phase = slots[args.duty]
    load_fit = args.plant == 'load-fit' if args.plant else short_step
    camera_fit = load_fit or args.plant == 'camera-fit'
    offset = args.geometry_offset_deg if args.geometry_offset_deg is not None else (-2. if camera_fit else -1.)
    case = Machine(max_rpm=args.rpm_limit, max_command_ma=current_limit,
                   sign=-1 if args.reverse else 1, geometry_offset_deg=offset,
                   right_neutral_resistance=args.right_neutral_resistance or camera_fit,
                   right_heel_relief_mm=.4 if load_fit else 0., right_resistance_width_deg=1.8 if load_fit else 1.5,
                   roll_model=args.roll_model, motor_model=args.motor, wheel_model=args.wheel_model, pulse_period_s=period,
                   max_duty=args.duty, pulse_phase=phase, rocker_transition_deg=args.rocker_transition_deg)
    diagnostics = {}
    trace = run(case, gains, args.seconds, args.cad, short_step, diagnostics)
    if args.samples:
        np.savez_compressed(args.samples, samples=trace, columns=TRACE_COLUMNS)
    result = evaluate(trace, args.seconds, args.support_ms/1000.)
    print(json.dumps(dict(motor=case.motor_model if case.wheel_model=='legacy' else case.wheel_model,
                          wheel_model=case.wheel_model, max_command_ma=current_limit,
                          geometry_offset_deg=case.geometry_offset_deg, rocker_transition_deg=case.rocker_transition_deg,
                          right_neutral_resistance=case.right_neutral_resistance,
                          right_heel_relief_mm=case.right_heel_relief_mm, **diagnostics, **result), indent=2))
