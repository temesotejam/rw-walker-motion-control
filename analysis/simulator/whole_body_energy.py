"""PC trial: share wheel work between support exchanges using observed hip and leg motion."""
from dataclasses import dataclass
import math

import numpy as np

from forward_speed import ForwardSpeed, Pose
import robust_step_energy as baseline


DT = baseline.DT
RAD = baseline.RAD
LEG_ARM_MM = 80.8


def bound(value, lower, upper):
    return max(lower, min(upper, value))


@dataclass(frozen=True)
class Settings:
    missed_transfer_s: float = .5431834332013233
    foot_travel_mm: float = 3.8614552614822655
    loss_gain_mj_mm: float = .1832201243947036
    roll_goal_deg: float = 4.924563376528153
    heading_to_roll: float = -.16
    heading_to_foot_mm_deg: float = -.20


class EventEnergy:
    """One lateral actuator. The controller sees neither floor position nor contact forces."""
    def __init__(self, settings, start_sign):
        self.cfg = settings
        self.side = start_sign
        self.start_time = self.start_roll = self.max_travel = 0.
        self.departed = False
        self.loss_mj = [0., 0.]
        self.foot_min = self.excursion = 0.
        self.aligned_feet = self.last_feet = None
        self.leg_rate = np.zeros(2)
        self.capture = -1
        self.history = [None]*32
        self.hip = ForwardSpeed()
        self.pitch_zero = self.pitch = self.pitch_rate = 0.
        self.previous_yaw = self.yaw_rate = 0.
        self.first_roll = None
        self.start_excursion = 0.
        self.first_transfer_started = False

    def set_aligned_feet(self, left, right):
        self.aligned_feet = np.array([left, right], dtype=float)

    def observe_attitude(self, tick, roll, rate, heading_right, pitch_forward):
        if tick == 0:
            self.pitch_zero = pitch_forward
        pitch = pitch_forward-self.pitch_zero
        self.pitch_rate += (pitch-self.pitch-DT*self.pitch_rate)/(.060+DT)
        self.pitch = pitch
        self.history[tick % len(self.history)] = (tick, roll, rate, -heading_right, pitch)

    def observe_feet(self, capture, feet):
        if capture <= self.capture:
            return
        dt = (capture-self.capture)*DT
        attitude = self.history[capture % len(self.history)]
        if attitude is not None and attitude[0] == capture:
            _, roll, rate, yaw_left, pitch = attitude
            self.hip.observe(Pose(capture*DT, roll, pitch, yaw_left, *feet, rate))
        if self.last_feet is not None and 0. < dt <= .075:
            self.leg_rate = .5*self.leg_rate + .5*(feet-self.last_feet)/dt
        self.capture = capture
        self.last_feet = feet.copy()

    def starting_current(self, current, now, roll, rate, feet):
        """Release the initial work allowance as both the torso and a foot depart."""
        if self.first_transfer_started:
            return current
        if self.first_roll is None:
            self.first_roll = roll
        self.start_excursion = max(self.start_excursion, abs(roll-self.first_roll))
        lean = self.start_excursion/RAD
        travel = max(0., float(np.max(feet*LEG_ARM_MM)))
        ready = min(1., lean/3., travel/2.)
        self.first_transfer_started = ready >= 1.
        if current*rate < 0. and abs(rate) > .12:
            return current
        limit = 580.+(715.-580.)*ready
        if now > .50 and lean < 1. and travel < 1.:
            limit += min(130., 200.*(now-.50))
        return bound(current, -limit, limit)

    def command(self, tick, capture, roll, rate, yaw, rpm, feet):
        if capture < 0 or not 0. <= (tick-capture)*DT <= .250:
            return 0.
        if not all(math.isfinite(value) for value in (roll, rate, yaw, rpm, *feet)):
            return 0.
        if self.aligned_feet is None:
            self.set_aligned_feet(*feet)
        f = feet-self.aligned_feet
        self.observe_feet(capture, f)
        now = tick*DT
        elapsed = now-self.start_time
        v = self.hip.speed(now) or 0.
        self.yaw_rate += (yaw-self.previous_yaw-DT*self.yaw_rate)/(.2+DT)
        self.previous_yaw = yaw
        steering = bound(self.cfg.heading_to_foot_mm_deg*(yaw+.24*self.yaw_rate)/RAD, -2.8, 2.8)
        goal = self.cfg.foot_travel_mm-self.side*steering
        foot = 0 if self.side > 0 else 1
        self.foot_min = min(self.foot_min, f[foot])
        self.excursion = max(self.excursion, LEG_ARM_MM*(f[foot]-self.foot_min))
        posture = bound((7.-abs(self.pitch+.10*self.pitch_rate)/RAD)/4., 0., 1.)
        angle = roll-bound(self.cfg.heading_to_roll*yaw, -3.4*RAD, 3.4*RAD)
        self.max_travel = max(self.max_travel, self.side*(angle-self.start_roll))
        self.departed |= self.side*rate > .12

        turned = self.departed and self.side*rate < -.045 and self.max_travel > RAD
        foot_reached = self.excursion >= goal+bound(.10*v, 0., 3.)
        body_reached = self.side*angle >= (self.cfg.roll_goal_deg-.40*self.side*steering)*RAD
        reached = self.side*angle > 1.8*RAD and (foot_reached or body_reached)
        stalled = elapsed > self.cfg.missed_transfer_s and self.max_travel < 1.2*RAD
        if elapsed > .10 and (turned or reached or stalled):
            if capture >= 0:
                self.loss_mj[foot] = bound(.9*self.loss_mj[foot]+self.cfg.loss_gain_mj_mm*(goal-self.excursion),
                                           -.6, 1.6)
            self.side = -self.side
            foot = 1-foot
            self.start_time, self.start_roll = now, angle
            self.max_travel = self.excursion = elapsed = 0.
            self.departed = False
            self.foot_min = f[foot]

        energy = .5*(baseline.I_ROLL*rate*rate+baseline.STIFFNESS*angle*angle)*1000.
        reference = (self.cfg.roll_goal_deg-1.+2.*bound(v/16., 0., 1.)*posture)*RAD
        target_energy = 500.*baseline.STIFFNESS*reference**2
        outward = self.side*angle > 0. and self.side*rate > 0.
        foot_ahead = LEG_ARM_MM*(f[foot]+.08*self.leg_rate[foot])
        excess = max(0., foot_ahead-max(self.cfg.foot_travel_mm, .27*v))
        missing = self.cfg.foot_travel_mm-self.side*steering-self.excursion
        room = bound(.80+.10*max(0., missing)+max(0., self.loss_mj[foot]), .70, 1.40)
        if outward:
            room *= bound(1.-.13*excess, .12, 1.)*max(.35, posture)
        else:
            room = max(room, 1.25)
        work = target_energy-energy+.95+self.loss_mj[foot]-.20*self.side*steering
        if not outward and elapsed > .3:
            work += .55
        torque = self.side*bound(work, -min(.55, energy), room)*.001/baseline.WORK_ANGLE
        current = 800.*bound(torque/baseline.DRIVE_TORQUE, -1., 1.)
        rpm_room = 550.-math.copysign(1., current)*rpm
        current *= bound(rpm_room/95., 0., 1.)
        return self.starting_current(current, now, roll, rate, f)


class OnboardSensors(baseline.Sensors):
    def __init__(self, case, settings):
        super().__init__(case, baseline.TRANSFER_V2)
        self.control = EventEnergy(settings, case.machine.sign)
        self.observe_attitude = self.control.observe_attitude
