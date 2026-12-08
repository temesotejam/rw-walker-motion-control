"""PC trial: share wheel work between support exchanges using observed hip and leg motion."""
from dataclasses import dataclass, replace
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
    mechanical_stop: bool = False


STEP4 = Settings(missed_transfer_s=.54, foot_travel_mm=3.9, loss_gain_mj_mm=.18, roll_goal_deg=4.9)
FIRMWARE = replace(STEP4, mechanical_stop=True)


class EventEnergy:
    """One lateral actuator. The controller sees neither floor position nor contact forces."""
    def __init__(self, settings, start_sign, decision_sink=None):
        self.cfg = settings
        self.side = start_sign
        self.start_time = self.start_roll = self.max_travel = 0.
        self.departed = False
        self.retrying_transfer = False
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
        self.decision_sink = decision_sink
        self.last_tick = -1
        self.start_tick = 0
        self.launch_tick = None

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
        attitude = self.history[int(capture) % len(self.history)]
        if attitude is not None and attitude[0] == capture:
            _, roll, rate, yaw_left, pitch = attitude
            self.hip.observe(Pose(capture*DT, roll, pitch, yaw_left, *feet, rate))
        if self.last_feet is not None and 0. < dt <= .075:
            self.leg_rate = .5*self.leg_rate + .5*(feet-self.last_feet)/dt
        else:
            self.leg_rate[:] = 0.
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

    def roll_centre(self, yaw, feet, hip_speed):
        return bound(self.cfg.heading_to_roll*yaw, -3.4*RAD, 3.4*RAD)

    def wheel_current(self, work, energy, room, rate, rpm):
        applied = bound(work, -min(.55,energy), room)
        raw = self.side*applied*.001*800./(baseline.WORK_ANGLE*baseline.DRIVE_TORQUE)
        current = bound(raw,-800.,800.)
        rpm_room = max(0.,550.-math.copysign(1.,current)*rpm)
        if self.decision_sink is not None:
            self.wheel_terms = dict(commanded_stroke_work_mj=applied,raw_ma=raw,requested_ma=current,rpm_room=rpm_room,
                                    torque_limited=abs(raw)>800.,rpm_limited=bool(current and rpm_room<95.))
        return current*bound(rpm_room/95., 0., 1.)

    def command(self, tick, capture, roll, rate, yaw, rpm, feet, *, motion=None, decision_us=None):
        capture_us = round(capture*5000)
        decision_us = tick*5000 if decision_us is None else decision_us
        age_us = decision_us-capture_us
        if tick<=self.last_tick or capture_us<0 or not 0<=age_us<=250000:
            return 0.
        if not all(math.isfinite(value) for value in (roll, rate, yaw, rpm, *feet)):
            return 0.
        if self.launch_tick is None:
            self.start_tick = self.launch_tick = tick
        if self.aligned_feet is None:
            self.set_aligned_feet(*feet)
        f = feet-self.aligned_feet
        self.observe_feet(capture, f)
        f = self.last_feet
        now = tick*DT
        elapsed = (tick-self.start_tick)*DT
        if motion is None:
            motion = self.hip.speed(now), self.pitch+.10*self.pitch_rate
        hip, pitch = motion
        v = hip if hip is not None and math.isfinite(hip) else 0.
        dt = (tick-self.last_tick)*DT if self.last_tick>=0 else DT
        self.yaw_rate += (yaw-self.previous_yaw-dt*self.yaw_rate)/(.2+dt)
        self.previous_yaw = yaw
        steering = bound(self.cfg.heading_to_foot_mm_deg*(yaw+.24*self.yaw_rate)/RAD, -2.8, 2.8)
        goal = self.cfg.foot_travel_mm-self.side*steering
        foot = 0 if self.side > 0 else 1
        self.foot_min = min(self.foot_min, f[foot])
        self.excursion = max(self.excursion, LEG_ARM_MM*(f[foot]-self.foot_min))
        posture = bound((7.-abs(pitch)/RAD)/4., 0., 1.) if math.isfinite(pitch) else 0.
        angle = roll-self.roll_centre(yaw, f, v)
        if self.cfg.mechanical_stop and self.last_tick<0:
            self.start_roll=angle
        self.max_travel = max(self.max_travel, self.side*(angle-self.start_roll))
        self.departed |= self.side*rate > .12

        turned = self.departed and self.side*rate < -.045 and self.max_travel > RAD
        fresh = age_us<=75000
        foot_reached = fresh and self.excursion >= goal+bound(.10*v, 0., 3.)
        body_reached = self.side*angle >= (self.cfg.roll_goal_deg-.40*self.side*steering)*RAD
        reached = self.side*angle > 1.8*RAD and (foot_reached or body_reached)
        stalled = elapsed > self.cfg.missed_transfer_s and self.max_travel < 1.2*RAD
        event = 0
        if elapsed > .10 and (turned or reached or stalled):
            event = 1 if turned else (2 if foot_reached else 3) if reached else 4
            if self.cfg.mechanical_stop and event==1 and self.side*angle<0.:
                event=4
            if fresh and capture_us>=self.start_tick*5000:
                self.loss_mj[foot] = bound(.9*self.loss_mj[foot]+self.cfg.loss_gain_mj_mm*(goal-self.excursion),
                                           -.6, 1.6)
            wheel_can_assist = self.side*rpm < 550.-95.
            self.retrying_transfer = self.cfg.mechanical_stop and event==4 and self.side*angle<0. and wheel_can_assist
            if not self.retrying_transfer:
                self.side = -self.side
            foot = 0 if self.side>0 else 1
            self.start_time, self.start_roll = now, angle
            self.start_tick = tick
            goal = self.cfg.foot_travel_mm-self.side*steering
            self.max_travel = self.excursion = elapsed = 0.
            self.departed = False
            self.foot_min = f[foot]

        energy = .5*(baseline.I_ROLL*rate*rate+baseline.STIFFNESS*angle*angle)*1000.
        transfer_gain = 1. if self.retrying_transfer else bound(v/16., 0., 1.)
        reference = (self.cfg.roll_goal_deg-1.+2.*transfer_gain*posture)*RAD
        target_energy = 500.*baseline.STIFFNESS*reference**2
        outward = self.side*angle > 0. and self.side*rate > 0.
        foot_ahead = LEG_ARM_MM*f[foot]
        if not self.cfg.mechanical_stop and fresh:
            foot_ahead += LEG_ARM_MM*.08*self.leg_rate[foot]
        missing = self.cfg.foot_travel_mm-self.side*steering-self.excursion
        room = bound(.80+.10*max(0., missing)+max(0., self.loss_mj[foot]), .70, 1.40)
        if outward:
            if not self.cfg.mechanical_stop:
                excess = max(0., foot_ahead-max(self.cfg.foot_travel_mm, .27*v))
                room *= bound(1.-.13*excess, .12, 1.)
            room *= max(.35, posture)
        else:
            room = max(room, 1.25)
        loss = .95+(.55 if not outward and elapsed>.3 else 0.)
        yaw_mj = -.20*self.side*steering
        work = target_energy-energy+loss+self.loss_mj[foot]+yaw_mj
        current = self.wheel_current(work, energy, room, rate, rpm)
        output = self.starting_current(current,(tick-self.launch_tick)*DT,roll,rate,f)
        self.last_tick = tick
        if self.decision_sink is not None:
            self.decision_sink(dict(swing_side=self.side,event=event,elapsed_s=elapsed,foot_goal_mm=goal,
                 excursion_mm=self.excursion,target_mj=target_energy,energy_mj=energy,loss_mj=loss,
                 correction_mj=self.loss_mj[foot],foot_ahead_mm=foot_ahead,yaw_mj=yaw_mj,
                 work_mj=work,output_ma=output,work_cap_mj=room,**self.wheel_terms))
        return output


class OnboardSensors(baseline.Sensors):
    def __init__(self, case, settings):
        super().__init__(case, baseline.TRANSFER_V2)
        self.control = EventEnergy(settings, case.machine.sign)
        self.observe_attitude = self.control.observe_attitude
