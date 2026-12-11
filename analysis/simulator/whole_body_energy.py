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


class RockerWork:
    """Independent RWLOG replay of the 5-degree machine's signed work controller."""
    def __init__(self, sign, sink, timing_probe=False, uncapped_course=False):
        self.uncapped_course = uncapped_course
        self.timing_probe = timing_probe
        self.visits = [0, 0]
        self.side, self.sink = sign, sink
        self.last, self.capture = -1, -1
        self.aligned_feet = None
        self.feet = [0., 0.]
        self.loss = [0., 0.]
        self.heading = [None, None]
        self.low = self.travel = 0.
        self.departed = False
        self.unload_side = self.frames = 0
        self.span_low = self.span_high = 0.
        self.span = [3.9, 3.9]
        self.span_us = [-1, -1]
        self.last_moving = self.recovery_tick = 0
        self.return_side = 0
        self.reserving = False

    def set_aligned_feet(self, left, right):
        self.aligned_feet = np.array((left, right))

    def recovery_phase(self, tick, roll, speed, rpm):
        if self.last < 0 or tick-self.last > 10:
            self.return_side, self.last_moving = 0, tick
        if abs(speed) > 4.*RAD:
            self.last_moving = tick
        still = (tick-self.last_moving)*DT >= .30
        if not self.return_side and still:
            direction = -roll if abs(roll) > 1.5*RAD else (-rpm if abs(rpm) > 300. else self.side)
            self.return_side = 1 if direction > 0. else -1
            self.reserving, self.recovery_tick = True, tick
        if self.return_side and self.return_side*roll >= 4.*RAD:
            self.return_side, self.last_moving = 0, tick
        if not self.return_side:
            return 0
        inward = self.return_side*speed
        wheel = self.return_side*rpm
        elapsed = (tick-self.recovery_tick)*DT
        can_reserve = inward >= -15.*RAD and abs(roll) <= 16.*RAD
        if self.reserving and (wheel <= -400. or not can_reserve or elapsed > .60):
            self.reserving, self.recovery_tick = False, tick
        elif not self.reserving and can_reserve and wheel >= 460. and still and elapsed > .25:
            self.reserving, self.recovery_tick = True, tick
        return (8 if self.reserving else 16) | (32 if self.return_side < 0 else 0)

    def observe_swing(self, us, now, roll, speed, feet):
        previous = self.capture
        self.capture, self.feet = us, feet - self.aligned_feet
        age = now-us
        if age > 75000 or (previous >= 0 and us-previous > 75000):
            self.unload_side = self.frames = 0
            self.span_us = [-1, -1]
            if age > 75000:
                return
        lean = roll-speed*age*1.e-6
        side = 1 if lean > 2.*RAD else (-1 if lean < -2.*RAD else self.unload_side)
        if side != self.unload_side:
            if self.unload_side:
                foot = 0 if self.unload_side > 0 else 1
                self.span[foot] = LEG_ARM_MM*(self.span_high-self.span_low)
                self.span_us[foot] = previous if self.frames >= 3 else -1
            self.unload_side, self.frames = side, 0
        if side:
            value = self.feet[0 if side > 0 else 1]
            if not self.frames:
                self.span_low = self.span_high = value
            self.span_low, self.span_high = min(self.span_low, value), max(self.span_high, value)
            self.frames += 1

    def command(self, tick, capture, roll, speed, yaw, rpm, feet, *, motion, decision_us, extra_work_mj=0., from_usable=False):
        capture_us = round(capture * 5000)
        if (tick <= self.last or capture_us < 0 or not 0 <= decision_us - capture_us <= 250000
                or not all(math.isfinite(v) for v in (roll, speed, yaw, rpm, *feet))):
            return 0.
        if self.last < 0:
            self.start = self.turn = tick
        if self.aligned_feet is None:
            self.set_aligned_feet(*feet)
        if capture_us > self.capture:
            self.observe_swing(capture_us, decision_us, roll, speed, feet)
        ramp = bound((tick-self.start)*DT/.90, 0., 1.)
        course = 0. if None in self.heading else sum(self.heading)/2.
        offset = .14*course if self.uncapped_course else bound(.14*course, -4.*RAD, 4.*RAD)
        centre = ramp*(-3.*RAD+offset)
        angle = roll-centre
        foot = 0 if self.side > 0 else 1
        elapsed = (tick-self.turn)*DT
        self.low = min(self.low, self.feet[foot])
        self.travel = max(self.travel, LEG_ARM_MM*(self.feet[foot]-self.low))
        self.departed |= self.side*speed > .18
        reverse = elapsed > .075 and self.side*speed < -.13
        spent = elapsed > .25 and self.side*rpm > 455. and abs(speed) < .11
        event = 0
        if reverse or spent:
            event = 1 if reverse and self.departed else 4
            if self.side*angle > 2.*RAD:
                self.heading[foot] = yaw
            if decision_us-self.capture <= 75000 and self.capture >= self.turn*5000:
                self.loss[foot] = bound(.85*self.loss[foot]+.15*(3.9-self.travel), -.8, 1.5)
            self.side, foot = -self.side, 1-foot
            self.visits[foot] += 1
            self.turn, self.low, self.travel, self.departed = tick, self.feet[foot], 0., False
        strong = 0 if self.span[0] > self.span[1] else 1
        valid = (min(self.span_us) >= 0 and decision_us-min(self.span_us) <= 1500000
                 and decision_us-self.capture <= 75000)
        deficit = bound(min(2.-self.span[1-strong], self.span[strong]-2.)/1.2, 0., 1.) if valid else 0.
        amplitude = (4.+ramp*(8.+(-5. if foot==strong else 1.)*deficit))*RAD
        inertia = baseline.I_ROLL
        spring = inertia*(math.pi/.425)**2
        kinetic = 500.*inertia*speed**2
        energy, target = kinetic+500.*spring*angle**2, 500.*spring*amplitude**2
        nominal = target-energy+.5+self.loss[foot]
        work = nominal
        if from_usable and extra_work_mj:
            cap = 1000.*baseline.WORK_ANGLE*.016
            work = bound(work,-cap,cap)
        work += extra_work_mj
        direction = math.copysign(1., speed) if abs(speed)>.13 else self.side
        inner = bound(roll, -4.*RAD, 4.*RAD)
        gravity = baseline.STIFFNESS*inner+.059*(roll-inner)
        torque = gravity-spring*angle+direction*bound(.001*work/baseline.WORK_ANGLE, -.016, .016)
        raw = torque*800./.016+.08*rpm
        loss, compensation = .5, self.loss[foot]+(work-nominal)
        recovery = self.recovery_phase(tick, roll, speed, rpm)
        if recovery:
            event |= recovery
            energy, target = kinetic, 500.*inertia*(50.*RAD)**2
            loss = compensation = 0.
            work = target + (kinetic if self.return_side*speed < 0. else -kinetic)
            if self.reserving:
                raw = -self.return_side*160.
            else:
                torque = bound(.001*work/baseline.WORK_ANGLE, -.016, .016)
                raw = self.return_side*torque*800./.016+.08*rpm
        crossing = (75.-(22.*deficit if foot==strong else 0.))*RAD
        surplus = kinetic-500.*inertia*crossing**2
        if surplus > 0.:
            direction = math.copysign(1., speed)
            raw = direction*min(direction*raw, -surplus*.001*800./(baseline.WORK_ANGLE*.016))
        limit = 580.+220.*ramp
        request = bound(raw, -limit, limit)
        if self.timing_probe:
            visit = (self.visits[foot]+foot) % 6
            phase = self.side*roll
            selected = ((visit in (1,4) and -6.*RAD <= phase < 0.) or
                        (visit in (2,3) and 0. <= phase < 6.*RAD))
            if (selected and tick-self.start >= 600 and not self.return_side and
                    decision_us-capture_us <= 75000 and self.side*speed > .13 and
                    self.side*request > 0. and self.side*rpm < 550.):
                request *= .90
                event |= 64
        room = max(0., 550.-math.copysign(1., request)*rpm)
        output = request*bound(room/95., 0., 1.)
        cap = 1000.*baseline.WORK_ANGLE*.016
        self.last = tick
        self.sink(dict(swing_side=self.side, event=event, elapsed_s=(tick-self.turn)*DT,
                  foot_goal_mm=3.9, excursion_mm=self.travel, target_mj=target, energy_mj=energy,
                  loss_mj=loss, correction_mj=compensation, foot_ahead_mm=LEG_ARM_MM*self.feet[foot],
                  yaw_mj=0., work_mj=work, raw_ma=raw, requested_ma=request, rpm_room=room, output_ma=output,
                  torque_limited=abs(raw)>800., rpm_limited=request!=0. and room<95., work_cap_mj=cap,
                  commanded_stroke_work_mj=self.side*request*cap/800.))
        return output


class OnboardSensors(baseline.Sensors):
    def __init__(self, case, settings):
        super().__init__(case, baseline.TRANSFER_V2)
        self.control = EventEnergy(settings, case.machine.sign)
        self.observe_attitude = self.control.observe_attitude
