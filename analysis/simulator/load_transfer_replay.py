"""Predict foot excursion at an IMU zero and at a modeled receiving-load crossing.

Inputs are converted RWLOG directories or the PC walker's saved NPZ traces.
The camera supplies foot angles and the eventual prediction error.
Only the CAD replay has individual foot forces.
All angular predictions and residuals reported here are in degrees.
"""
import argparse
from copy import copy
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np

from foot_release_phase import read_samples
import pitch_machine_run as machine


DT = machine.SAMPLE
RAD = machine.gait.RAD


class FootResidual:
    """Bounded, independent same-foot correction, reset for every recording."""

    def __init__(self, gain=.75, bound_deg=4.):
        self.gain = gain
        self.bound = bound_deg
        self.bias = [0., 0.]

    def predict(self, side, model_deg):
        offset = self.bias[side]
        # Ignore noise below 0.2 degrees and apply the full persistent bias above 0.4.
        magnitude = abs(offset)
        applied = max(0., min(magnitude, 2.*(magnitude-.2)))
        return model_deg+math.copysign(applied, offset)

    def observe(self, side, observed_deg, model_deg):
        error = (observed_deg-model_deg)-self.bias[side]
        self.bias[side] = machine.gait.clip(self.bias[side]+self.gain*error, self.bound)


def next_sustained_rise(fractions, threshold, dwell_s=.020):
    """First upward crossing followed by a full dwell interval on the sample clock."""
    above = np.asarray(fractions) >= threshold
    intervals = round(dwell_s/DT)
    for start in np.flatnonzero(above[1:] & ~above[:-1])+1:
        end = start+intervals
        if end < len(above) and np.all(above[start:end+1]):
            return start
    return None


class PassiveFeet:
    """PC reference model driven by the IMU. Forecasts branch off its current state."""

    def __init__(self, geometry, initial_roll_deg, rear_relief_mm=.4, neutral_width_deg=1.8):
        self.model = m = machine.gait.plant.build(*geometry, .0005, 11, .20, .4, .00015, 1.,
                                                  120., True, .006, .001, rear_relief_mm)
        self.state = mj.MjData(m)
        self.roll = m.joint('roll').dofadr[0]
        self.hinges = [m.joint(s+'_foot').qposadr[0] for s in ('left', 'right')]
        self.right_dof = m.joint('right_foot').dofadr[0]
        self.width = neutral_width_deg
        self.geom_side = np.full(m.ngeom, -1)
        for side, name in enumerate(('left', 'right')):
            self.geom_side[m.geom_bodyid == m.body(name).id] = side
        self.force = np.zeros(6)
        self.state.qpos[self.roll] = (initial_roll_deg-2.)*RAD
        mj.mj_step(m, self.state, nstep=400)

    def advance(self, angle_deg, rate_dps, state=None):
        state = self.state if state is None else state
        roll = self.roll
        target = (angle_deg-2.)*RAD
        state.qfrc_applied[roll] = 60.*(target-state.qpos[roll])+.17*(rate_dps*RAD-state.qvel[roll])
        self.model.dof_frictionloss[self.right_dof] = machine.right_joint_resistance(state.qpos[self.hinges[1]], self.width)
        mj.mj_step(self.model, state, nstep=10)

    def floor_loads(self, state):
        normal = [0., 0.]
        for j in range(state.ncon):
            contact = state.contact[j]
            k = self.geom_side[contact.geom2 if contact.geom1 == 0 else contact.geom1]
            if k >= 0:
                mj.mj_contactForce(self.model, state, j, self.force)
                normal[k] += self.force[0]
        return normal

    def forecast(self, side, angle, speed, origin, t, loads=True):
        # The cloned state advances under the speed known NOW. The subsequent
        # IMU trajectory and subsequent camera frames never enter this branch.
        state = copy(self.state)
        count = round(max(.010, min(.180, -angle/speed))/DT)
        hinge = self.hinges[side]
        def fraction():
            normal = self.floor_loads(state)
            total = sum(normal)
            return normal[side]/total if total > .5*machine.gait.WEIGHT else 0.
        saved_loss = self.model.dof_frictionloss[self.right_dof]
        fractions = [fraction()] if loads else []
        ankle = [state.qpos[hinge]/RAD-origin]
        try:
            for j in range(40 if loads else count):
                self.advance(angle+j*DT*speed, speed, state)
                if loads:
                    fractions.append(fraction())
                ankle.append(state.qpos[hinge]/RAD-origin)
        finally:
            self.model.dof_frictionloss[self.right_dof] = saved_loss
        if not loads:
            return ankle[count], {}
        result = {}
        for percentage in (20, 40, 60, 80):
            hit = next_sustained_rise(fractions, percentage/100.)
            if hit is not None:
                result[str(percentage)] = (t+hit*DT, ankle[hit])
        return ankle[count], result


def replay(folder, geometry, seconds=14., rear_relief_mm=.4, neutral_width_deg=1.8):
    metadata = json.loads((folder/'metadata.json').read_bytes())
    (capture, delivery, left, right), (imu, roll, fore_aft, rate, _) = read_samples(folder, metadata)
    return replay_observations(folder.parent.name, geometry, capture*.001, delivery*.001, (left, right),
                               imu*.001, roll, fore_aft, rate, seconds, rear_relief_mm, neutral_width_deg)


def replay_trace(path, geometry, seconds=14., foot_delay_s=.030, **contact):
    """Synthesize the 40 Hz delayed camera from a PC walk, without reading its contact forces."""
    with np.load(path) as file:
        track = file['samples']
    if track.ndim != 2 or track.shape[1] != len(machine.TRACE_COLUMNS) or len(track) <= 10:
        raise ValueError('PC walk needs the pitch_machine_run trace columns and two complete camera exposures')
    # run() labels rows at the end of a tick. Body IMU state is from the start,
    # while that tick's advanced foot pose first becomes visible on the next tick.
    imu = track[:, 0]-DT
    frame = np.arange(5, len(track), 5)
    capture = imu[frame]
    feet = tuple(track[frame-1, j]/RAD for j in (16, 17))
    return replay_observations(path.stem, geometry, capture, capture+foot_delay_s, feet, imu,
                               track[:, 1]/RAD, np.zeros(len(imu)), track[:, 2]/RAD, seconds, **contact)


def replay_observations(name, geometry, capture, delivery, feet, imu, roll, fore_aft, rate,
                        seconds, rear_relief_mm=.4, neutral_width_deg=1.8):
    left, right = feet
    model = PassiveFeet(geometry, roll[0], rear_relief_mm, neutral_width_deg)
    d, hinges = model.state, model.hinges

    def camera_at(side, t):
        k = int(np.searchsorted(capture, t))
        if k < len(capture) and capture[k] == t:
            return float(feet[side][k]), delivery[k]
        if 0 < k < len(capture) and capture[k]-capture[k-1] <= .075:
            return float(np.interp(t, capture[k-1:k+1], feet[side][k-1:k+1])), delivery[k]
        return None

    armed = direction = 0
    reached = made_prediction = False
    pending = None
    opening = previous_t = 0.
    previous = roll[0]
    previous_feet = d.qpos[hinges].copy()/RAD
    records = []
    forecasts = 0
    load_error = []
    recent_loads = []

    def record(label, side, decision, event, raw, base):
        measured = camera_at(side, event)
        if base and measured:
            records.append(dict(label=label, side=side, decision_s=decision, event_s=event,
                                available_s=max(base[1], measured[1]), model_deg=raw,
                                measured_deg=measured[0]-base[0]))

    for t in np.arange(max(0., imu[0]), min(seconds, imu[-1], capture[-1])+DT/2, DT):
        k = max(0, int(np.searchsorted(imu, t, side='right'))-1)
        speed = rate[k]
        # Extrapolate from the last IMU sample, never interpolate from a future sample.
        angle = roll[k]+speed*max(0., t-imu[k])
        ankle = d.qpos[hinges].copy()/RAD
        if t >= 6.:
            recent_loads.append(model.floor_loads(d))
            recent_loads = recent_loads[-3:]
            frame = int(np.searchsorted(delivery, t, side='right'))-1
            if len(recent_loads) == 3 and frame >= 0 and t-capture[frame] <= .090:
                left_n, right_n = np.mean(recent_loads, axis=0)
                earlier = int(np.searchsorted(imu, imu[k]-.040, side='right'))-1
                if (left_n+right_n > .5*machine.gait.WEIGHT and earlier >= 0
                        and t-imu[k] <= .015 and imu[k]-imu[earlier] <= .060):
                    estimated = machine.gait.plant.support_share(
                        roll[k]*RAD, speed*RAD, rate[earlier]*RAD,
                        (left[frame]*RAD, right[frame]*RAD), (.4+fore_aft[k])*RAD, imu[k]-imu[earlier])
                    load_error.append(abs(estimated-right_n/(left_n+right_n)))
        if previous > 1.:
            armed = -1
        elif previous < -1.:
            armed = 1
        if armed and armed*angle >= 0. > armed*previous:
            fraction = -previous/(angle-previous)
            cross = previous_t+fraction*(t-previous_t)
            if pending and cross-pending['decision'] <= .23:
                side = pending['side']
                record('zero', side, pending['decision'], cross, pending['zero'], camera_at(side, opening))
            direction, armed = armed, 0
            reached = made_prediction = False
            pending = None
            opening = cross
            zero_foot = previous_feet+fraction*(ankle-previous_feet)
        if direction and opening >= .5:
            reached |= direction*angle >= 3.
            if (reached and not made_prediction and direction*previous > 2.5 >= direction*angle
                    and direction*speed < -6.):
                side = 0 if direction > 0 else 1
                raw, shares = model.forecast(side, angle, speed, zero_foot[side], t)
                pending = dict(side=side, decision=t, zero=raw)
                base = camera_at(side, opening)
                for label, (event, raw_angle) in shares.items():
                    record(label, side, t, event, raw_angle, base)
                made_prediction = True
                forecasts += 1
        model.advance(angle, speed)
        previous_t, previous, previous_feet = t, angle, ankle
    if any(w.number for w in d.warning):
        raise RuntimeError('MuJoCo numerical warning in '+name)
    return dict(run=name, forecasts=forecasts, records=records,
                load_share_mae=float(np.mean(load_error)) if load_error else None,
                load_samples=len(load_error))


def evaluate(records, gain, save_predictions=False):
    """Score each prediction before later camera results can adjust the estimate."""
    scored = {}
    for label in ('zero', '20', '40', '60', '80'):
        bias = FootResidual(gain)
        queued = []
        for event in (row for row in records if row['label'] == label):
            ready = [q for q in queued if q['available_s'] <= event['decision_s']]
            for q in sorted(ready, key=lambda q: q['available_s']):
                bias.observe(q['side'], q['measured_deg'], q['model_deg'])
            queued = [q for q in queued if q['available_s'] > event['decision_s']]
            key = (label, event['side'])
            predicted = bias.predict(event['side'], event['model_deg'])
            if save_predictions:
                event['predicted_deg'] = predicted
                event['applied_bias_deg'] = predicted-event['model_deg']
            scored.setdefault(key, []).append(float(abs(predicted-event['measured_deg'])))
            queued.append(event)
    return {label: [dict(n=len(v), mae_deg=float(np.mean(v)) if v else None)
                    for v in (scored.get((label, 0), []), scored.get((label, 1), []))]
            for label in ('zero', '20', '40', '60', '80')}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('inputs', nargs='+', type=Path, help='decoded RWLOG directories or saved PC walk NPZ files')
    parser.add_argument('--cad', type=Path, default=machine.gait.plant.SOURCE)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=14., help='seconds to replay per walk')
    parser.add_argument('--foot-delay-ms', type=float, default=30., help='simulated trace camera delay in ms')
    parser.add_argument('--original-contact', action='store_true', help='Reproduce the previous flat-heel contact assumption')
    args = parser.parse_args()
    if args.seconds <= 0 or args.foot_delay_ms < 0:
        parser.error('use positive duration and nonnegative simulated camera delay')
    geometry = machine.gait.plant.read_cad(args.cad)[:2]
    results = []
    for path in args.inputs:
        contact = dict(rear_relief_mm=0., neutral_width_deg=1.5) if args.original_contact else {}
        if path.is_file() and path.suffix.lower() == '.npz':
            result = replay_trace(path, geometry, args.seconds, args.foot_delay_ms*.001, **contact)
        else:
            result = replay(path, geometry, args.seconds, **contact)
        result['fixed'] = evaluate(result['records'], 0.)
        result['compensated'] = evaluate(result['records'], .75, save_predictions=True)
        results.append(result)
    args.output.write_text(json.dumps(results, indent=2, allow_nan=False), encoding='utf8')
