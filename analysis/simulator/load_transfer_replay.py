"""Predict foot excursion at an IMU zero and at a modeled receiving-load crossing.

Inputs are converted RWLOG directories or the PC walker's saved NPZ traces.
The camera supplies foot angles and the eventual prediction error.
Only the CAD replay has individual foot forces.
All angular predictions and residuals reported here are in degrees.
"""
import argparse
from copy import copy
import csv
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


def measured_cycle_progress(frames, coordinates, axis, halves):
    """Measure forward hip travel between two returns to the same roll phase."""
    paired = [i for i, row in enumerate(frames) if row.get('tracking') in
              ('both', 'both_white_foot_marks', 'two_external_sole_fiducials')]
    periods = np.diff(coordinates[:, 0])
    periods = periods[(periods > 0.) & (periods <= .080)]
    if axis is None or len(paired) < 2 or not len(periods):
        return dict(status='insufficient_floor_observations', cycles=[])

    t = coordinates[paired, 0]
    forward = coordinates[paired, 1:] @ axis
    frame_s = float(np.median(periods))
    def position(stamps):
        right = np.searchsorted(t, stamps)
        if np.any(stamps < t[0]) or np.any(stamps > t[-1]):
            return None
        between = right[t[right] > stamps]
        if np.any(t[between]-t[between-1] > .080):
            return None
        return np.interp(stamps, t, forward)

    results = []
    for left, right in zip(halves, halves[1:]):
        if ((left['expected_swing'], right['expected_swing']) != ('left', 'right')
                or left['end_s'] != right['start_s']
                or not all(.12 <= h['end_s']-h['start_s'] <= 1.2 for h in (left, right))):
            continue
        start, end = left['start_s'], right['end_s']
        cycle = dict(start_s=start, end_s=end, left_rise_deg=left['rise_deg'], right_rise_deg=right['rise_deg'],
                     initial_forward_mm=None, min_one_frame_mm=None, max_one_frame_mm=None)
        shifts = np.array([-frame_s, 0., frame_s])
        a, b = position(start+shifts), position(end+shifts)
        if a is not None and b is not None:
            progress = b-a
            cycle.update(initial_forward_mm=float(progress[1]), min_one_frame_mm=float(min(progress)),
                         max_one_frame_mm=float(max(progress)))
        results.append(cycle)
    return dict(status='evaluated', frame_shift_s=frame_s, cycles=results)


def compare_floor_track(imu_s, roll_deg, rate_dps, geometry, track_csv, heading_anchors=None,
                        gyro_heading=None, measured_halves=()):
    """Drive the nominal passive CAD with measured roll. Compare on the recorded video clock.

    The track contains hip estimates on the calibrated floor, possibly assisted by the IMU.
    Only two-marker angle anchors are used for the separate optical heading check.
    """
    times, angles, rates = (np.asarray(a, dtype=float) for a in (imu_s, roll_deg, rate_dps))
    if times.ndim != 1 or not (times.shape == angles.shape == rates.shape) or len(times) < 2:
        raise ValueError('Floor replay requires aligned roll angle and rate samples')
    if not np.all(np.isfinite([times, angles, rates])) or np.any(np.diff(times) <= 0.):
        raise ValueError('Floor replay requires finite, increasing IMU timestamps')
    with Path(track_csv).open(encoding='utf-8-sig', newline='') as stream:
        frames = list(csv.DictReader(stream))
    if not frames:
        raise ValueError('The supplied floor track has no measured frames')
    observed = np.array([[float(row[key]) for key in ('elapsed_s', 'floor_x_mm', 'floor_y_mm')] for row in frames])
    if not np.all(np.isfinite(observed)) or np.any(np.diff(observed[:, 0]) <= 0.):
        raise ValueError('Floor track needs finite coordinates and increasing measurement-relative timestamps')
    anchors = json.loads(Path(heading_anchors).read_bytes()) if heading_anchors else []
    clock = dict(status='prealigned_track_without_led_fit')
    if heading_anchors and Path(heading_anchors).name == 'path.json':
        clock_file = Path(heading_anchors).with_name('sync.json')
        if clock_file.is_file():
            sync = json.loads(clock_file.read_bytes())
            if all(k in sync for k in ('offset','matched','max_resid','last_measurement')):
                clock.update(status='archived_led_fit', video_offset_s=sync['offset'],
                             matched_edges=sync['matched'], max_residual_s=sync['max_resid'],
                             last_directly_matched_s=sync['last_measurement'])
    start_heading = frames[0].get('start_yaw_deg') or (anchors[0].get('reference_deg') if anchors else None)
    axis = None if start_heading is None else np.array([math.sin(float(start_heading)*RAD), math.cos(float(start_heading)*RAD)])
    # Integrate only across a continuous IMU record. A later camera position may still be observed.
    gaps = np.flatnonzero(np.diff(times)>.075)
    stop = times[gaps[0]] if len(gaps) else times[-1]
    grid = np.arange(max(0., times[0]), min(30., stop)+1e-9, DT)
    model = PassiveFeet(geometry, np.interp(grid[0], times, angles)) if len(grid) else None
    predicted = []
    if model is not None:
        hip = model.model.body('hip').id
        yaw = model.model.joint('heading').qposadr[0]
        origin = model.state.xpos[hip, :2].copy()
        zero = model.state.qpos[yaw]
        for t in grid:
            x, y = 1000.*(model.state.xpos[hip, :2]-origin)
            forward = -y*math.cos(zero)+x*math.sin(zero)
            predicted.append([t, forward, -x*math.cos(zero)-y*math.sin(zero), (zero-model.state.qpos[yaw])/RAD])
            i = np.searchsorted(times, t, side='right')-1
            model.advance(angles[i]+rates[i]*(t-times[i]), rates[i])
        if any(w.number for w in model.state.warning):
            raise RuntimeError('MuJoCo numerical warning in recorded-roll floor replay')
    predicted = np.array(predicted).reshape(-1, 4)
    aligned_forward = None
    if gyro_heading is not None and len(grid) >= 2:
        ht, hy = (np.asarray(a, dtype=float) for a in gyro_heading)
        usable = (np.isfinite(ht) & np.isfinite(hy))
        ht, hy = ht[usable], hy[usable]
        if len(ht)>1 and np.all(np.diff(ht)>0.) and ht[0] <= grid[0]+.075:
            breaks = np.flatnonzero(np.diff(ht)>.075)
            end = ht[breaks[0]] if len(breaks) else ht[-1]
            q = grid<=end+.5*DT
            hy = np.unwrap(hy*RAD)
            measured_left = np.interp(grid[q], ht, hy)-np.interp(grid[0], ht, hy)
            delta = measured_left-predicted[q, 3]*RAD
            mid = .5*(delta[1:]+delta[:-1])
            df, dl = np.diff(predicted[q, 1:3], axis=0).T
            aligned_forward = (grid[q], np.r_[0., np.cumsum(df*np.cos(mid)-dl*np.sin(mid))]) if len(df) else None

    windows = []
    for start, end in ((0., 6.), (6., 14.), (14., 22.), (22., 30.)):
        masks = [abs(observed[:, 0]-t) <= .18 for t in (start, end)]
        row = dict(start_s=start, end_s=end, endpoint_frames=[int(m.sum()) for m in masks])
        if 'last_directly_matched_s' in clock:
            row['end_after_last_matched_led'] = end > clock['last_directly_matched_s']
        windows.append(row)
        if min(row['endpoint_frames']) < 2:
            row['status'] = 'video_endpoint_not_observed'
            continue
        # Both displacement estimates use exactly the same accepted frame times, including endpoints.
        a, b = [np.median(observed[m, 1:], axis=0) for m in masks]
        row['video_displacement_mm'] = float(np.linalg.norm(b-a))
        row['video_initial_forward_mm'] = float((b-a)@axis) if axis is not None else None
        stamps = [observed[m, 0] for m in masks]
        if len(grid) < 2 or stamps[0][0] < grid[0]-.015 or stamps[1][-1] > grid[-1]+.015:
            row['status'] = 'imu_coverage_ends_before_video'
            continue
        a, b = [np.median([np.interp(t, grid, col) for col in predicted[:, 1:3].T], axis=1) for t in stamps]
        row.update(status='compared', model_displacement_mm=float(np.linalg.norm(b-a)),
                   model_initial_forward_mm=float(b[0]-a[0]))
        row['displacement_residual_mm'] = row['video_displacement_mm']-row['model_displacement_mm']
        if axis is not None:
            row['initial_forward_residual_mm'] = row['video_initial_forward_mm']-row['model_initial_forward_mm']
        if aligned_forward is not None and stamps[1][-1] <= aligned_forward[0][-1]+.015:
            # Keep the model's body-relative translations and rotate them by the measured heading.
            # This diagnostic does not impose a yaw torque or resolve the contacts again.
            p, q = [float(np.median(np.interp(t, *aligned_forward))) for t in stamps]
            row['forward_with_measured_heading_mm'] = q-p
    optical_yaw = []
    for a in anchors:
        if (a.get('n_markers') == 2 and a.get('marker_yaw') is not None and len(grid)
                and grid[0] <= a['t'] <= grid[-1]):
            model_yaw = float(np.interp(a['t'], grid, predicted[:, 3]))
            optical_yaw.append(dict(time_s=a['t'], video_left_deg=a['marker_yaw'], model_left_deg=model_yaw,
                                    residual_deg=a['marker_yaw']-model_yaw))
    return dict(frames=len(frames), video_clock=clock, tracking_counts={k:sum(f.get('tracking')==k for f in frames)
                for k in sorted({f['tracking'] for f in frames if f.get('tracking')})},
                max_video_gap_s=float(max(np.diff(observed[:, 0]), default=0.)),
                model_until_s=float(grid[-1]) if len(grid) else None, first_imu_gap_over_75ms=bool(len(gaps)),
                observed_initial_axis=axis is not None, windows=windows, optical_yaw=optical_yaw,
                measured_cycle_progress=measured_cycle_progress(frames, observed, axis, measured_halves))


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
