"""Compare a left-foot swing with the time available to swing on the right support.

Run on decoded RWLOG directories. Fit the reference walks once, score complete
held-out walks, and report their individual errors. The rightward body excursion
is positive. Time above +4 degrees approximates the left-foot release window
(previous fitted onset +3.90 degrees, see foot_work_balance.py). It is observable
only after this excursion. None of the fits establishes contact, friction,
ground-relative advance, or the result of changing a command.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from approach_energy import pose


RELEASE_DEG = 4.
CAMERA_FLAGS = ('frame_valid', 'timestamp_valid', 'zero_ready', 'left_valid',
                'right_valid', 'left_control_range_ok', 'right_control_range_ok')
IMU_FIELDS = ('pitch_mekf_detector_relative_deg', 'roll_mekf_abs_deg', 'gy_dps',
              'mekf_bias_y_dps', 'gz_dps')
MODELS = {
    'at_zero_speed': ['entry_dps'],
    'at_zero_speed_and_returning_foot': ['entry_dps', 'right_rate_dps'],
    'at_release_boundary_or_zero_if_missed': ['release_dps'],
    'after_excursion_peak': ['body_peak_deg'],
    'after_excursion_max_sole_gap': ['max_left_gap_mm'],
    'after_excursion_dwell': ['dwell_s'],
}
TARGETS = ('foot_high_deg', 'foot_at_body_peak_deg')


def relative_ms(stamp, epoch):
    """Translate an absolute uint32 microsecond clock to measurement time."""
    return ((stamp - epoch + 2**31) % 2**32 - 2**31) / 1000.


def read_samples(folder, meta):
    frames = [f for f in meta['foot_frames'] if f['state_id'] == 3 and
              f['measurement_time_us'] > 0 and all(f[k] for k in CAMERA_FLAGS)]
    if not frames:
        raise ValueError(f'No valid measured foot frames in {folder}')
    epoch = frames[0]['frame_us'] - frames[0]['measurement_time_us']
    measured = np.array([f['measurement_time_us'] / 1000. for f in frames])
    received = np.array([relative_ms(f['control_observed_us'], epoch) for f in frames])
    if np.any(np.diff(measured) <= 0) or np.any(np.diff(received) < 0) or np.any(received < measured):
        raise ValueError(f'Inconsistent camera timestamps in {folder}')
    left, right = (np.array([f[k] for f in frames]) for k in ('left_deg', 'right_deg'))

    imu = []
    with (folder / 'timeseries.csv').open(encoding='utf-8-sig', newline='') as stream:
        for row in csv.DictReader(stream):
            if row['state_id'] != '3' or not row['body_rate_sample_time_us'] or not all(row[k] for k in IMU_FIELDS):
                continue
            at = relative_ms(int(row['body_rate_sample_time_us']), epoch)
            if not imu or at > imu[-1][0]:
                imu.append((at, *(float(row[k]) for k in IMU_FIELDS)))
    if not imu:
        raise ValueError(f'No usable IMU samples in {folder}')
    at, roll, pitch, gy, bias, gz = np.asarray(imu).T
    pitch -= meta['walking_energy']['fore_aft_motion_guard']['start_roll_deg']
    speed = (gy - bias) * meta['mekf_gyro_y_scale']
    return (measured, received, left, right), (at, roll, pitch, speed, gz)


def brackets(times, start, end, max_gap_ms):
    """Only interpolate between actual bracketing samples with bounded gaps."""
    lo = np.searchsorted(times, start, side='right') - 1
    hi = np.searchsorted(times, end)
    return lo >= 0 and hi < len(times) and np.all(np.diff(times[lo:hi+1]) <= max_gap_ms)


def events(folder):
    run = json.loads((folder / 'header.json').read_bytes())['run_start_us']
    meta = json.loads((folder / 'metadata.json').read_bytes())
    energy = meta['walking_energy']
    if (meta.get('metadata_event_detail_truncated') or meta.get('energy_control_autonomous_event_overflow')
            or energy.get('truncated') or len(energy['records']) != energy['total']):
        raise ValueError(f'Incomplete event history in {folder}')
    (ft, received, left, right), (it, roll, pitch, speed, gz) = read_samples(folder, meta)
    zeros = [z for z in meta['energy_control_autonomous_zero_cross_events']
             if z['event_kind'] == 'energy_control_zero_cross']
    peaks = meta['energy_control_autonomous_peak_events']
    main = {}
    for pulse in energy['records']:
        if pulse['side'] == 1 and not (pulse['rescue'] or pulse['return_event'] or pulse['optional']):
            key = pulse['peak_ms']
            if key in main:
                raise ValueError(f'Ambiguous main pulse for run {run}, peak {key}')
            main[key] = pulse
    restart = meta['walking_restart']
    starts = [r[restart['columns'].index('start_ms')] for r in restart['rows']]

    rows = []
    for i, zero in enumerate(zeros):
        t = zero['zero_cross_time_ms']
        if zero['physical_next_peak_side'] != 1 or not 500 <= t <= 24000:
            continue
        pulse = main.get(zero['previous_peak_time_ms'])
        peak = next((p for p in peaks if p['peak_time_ms'] > t), None)
        if not pulse or not peak or peak['physical_peak_side'] != 1:
            continue
        apex = peak['peak_time_ms']
        if apex - t > 520:
            continue
        returning = next((z['zero_cross_time_ms'] for z in zeros[i+1:] if z['physical_next_peak_side'] == -1), None)
        end = min(returning if returning is not None else apex+120, apex+220)
        if end < apex or any(t < entry < end for entry in starts):
            continue
        captured = np.flatnonzero((ft >= t) & (ft <= end))
        if len(captured) < 5 or not brackets(ft, t, end, 90) or not brackets(it, t-70, end, 25):
            continue
        # Entry predictors use only images already delivered at mechanical ZERO.
        j = np.searchsorted(received, t, side='right') - 1
        if j < 2 or t-ft[j] > 80 or ft[j]-ft[j-2] > 98:
            continue
        right_rate = 1000.*(right[j]-right[j-2])/(ft[j]-ft[j-2])
        entry_yaw = np.mean(gz[(it >= t-70) & (it <= t)])

        # Retrospective outputs are aligned to capture time, never receipt time.
        grid = np.arange(t, end, 5.)
        body = np.interp(grid, it, roll)
        fore = np.interp(grid, it, pitch)
        l = np.interp(grid, ft, left)
        r = np.interp(grid, ft, right)
        gaps = [pose(-a, -b, p, x)[1] for a, b, p, x in zip(l, r, fore, body)]
        release = np.flatnonzero((it >= t) & (it <= apex) & (roll >= RELEASE_DEG))
        released = bool(len(release))
        observations = left[captured]
        rows.append(dict(run=run, zero_ms=t, body_peak_ms=apex, body_peak_deg=peak['peak_amplitude_deg'],
                         entry_dps=zero['zero_cross_abs_rate_dps'], right_rate_dps=right_rate,
                         entry_left_deg=left[j], entry_right_deg=right[j], entry_foot_age_ms=t-ft[j],
                         entry_raw_gz_dps=entry_yaw, body_window_end_ms=end,
                         boundary_reached=released, release_dps=speed[release[0]] if released else 0.,
                         release_ms=it[release[0]] if released else None,
                         dwell_s=.005*int(np.count_nonzero(body >= RELEASE_DEG)), max_left_gap_mm=max(gaps),
                         foot_high_deg=np.partition(observations, -2)[-2], foot_at_body_peak_deg=np.interp(apex, ft, left),
                         foot_max_ms=ft[captured[np.argmax(observations)]],
                         main_width_ms=pulse['guarded_ms'], main_end_ms=pulse['output_end_ms'] if pulse['executed'] else None,
                         main_work_uJ=1e6*(pulse['output_work_pred_j'] or 0.)))
    if not rows:
        raise ValueError(f'No eligible rightward excursions in {folder}')
    return run, rows


def matrix(rows, features):
    return np.array([[1., *(r[f] for f in features)] for r in rows])


def fit(rows, features, target):
    return np.linalg.lstsq(matrix(rows, features), [r[target] for r in rows], rcond=None)[0]


def errors(rows, features, target, coef):
    return matrix(rows, features) @ coef - np.array([r[target] for r in rows])


def metrics(error):
    return dict(n=len(error), mae_deg=float(np.abs(error).mean()), rmse_deg=float(np.sqrt((error**2).mean())))


def compare(train, test):
    if len(train) < 2:
        raise ValueError('At least two training runs are required for leave-one-run-out scoring')
    all_train = [row for group in train.values() for row in group]
    scores = {}
    for target in TARGETS:
        scores[target] = {}
        for name, features in MODELS.items():
            coef = fit(all_train, features, target)
            cv = []
            for run, rows in train.items():
                fold = [row for row in all_train if row['run'] != run]
                cv.extend(errors(rows, features, target, fit(fold, features, target)))
            holdout = {key: errors(group, features, target, coef) for key, group in test.items()}
            scores[target][name] = dict(features=features, intercept_and_slopes=coef.tolist(),
                                        train_leave_one_run_out=metrics(np.asarray(cv)),
                                        holdout=metrics(np.concatenate(list(holdout.values()))),
                                        per_holdout_run={k: metrics(v) for k, v in holdout.items()})
    return scores


def read_groups(folders):
    groups = {}
    for folder in folders:
        run, rows = events(folder)
        if run in groups:
            raise ValueError(f'Duplicate run {run}')
        groups[run] = rows
    return groups


def stride_observations(folder):
    """Both swing feet, from their opening physical ZERO to the next physical ZERO."""
    run = json.loads((folder/'header.json').read_bytes())['run_start_us']
    meta = json.loads((folder/'metadata.json').read_bytes())
    aligned = meta.get('gait_turn', {}).get('aligned_start') or {}
    energy = meta['walking_energy']
    if (energy['truncated'] or len(energy['records']) != energy['total'] or
            meta.get('metadata_event_detail_truncated') or meta.get('energy_control_autonomous_event_overflow')):
        raise ValueError(f'Incomplete motion events for {run}')
    (ft, received, left, right), (bt, roll, fore, speed, _) = read_samples(folder, meta)
    zeros = [z for z in meta['energy_control_autonomous_zero_cross_events'] if z['event_kind'] == 'energy_control_zero_cross']
    peaks = {p['peak_time_ms']: p for p in meta['energy_control_autonomous_peak_events']}
    normal = {w['peak_ms']: w for w in energy['records'] if not (w['return_event'] or w['optional'] or w['rescue'])}
    restart = meta['walking_restart']
    restarts = [r[restart['columns'].index('start_ms')] for r in restart['rows']]
    frames = [f for f in meta['foot_frames'] if f['state_id'] == 3 and f['measurement_time_us'] >= 0 and f['control_observed_us']]
    raw_time = np.array([f['measurement_time_us']/1000 for f in frames])
    with (folder/'timeseries.csv').open(encoding='utf-8-sig', newline='') as stream:
        yaw_trace = [(int(r['t_test_ms']), float(r['gyro_heading_deg'])) for r in csv.DictReader(stream)
                     if r['state_id'] == '3' and r['gyro_heading_valid'] == '1']
    yt, yaw = np.array(yaw_trace).T
    yaw = np.unwrap(yaw, period=360)
    swings = []
    for zero, following in zip(zeros, zeros[1:]):
        t, end = zero['zero_cross_time_ms'], following['zero_cross_time_ms']
        apex, side = following['previous_peak_time_ms'], zero['physical_next_peak_side']
        peak, command = peaks.get(apex), normal.get(zero['previous_peak_time_ms'])
        if (not peak or not command or command['side'] != side or abs(command['time_ms']-t) > 8 or
                following['physical_next_peak_side'] != -side or peak['physical_peak_side'] != side or
                not 50 <= apex-t <= 520 or not 50 <= end-apex <= 520 or any(t <= r < end for r in restarts)):
            continue
        after = np.searchsorted(raw_time, end)
        if (not 0 < after < len(frames) or raw_time[after]-raw_time[after-1] > 75 or
                not all(f[k] for f in frames[after-1:after+1] for k in CAMERA_FLAGS)):
            continue
        if not brackets(ft, t-60, end, 75) or not brackets(bt, t-60, end, 20):
            continue
        j = np.searchsorted(received, t, side='right')-1
        i = np.searchsorted(bt, t)-1
        if j < 2 or t-ft[j] > 75 or ft[j]-ft[j-2] > 75 or i < 1 or t-bt[i] > 10:
            continue
        swing, other = (left, right) if side > 0 else (right, left)
        window = (ft >= t) & (ft <= end)
        samples = swing[window]
        if len(samples) < 6:
            continue
        grid = np.arange(t, end, 5.)
        body = side*np.interp(grid, bt, roll)
        start = np.interp(t, ft, swing)
        peak_foot = float(np.partition(samples, -2)[-2])
        record = dict(run=run, side='left' if side > 0 else 'right', zero_ms=t, end_ms=end,
                      stage=zero['startup_target_deg'], peak=peak['peak_amplitude_deg'],
                      entry_speed=zero['zero_cross_abs_rate_dps'], entry_foot=swing[j], other_foot=other[j],
                      entry_fore=fore[i], entry_fore_rate=25*(fore[i]-np.interp(bt[i]-40,bt,fore)),
                      start_angle=start, excursion=float(peak_foot-start),
                      retained=np.interp(end,ft,swing), dwell=.005*np.count_nonzero(body >= 4),
                      area=.005*np.maximum(0.,body-3).sum())
        if aligned.get('valid'):
            origin, other_origin = aligned['left_deg'], aligned['right_deg']
            if side < 0:
                origin, other_origin = other_origin, origin
            if all(x is not None and np.isfinite(x) for x in (origin, other_origin)):
                record['aligned_forward_peak_deg'] = peak_foot - origin
                # Subtract the two feet in each exposure so the lead is simultaneous.
                lead = (samples-origin) - (other[window]-other_origin)
                record['aligned_lead_peak_deg'] = float(np.partition(lead, -2)[-2])
        swings.append(record)
    pairs = []
    for l, r in zip(swings, swings[1:]):
        if l['side'] != 'left' or r['side'] != 'right' or l['end_ms'] != r['zero_ms']:
            continue
        a, b = l['zero_ms'], r['end_ms']
        if not brackets(yt, a, b, 25):
            continue
        pairs.append(dict(run=run, start_ms=a, end_ms=b, left=l['excursion'], right=r['excursion'],
                          left_peak=l['peak'], right_peak=r['peak'], left_dwell=l['dwell'], right_dwell=r['dwell'],
                          left_retained=l['retained'], right_retained=r['retained'],
                          left_stage=l['stage'], right_stage=r['stage'],
                          yaw_deg=float(np.interp(b,yt,yaw)-np.interp(a,yt,yaw))))
    return run, swings, pairs


def body_sway_report(pairs):
    """Describe achieved torso symmetry and yaw over the same complete cycles."""
    def summarize(rows):
        result = dict(cycles=len(rows), trials=len({r['run'] for r in rows}),
                      low_turn_cycles=sum(abs(r['yaw_deg']) < 1.5 for r in rows))
        if rows:
            # Peaks and dwell in the input are named for the swinging foot.
            right, left = (np.array([r[k] for r in rows]) for k in ('left_peak', 'right_peak'))
            result.update(
                right_peak_deg=float(np.median(right)), left_peak_deg=float(np.median(left)),
                center_right_deg=float(np.median((right-left)/2)), half_span_deg=float(np.median((right+left)/2)),
                right_dwell_ms=float(1000*np.median([r['left_dwell'] for r in rows])),
                left_dwell_ms=float(1000*np.median([r['right_dwell'] for r in rows])),
                foot_difference_deg=float(np.median([abs(r['left']-r['right']) for r in rows])),
                yaw_left_deg=float(np.median([r['yaw_deg'] for r in rows])))
        return result

    windows = {'all': pairs, 'start_0_6s': [r for r in pairs if r['end_ms'] <= 6000],
               'middle_6_14s': [r for r in pairs if 6000 <= r['start_ms'] and r['end_ms'] <= 14000]}
    report = {}
    for name, rows in windows.items():
        near = [r for r in rows if 4.5 <= r['left_peak'] <= 5.5 and 4.5 <= r['right_peak'] <= 5.5
                and abs(r['left_peak']-r['right_peak']) <= .4]
        biased = [r for r in rows if r['left_peak'] < 4 and r['right_peak'] > 6]
        report[name] = dict(all_cycles=summarize(rows), matched_near_5_deg=summarize(near),
                            right_below_4_left_above_6_deg=summarize(biased))
    return report


def paired_stride_report(train_ids, held_ids, external_ids):
    """Estimate foot/body relations and report the recorded low-turn start separately."""
    sets = {}
    for name, paths in [('training',train_ids),('held_out',held_ids),('external',external_ids)]:
        events, cycles = [], []
        ids = set()
        for path in paths:
            rid, swings, pairs = stride_observations(path)
            if rid in ids or any(rid in values['runs'] for values in sets.values()):
                raise ValueError(f'Duplicate trial {rid}')
            ids.add(rid)
            events.extend(swings)
            cycles.extend(pairs)
        sets[name] = dict(runs=ids, events=events,pairs=cycles)
    training = sets['training']
    if len(training['runs']) < 2:
        raise ValueError('At least two independent training trials are required')
    def linear(rows, fields, target='excursion'):
        counts = {rid: sum(r['run']==rid for r in rows) for rid in {r['run'] for r in rows}}
        weights = np.array([1/np.sqrt(counts[r['run']]) for r in rows])
        return np.linalg.lstsq(weights[:,None]*matrix(rows,fields),weights*np.array([r[target] for r in rows]),rcond=None)[0]
    def err(rows, fields, c):
        return np.maximum(0.,matrix(rows,fields) @ c) - [r['excursion'] for r in rows]
    scores, coverage = {}, {}
    for side, nominal in [('left',4.7),('right',5.1)]:
        old = [r for r in training['events'] if r['side'] == side]
        near = [r['excursion'] for r in old if abs(r['peak']-nominal) <= .25]
        coverage[side] = dict(training_peak_range=np.percentile([r['peak'] for r in old],[0,100]).tolist(),
                              tested_peak_deg=nominal, radius_deg=.25, count=len(near),
                              excursion_p10_p50_p90=np.percentile(near,[10,50,90]).tolist() if near else [])
        scores[side] = {}
        for fields in [(), ('entry_speed',), ('entry_foot','other_foot'), ('entry_speed','entry_fore','entry_fore_rate'),
                       ('peak',), ('peak','entry_foot'), ('dwell',), ('area',)]:
            coeff = linear(old,fields)
            cv = np.concatenate([err([r for r in old if r['run'] == rid],fields,
                                    linear([r for r in old if r['run'] != rid],fields)) for rid in training['runs']
                                 if any(r['run'] == rid for r in old)])
            result = dict(features=list(fields), coefficients=coeff.tolist(), old_leave_one_run_out=metrics(cv))
            for name, data in sets.items():
                if name == 'training':
                    continue
                selected = [r for r in data['events'] if r['side'] == side]
                if selected:
                    result[name] = metrics(err(selected,fields,coeff))
            scores[side]['+'.join(fields) or 'constant'] = result
    def describe(rows):
        fields = ('left','right','left_peak','right_peak','left_dwell','right_dwell','left_retained','right_retained','yaw_deg')
        return dict(count=len(rows),run_count=len({r['run'] for r in rows}),
                    quartiles={k: np.percentile([r[k] for r in rows],[25,50,75]).tolist() for k in fields} if rows else {})
    references = {}
    for name, data in sets.items():
        qualifies = [r for r in data['pairs'] if min(r['left'],r['right']) >= 1 and abs(r['yaw_deg']) < 1.5]
        references[name] = dict(start=describe([r for r in qualifies if r['end_ms'] <= 6000 and
            min(r['left_stage'],r['right_stage']) >= 4.5 and max(r['left_stage'],r['right_stage']) <= 5.5]),
            middle=describe([r for r in qualifies if 6000 <= r['start_ms'] and r['end_ms'] <= 14000]))
    yaw_scores = {}
    for fields in [(), ('left','right')]:
        old = training['pairs']
        coef = linear(old,fields,'yaw_deg')
        def yaw_error(records, coeff):
            return matrix(records,fields) @ coeff - [r['yaw_deg'] for r in records]
        cv = np.concatenate([yaw_error([r for r in old if r['run'] == rid],
                                       linear([r for r in old if r['run'] != rid],fields,'yaw_deg'))
                             for rid in training['runs'] if any(r['run'] == rid for r in old)])
        result = dict(features=list(fields), coefficients=coef.tolist(), old_leave_one_run_out=metrics(cv))
        for name, data in sets.items():
            if name != 'training' and data['pairs']:
                result[name] = metrics(yaw_error(data['pairs'],coef))
        yaw_scores['+'.join(fields) or 'constant'] = result
    pairs = [r for data in sets.values() for r in data['pairs']]
    return dict(unit='degrees except for dwell (seconds unless marked ms), area (degree seconds) and corresponding rates',
                target='Second-highest measured swing-foot angle between its physical ZERO crossings minus its angle at the opening ZERO.',
                endpoint_features='peak, dwell and area are achieved after the decision. Entry features were available at ZERO.',
                reference='Both feet advanced at least one measured degree and absolute full-cycle integrated gyro yaw was under 1.5 degrees.',
                scores=scores, coverage=coverage, low_turn_pairs=references, signed_cycle_yaw=yaw_scores,
                body_sway=dict(all_trials=body_sway_report(pairs), held_out=body_sway_report(sets['held_out']['pairs'])),
                events=sum((v['events'] for v in sets.values()),[]), pairs=pairs)


def compare_floor_tracks(pairs, files):
    """Measure displacement over the same gyro cycles, using paired-marker video frames."""
    by_trial = {}
    for path in files:
        run = int(path.stem.removeprefix('video-floor-'))
        if run in by_trial or not any(r['run'] == run for r in pairs):
            raise ValueError(f'Duplicate or unmatched floor track: {path}')
        with path.open(encoding='utf-8-sig', newline='') as stream:
            frames = [(float(r['elapsed_s']), float(r['floor_x_mm']), float(r['floor_y_mm']))
                      for r in csv.DictReader(stream) if r['tracking'] == 'both']
        if not frames:
            by_trial[run] = []
            continue
        samples = np.asarray(frames)
        times, xy = samples[:, 0], samples[:, 1:]

        def position(ms):
            at = ms / 1000
            window = np.abs(times - at) <= .067
            if window.sum() < 2 or not times[window].min() <= at <= times[window].max():
                return None
            return np.median(xy[window], axis=0)

        checked = []
        for r in pairs:
            if r['run'] != run:
                continue
            start, end = position(r['start_ms']), position(r['end_ms'])
            if start is None or end is None:
                continue
            dx, dy = end - start
            duration_s = (r['end_ms'] - r['start_ms']) / 1000
            checked.append(dict(start_ms=r['start_ms'], end_ms=r['end_ms'], dx_mm=float(dx), dy_mm=float(dy),
                                half_cycles_per_s=2/duration_s, camera_advance_mm_per_half_cycle=float(dy)/2,
                                camera_forward_mm_per_s=float(dy)/duration_s,
                                left_deg=r['left'], right_deg=r['right'], yaw_deg=r['yaw_deg'],
                                reference=min(r['left'],r['right']) >= 1 and abs(r['yaw_deg']) < 1.5
                                and r['end_ms'] <= 6000 and min(r['left_stage'],r['right_stage']) >= 4.5
                                and max(r['left_stage'],r['right_stage']) <= 5.5))
        by_trial[run] = checked
    return by_trial


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--train', type=Path, nargs='+', required=True, metavar='DECODED')
    parser.add_argument('--holdout', type=Path, nargs='+', required=True, metavar='DECODED')
    parser.add_argument('--output', type=Path, help='Write complete JSON including all events; default stdout')
    parser.add_argument('--paired-stride', action='store_true', help='Compare both swing feet and extract observed low-turn pairs')
    parser.add_argument('--external', type=Path, nargs='*', default=[], metavar='DECODED', help='Additional independent validation trials for --paired-stride')
    parser.add_argument('--floor-tracks', type=Path, nargs='+', metavar='CSV',
                        help='For --paired-stride, compare synchronized video-floor-<run>.csv hip positions')
    args = parser.parse_args()
    if args.floor_tracks and not args.paired_stride:
        parser.error('--floor-tracks requires --paired-stride')
    if args.paired_stride:
        report = paired_stride_report(args.train,args.holdout,args.external)
        if args.floor_tracks:
            report['floor_displacement'] = compare_floor_tracks(report['pairs'],args.floor_tracks)
        content = json.dumps(report, indent=2, allow_nan=False)
        if args.output:
            args.output.write_text(content+'\n',encoding='utf-8')
        else:
            print(content)
        raise SystemExit
    train, test = read_groups(args.train), read_groups(args.holdout)
    if train.keys() & test.keys():
        parser.error('The same recording appears in both groups')
    rows = [r for group in [*train.values(), *test.values()] for r in group]
    report = dict(train_run_counts={k: len(v) for k, v in train.items()},
                  holdout_run_counts={k: len(v) for k, v in test.items()},
                  definitions={'foot_high_deg': 'Second-highest captured left angle in the excursion, in degrees.',
                               'foot_at_body_peak_deg': 'Left angle interpolated to the measured positive body apex.',
                               'release_dps': 'Gyro rate at the first measured outward +4 deg passage. Zero if never reached; this absence is known only at the apex.',
                               'dwell_s': 'Time at or above +4 deg in the observed excursion using a 5 ms sampling grid.',
                               'window': 'Positive ZERO to the next ordinary negative ZERO, capped at 220 ms after the apex (120 ms when no return ZERO is logged).',
                               'max_left_gap_mm': 'Positive left-minus-right underside height from CAD pose on a flat floor; a relative height, not load.',
                               'main_work_uJ': 'Firmware estimate for the logged main command, not mechanical work measured at contact.'},
                  scores=compare(train, test), events=rows)
    content = json.dumps(report, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(content+'\n', encoding='utf-8')
    else:
        print(content)
