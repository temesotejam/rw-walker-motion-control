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


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--train', type=Path, nargs='+', required=True, metavar='DECODED')
    parser.add_argument('--holdout', type=Path, nargs='+', required=True, metavar='DECODED')
    parser.add_argument('--output', type=Path, help='Write complete JSON including all events; default stdout')
    args = parser.parse_args()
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
