"""Check measured foot rates for ZERO arrival or foot placement for passive return loss."""
import argparse
from bisect import bisect_right
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

from foot_kinematics import FootHistory, enabled
import return_model


SECTIONS = (4.5, 3., 2.)
LOSS_TRAIN = (131124598, 257394779, 393487780, 523291856, 81979184,
              36604545, 67404713, 178941299, 69864962)
LOSS_TEST = (54978555, 164514366)


def camera_checks(folder, history, episodes):
    """Score at the exposure time of a later valid camera image, revealed only for scoring."""
    peaks = sorted(episodes, key=lambda p: p['peak_ms'])
    peak_times = [e['peak_ms'] for e in peaks]
    checks = []
    for frame in return_model.read_rows(folder, 'foot_angles'):
        if frame['state_id'] != '3' or not all(enabled(frame[k]) for k in ('timestamp_valid', 'frame_valid', 'zero_ready')):
            continue
        at_us = int(frame['measurement_time_us'])
        t = at_us / 1000
        peak = bisect_right(peak_times, t) - 1
        # Offline score only the measured first inward returns. Neither endpoint nor
        # later camera data are passed to the packet or angular-rate predictor.
        if peak < 0 or not peaks[peak]['peak_available_ms'] <= t <= peaks[peak]['end_ms']:
            continue
        state = history.at(t)
        for side in ('left', 'right'):
            sample = getattr(state, side)
            if (not sample or sample.rate_dps is None or sample.age_ms <= 0 or
                    not enabled(frame[side + '_valid']) or not enabled(frame[side + '_control_range_ok'])):
                continue
            actual = float(frame[side + '_deg'])
            issued = sample.published_est_deg
            if issued is None or not math.isfinite(actual):
                continue
            checks.append((side, sample.angle_deg, issued,
                           sample.rate_dps * sample.age_ms / 1000, actual))
    return checks


def camera_score(checks, ids):
    """Learn one nonnegative shrinkage of the extrapolation on other reference runs."""
    errors = {side: [] for side in ('left', 'right')}
    gains = {}
    for rid in ids:
        train_ids = [r for r in return_model.PRIOR if r != rid]
        # Equal weight per training recording. A single shared coefficient for both feet.
        numerator, denominator = 0., 0.
        for r in train_ids:
            data = checks[r]
            if data:
                numerator += sum(extra * (actual - base) for _, base, _, extra, actual in data) / len(data)
                denominator += sum(extra * extra for _, _, _, extra, _ in data) / len(data)
        gain = max(0., min(1., numerator / denominator)) if denominator else 0.
        gains[str(rid)] = round(gain, 3)
        for side, base, issued, extra, actual in checks[rid]:
            errors[side].append([abs(base - actual), abs(issued - actual),
                                 abs(base + gain * extra - actual)])
    scores = {}
    for side, data in {**errors, 'both': errors['left'] + errors['right']}.items():
        if data:
            mae = np.mean(data, axis=0)
            scores[side] = {'n': len(data), 'hold_mae_deg': round(float(mae[0]), 4),
                            'firmware_mae_deg': round(float(mae[1]), 4),
                            'shrunk_rate_mae_deg': round(float(mae[2]), 4)}
    return {'scores': scores, 'fitted_gain_per_test_run': gains}


def feature_row(obs, feet):
    s = obs.state
    pair = feet.at(s.time_ms)
    if (not pair.left or not pair.right or pair.left.rate_dps is None or pair.right.rate_dps is None
            or pair.left.published_est_deg is None or pair.right.published_est_deg is None):
        return None
    return (s.speed, s.acceleration, pair.left.angle_deg - pair.right.angle_deg,
            pair.left.rate_dps, pair.right.rate_dps, pair.left.published_est_deg - pair.right.published_est_deg)


def arrival(train, query, mode):
    """One nearest observation per independent run, using only training-fold IQRs."""
    if len({obs.state.run for obs, _ in train}) < 3:
        return None
    columns = {'baseline': [0, 1, 2], 'phase': [0, 1, 2, 3, 4], 'published_estimate': [0, 1, 5]}[mode]
    values = np.array([x for _, x in train])[:, columns]
    floor = np.array([1., 10., .25, 1., 1., .25])[columns]
    scale = np.maximum(np.quantile(values, .75, axis=0) - np.quantile(values, .25, axis=0), floor)
    delta = (values - np.array(query)[columns]) / scale
    distance = np.sqrt(np.mean(delta * delta, axis=1))
    neighbors, runs = [], set()
    for idx in np.argsort(distance):
        obs = train[idx][0]
        if obs.state.run in runs:
            continue
        runs.add(obs.state.run)
        neighbors.append(obs)
        if len(neighbors) == 3:
            break
    return dict(speed_dps=sum(o.zero_speed for o in neighbors) / 3,
                energy_per_inertia=sum(.5 * math.radians(o.zero_speed)**2 for o in neighbors) / 3,
                in_range=bool(distance[idx] <= 1),
                warning=bool(distance[idx] <= 1 and sum(o.outcome == 'reversed' for o in neighbors) >= 2))


def section_scores(rows, section):
    sample = [r for r in rows if r['section_deg'] == section]
    paired = [r for r in sample if r['phase'] is not None and r['baseline'] is not None]
    scores = {'eligible': len(sample), 'paired': len(paired),
              'reversals': sum(r['outcome'] == 'reversed' for r in paired)}
    for name in ('baseline', 'phase', 'published_estimate'):
        if not paired:
            scores[name] = {}
            continue
        scores[name] = dict(
            speed_mae_dps=round(float(np.mean([abs(r[name]['speed_dps'] - r['zero_speed_dps']) for r in paired])), 3),
            energy_per_inertia_mae=round(float(np.mean([abs(r[name]['energy_per_inertia']
                           - .5 * math.radians(r['zero_speed_dps'])**2) for r in paired])), 6),
            detected=sum(r[name]['warning'] and r['outcome'] == 'reversed' for r in paired),
            false_warnings=sum(r[name]['warning'] and r['outcome'] == 'crossed' for r in paired),
            in_range=sum(r[name]['in_range'] for r in paired))
    return scores


def run(recordings_root):
    examples = []
    camera = {}
    for rid in (*return_model.PRIOR, *return_model.RECENT):
        folder = Path(recordings_root) / str(rid)
        episodes = []
        rows, _ = return_model.load_sections(folder, SECTIONS, episodes)
        feet = FootHistory.from_folder(folder)
        examples.extend((obs, feature_row(obs, feet)) for obs in return_model.coast_reference(rows))
        camera[rid] = camera_checks(folder, feet, episodes)
    report = {'features': ['inward speed', 'inward acceleration', 'left minus right measured angle',
                           'left foot rate', 'right foot rate', 'left minus right firmware-estimated angle'],
              'sections_deg': list(SECTIONS)}
    for split, ids in [('prior_leave_one_run_out', return_model.PRIOR), ('held_out', return_model.RECENT)]:
        decisions = []
        for obs, x in examples:
            s = obs.state
            if s.run not in ids:
                continue
            train = [(o, feature) for o, feature in examples if feature is not None and o.state.section == s.section
                     and o.state.run in return_model.PRIOR and o.state.run != s.run]
            decisions.append(dict(run=s.run, peak_ms=s.peak_ms, time_ms=s.time_ms, section_deg=s.section,
                                  outcome=obs.outcome, zero_speed_dps=obs.zero_speed,
                                  left_deg=s.left if math.isfinite(s.left) else None,
                                  right_deg=s.right if math.isfinite(s.right) else None,
                                  max_image_age_ms=s.foot_age_ms if math.isfinite(s.foot_age_ms) else None,
                                  left_rate_dps=x[3] if x else None, right_rate_dps=x[4] if x else None,
                                  **{mode: arrival(train, x, mode) if x else None
                                     for mode in ('baseline', 'phase', 'published_estimate')}))
        report[split] = {'by_section': {str(s): section_scores(decisions, s) for s in SECTIONS},
                         'per_run': {str(r): {str(s): section_scores([d for d in decisions if d['run'] == r], s)
                                             for s in SECTIONS} for r in ids},
                         'decisions': decisions, 'camera_angle_at_exposure': camera_score(camera, ids)}
    return report


def passive_loss_bands(folder, run_id):
    """One unpowered, 0.5-degree inward arc per qualifying left-swing half-cycle.

    Features use a published pair and a body sample delivered by the decision.
    A pulse or missing measurement before the label censors the selected band.
    """
    from approach_energy import pose
    from receiving_carry import audit

    meta = json.loads((folder / 'metadata.json').read_bytes())
    header = json.loads((folder / 'header.json').read_bytes())
    if header['run_start_us'] != run_id or meta['walking_energy']['truncated']:
        raise ValueError(f'Wrong or incomplete trial in {folder}')
    epoch = audit.measurement_epoch(meta)
    if epoch is None:
        raise ValueError(f'Missing measurement epoch for {run_id}')
    samples = list(return_model.read_rows(folder, 'timeseries'))
    t, speed, angle = (np.asarray(series, dtype=float) for series in audit.gyro_samples(meta, samples, epoch))
    control = [r for r in samples if r['state_id'] == '3' and r['body_rate_sample_time_us']]
    # Logged deliveries have millisecond resolution. Wait out the final fraction.
    ready = np.array([int(r['t_test_ms']) + 1 for r in control])
    packets = list(return_model.read_rows(folder, 'foot_periodic'))
    publish = np.array([int(p['publish_us']) / 1000 for p in packets])
    frames = {f['sequence']: f for f in meta['foot_frames'] if f['state_id'] == 3}
    energy = meta['walking_energy']
    fore0 = energy['fore_aft_motion_guard']['start_roll_deg']
    outputs = [r for r in energy['records'] if r['executed']]
    flags = ('timestamp_valid', 'frame_valid', 'zero_ready', 'left_valid', 'right_valid',
             'left_control_range_ok', 'right_control_range_ok')
    peaks = meta['energy_control_autonomous_peak_events']
    results = []
    for index, peak in enumerate(peaks):
        if peak['physical_peak_side'] != -1:
            continue
        pk = peak['peak_time_ms']
        confirmed = peak['peak_telemetry_capture_time_ms']
        until = min(pk + 900, peaks[index+1]['peak_time_ms'] if index+1 < len(peaks) else t[-1],
                    *(r['output_start_ms'] for r in outputs if r['peak_ms'] == pk and r['output_start_ms'] > confirmed))
        start, stop = np.searchsorted(publish, [max(pk + 60, confirmed), until])
        for j in range(start, stop):
            now = publish[j] + .01
            ci = np.searchsorted(ready, now, side='right') - 1
            p = packets[j]
            if ci < 0 or p['left_sequence'] != p['right_sequence'] or not p['left_est_deg'] or not p['right_est_deg']:
                continue
            f = frames.get(int(p['left_sequence']))
            if (not f or not all(f.get(k) for k in flags) or not 0 <= now-f['measurement_time_us']/1000 <= 75 or
                    not epoch <= f['control_observed_us'] <= epoch+publish[j]*1000+1):
                continue
            r = control[ci]
            g = np.searchsorted(t, ((int(r['body_rate_sample_time_us']) - epoch) & 0xffffffff)/1000)
            if g >= len(t) or not 0 <= now-t[g] <= 10:
                continue
            distance = -angle[g]
            returned = peak['peak_amplitude_deg'] - distance
            if returned > 2.75:
                break
            if returned < 2 or not .85 <= distance <= 12 or not 3 <= speed[g] <= 35:
                continue
            left, right = float(p['left_est_deg']), float(p['right_est_deg'])
            fore = float(r['roll_mekf_abs_deg']) - fore0
            if max(abs(left), abs(right)) > 20 or abs(fore) > 10:
                continue
            # Camera forward is positive. CAD hinge angles have the opposite sign.
            gap = pose(-left, -right, fore, angle[g])[1]
            if gap < 0:
                continue
            h = np.searchsorted(t, t[g] - 20, side='right') - 1
            if h < 0 or t[g]-t[h] > 30 or max(np.diff(t[h:g+1]), default=100) > 12:
                continue
            loss = (speed[h]-speed[g])*1000/(t[g]-t[h])
            # Freeze this first eligible snapshot. Once chosen, do not substitute
            # a later sample even when the future interval cannot be scored.
            if loss < 0:
                break
            low, high = np.searchsorted(t, [now, min(until, now + 200)])
            for end in range(low, high):
                if t[end]-t[end-1] > 12 or speed[end] < 0:
                    break
                if angle[end] < angle[g] + .5:
                    continue
                if angle[end] <= angle[end-1]:
                    break
                alpha = (angle[g] + .5 - angle[end-1])/(angle[end]-angle[end-1])
                end_ms = t[end-1] + alpha*(t[end]-t[end-1])
                if end_ms-now < 8 or any(o['output_end_ms'] > t[g] and o['output_start_ms'] < t[end] for o in outputs):
                    break
                end_speed = speed[end-1] + alpha*(speed[end]-speed[end-1])
                # Divisor 2*0.5°=1°; deceleration expressed in degrees/s².
                results.append(dict(run=run_id, peak_ms=pk, decision_ms=now, band_end_ms=end_ms,
                                    gyro_ms=t[g], exposure_ms=f['measurement_time_us']/1000,
                                    body_distance_deg=distance, speed_dps=speed[g], gap_mm=gap,
                                    foot_difference_deg=right-left, observed_decel=loss,
                                    next_decel=speed[g]**2-end_speed**2))
                break
            break
    return results


def passive_loss_report(root):
    """Fit on nine earlier trials and score on complete excluded trials."""
    local = root.resolve()
    rows = []
    for run_id in LOSS_TRAIN + LOSS_TEST:
        directory = local / str(run_id)
        if (directory/'decoded').is_dir():
            directory = directory/'decoded'
        rows.extend(passive_loss_bands(directory, run_id))
    def coefficients(group):
        counts = Counter(r['run'] for r in group)
        w = np.array([1/math.sqrt(counts[r['run']]) for r in group])
        x = np.array([[1., r['foot_difference_deg']] for r in group])
        return np.linalg.lstsq(x*w[:,None], np.array([r['next_decel'] for r in group])*w, rcond=None)[0]
    reports = {}
    for rid in LOSS_TRAIN + LOSS_TEST:
        c = coefficients([r for r in rows if r['run'] in LOSS_TRAIN and r['run'] != rid])
        reports[rid] = c.tolist()
        for r in rows:
            if r['run'] == rid:
                r['forecast'] = max(r['observed_decel'], c[0] + c[1]*r['foot_difference_deg'])
    score = {}
    for name, ids in [('earlier_leave_one_trial_out', LOSS_TRAIN), ('latest_held_out', LOSS_TEST)]:
        selected = [r for r in rows if r['run'] in ids]
        y, baseline, forecast = (np.array([r[k] for r in selected]) for k in ('next_decel','observed_decel','forecast'))
        # Positive-direction kinetic coefficient in µJ/(deg/s)^2, band width .5°.
        k = .1019214
        warned = forecast > baseline
        worsened = y > baseline
        score[name] = dict(count=len(selected), original_mae_uJ=float(k*np.abs(baseline-y).mean()),
                           forecast_mae_uJ=float(k*np.abs(forecast-y).mean()),
                           indications=int(np.sum(warned)), correct_indications=int(np.sum(warned & worsened)),
                           false_indications=int(np.sum(warned & ~worsened)), missed=int(np.sum(~warned & worsened)))
    return dict(scores=score, coefficients_per_test_run=reports, observations=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recordings_root', type=Path)
    parser.add_argument('--passive-loss', action='store_true', help='Check positive-direction loss over 0.5 deg of unpowered travel')
    args = parser.parse_args()
    result = passive_loss_report(args.recordings_root) if args.passive_loss else run(args.recordings_root)
    print(json.dumps(result, indent=2, allow_nan=False))
