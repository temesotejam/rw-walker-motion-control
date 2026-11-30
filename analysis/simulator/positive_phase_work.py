"""Audit a possible earlier positive drive using synchronized motor current and body rate.

Run on one or more decoded RWLOG directories with gait_turn.csv, for example:
    python analysis/simulator/positive_phase_work.py analysis/local/225896351/decoded

The first alert per return uses only data available at that instant. The comparison
then translates the subsequently measured positive current waveform, with exactly
the same integrated charge, along the observed roll trajectory. It is a timing
benchmark that knows the eventual waveform. It cannot predict walking, the changed
contact trajectory, or which pulse width would be selected before the crossing.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from contact_work_replay import GAIN, MOTOR_WORK
from transfer_rollout import CURRENT_TAU_MS, Walk, measurement_epoch


def observed_current(folder, epoch):
    samples = {}
    with (folder / 'timeseries.csv').open(encoding='utf-8-sig', newline='') as stream:
        for row in csv.DictReader(stream):
            if row['state_id'] == '3' and row['roller_current_valid'] == '1':
                stamp = int(row['roller_current_sample_time_us'])
                relative_ms = ((stamp - epoch + 2**31) % 2**32 - 2**31) / 1000
                samples[relative_ms] = float(row['roller_actual_current_mA'])
    if len(samples) < 2:
        raise ValueError(f'Missing current readback in {folder}')
    return np.array(sorted(samples.items())).T


def alert(walk, peak, before_ms, cycles):
    receipt = max(peak['peak_time_ms'], peak['peak_telemetry_capture_time_ms'])
    mask = ((walk.t >= receipt + 30) & (walk.t < before_ms) & walk.good &
            np.isfinite(walk.foot + walk.a0) & (walk.x < 0) & (walk.v > 5))
    for k in np.flatnonzero(mask):
        t = int(walk.t[k])
        distance, speed = -walk.x[k], walk.v[k]
        if 1000 * distance / speed > CURRENT_TAU_MS:
            continue
        # Constant recent deceleration must leave at least 5 deg/s at zero.
        if speed**2 - 2 * distance * max(0., -walk.a0[k]) < 25:
            continue
        if any(r['time_ms'] <= t <= r['output_end_ms'] + 5 for r in walk.records):
            continue
        last = next((c for c in reversed(cycles) if int(c['end_ms']) <= t), None)
        if last and last['reason'] == 'confirmed' and int(last['weak_side']) == -1:
            if (int(last['turn_sign']) == 1 and
                    t - int(last['end_ms']) <= int(last['end_ms']) - int(last['start_ms'])):
                return t
    return None


def measured_shift(walk, current, start, stop, advance):
    times, values = current
    if not (start >= times[0] and stop <= times[-1] and stop - start >= 30):
        return None
    t = np.arange(start, stop) + .5
    right = np.searchsorted(times, t)
    if np.any(times[right] - times[right-1] > 30):
        return None
    # Include the last IMU grid point on both sides of each interpolation.
    region = (walk.t >= start - advance - 5) & (walk.t <= stop + 5)
    if not np.any(region) or not np.all(walk.ygood[region]):
        return None
    current_ma = np.interp(t, times, values)
    base_rate = np.interp(t, walk.t, walk.yv)
    early_rate = np.interp(t - advance, walk.t, walk.yv)
    # Compare both the recorded current and the incremental response after
    # removing inherited current using the existing 70 ms coast-current model.
    inherited = np.interp(start, times, values) * np.exp(-(t - start) / 70.)
    scale = .001 * GAIN * MOTOR_WORK
    incremental = current_ma - inherited
    return {
        'observed_duration_ms': len(t),
        'translated_charge_mAs': .001 * float(np.sum(incremental)),
        'raw_work_change_uJ': scale * float(current_ma @ (early_rate - base_rate)),
        'incremental_work_base_uJ': scale * float(incremental @ base_rate),
        'incremental_work_early_uJ': scale * float(incremental @ early_rate),
        'incremental_work_change_uJ': scale * float(incremental @ (early_rate - base_rate)),
    }


def analyze(folder):
    run = json.loads((folder / 'header.json').read_bytes())['run_start_us']
    meta = json.loads((folder / 'metadata.json').read_bytes())
    walk = Walk(folder, run)
    with (folder / 'gait_turn.csv').open(encoding='utf-8-sig', newline='') as stream:
        cycles = list(csv.DictReader(stream))
    current = observed_current(folder, measurement_epoch(meta))
    zeros = {z['previous_peak_time_ms']: z['zero_cross_time_ms']
             for z in meta['energy_control_autonomous_zero_cross_events']
             if z['event_kind'] == 'energy_control_zero_cross'}
    alerts = []
    for i, peak in enumerate(walk.peaks):
        if peak['physical_peak_side'] != -1:
            continue
        next_peak = walk.peaks[i+1]['peak_time_ms'] if i+1 < len(walk.peaks) else int(walk.t[-1])
        source = peak['peak_time_ms']
        zero = zeros.get(source)
        candidate = alert(walk, peak, zero or next_peak, cycles)
        if candidate is None:
            continue
        row = {'source_peak_ms': source, 'alert_ms': candidate, 'real_zero_ms': zero}
        alerts.append(row)
        if not zero:
            row['outcome'] = ('no_recorded_zero' if i+1 < len(walk.peaks)
                              else 'recording_ended_before_outcome')
            continue
        main = next((a for a in walk.records if a['peak_ms'] == source and a['side'] == 1
                     and abs(a['time_ms'] - zero) <= 8 and not any(
                         a[k] for k in ('return_event', 'optional', 'rescue'))), None)
        if main is None:
            row['outcome'] = 'no_applied_positive_main'
            continue
        start = main['output_start_ms']
        advance = start - (candidate + 3)
        other = [a for a in walk.records if a is not main]
        if advance <= 0:
            row['outcome'] = 'too_late'
            continue
        if any(a['output_start_ms'] < candidate + 3 + main['actual_elapsed_ms'] and
               a['output_end_ms'] > candidate + 3 for a in other):
            row['outcome'] = 'intervening_drive'
            continue
        stop = min([next_peak] + [a['output_start_ms'] for a in other if a['output_start_ms'] > start])
        result = measured_shift(walk, current, start, stop, advance)
        row['advance_ms'] = advance
        row['outcome'] = 'evaluated' if result else 'insufficient_samples'
        if result:
            row.update(result)
    valid = [r['incremental_work_change_uJ'] for r in alerts if r['outcome'] == 'evaluated']
    return {'run_start_us': run, 'alerts': len(alerts), 'evaluated': len(valid),
            'positive_work_change': sum(v > 0 for v in valid),
            'median_work_change_uJ': float(np.median(valid)) if valid else None,
            'events': alerts}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('decoded', nargs='+', type=Path)
    args = parser.parse_args()
    print(json.dumps([analyze(folder) for folder in args.decoded], indent=2, allow_nan=False))
