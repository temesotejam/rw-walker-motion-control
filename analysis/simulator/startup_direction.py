"""Replay the first wheel impulse as an effective local roll oscillator.

Input directories are RWLOG decoder outputs. Supply distinct training and evaluation
runs of the same +300 mA, 100 ms startup. The counterfactual reverses measured
current (including its decay) while keeping the initial body state. Rollouts stop
at the first physical return through zero. No later motor input, sustained gait,
ground friction coefficient, or displacement is inferred.

    python analysis/simulator/startup_direction.py --train A/decoded B/decoded \
        --evaluate C/decoded --output startup.json
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from transfer_rollout import measurement_epoch


def load_start(folder):
    metadata = json.loads((folder / 'metadata.json').read_bytes())
    run_id = json.loads((folder / 'header.json').read_bytes())['run_start_us']
    epoch = measurement_epoch(metadata)
    events = metadata['energy_control_autonomous_zero_cross_events']
    kicks = [e for e in events if e['event_kind'] == 'strong_start_kick' and e['output_executed']]
    zeros = [e for e in events if e['event_kind'] == 'energy_control_zero_cross']
    peaks = metadata['energy_control_autonomous_peak_events']
    if (epoch is None or len(kicks) != 1 or kicks[0]['pulse_width_ms'] != 100
            or len(zeros) < 2 or [p['physical_peak_side'] for p in peaks[:2]] != [1, -1]):
        raise ValueError(f'Expected a timestamped positive startup and two alternating peaks in {folder}')
    imu, current, ticks = {}, {}, {}
    command_edges = []
    with (folder / 'timeseries.csv').open(newline='', encoding='utf-8-sig') as stream:
        for r in csv.DictReader(stream):
            if r['state_id'] != '3':
                continue
            tick = int(r['t_test_ms'])
            if tick > 1500:
                break
            cmd = int(r['roller_applied_current_mA'])
            if not command_edges or command_edges[-1][1] != cmd:
                command_edges.append((tick, cmd))
            stamp = int(r['body_rate_sample_time_us'] or 0)
            if stamp and r['pitch_mekf_detector_relative_deg'] and r['gy_dps'] and r['mekf_bias_y_dps']:
                ms = ((stamp - epoch + 2**31) % 2**32 - 2**31) / 1000
                if ms not in imu:
                    rate = (float(r['gy_dps']) - float(r['mekf_bias_y_dps'])) * metadata['mekf_gyro_y_scale']
                    imu[ms] = (float(r['pitch_mekf_detector_relative_deg']), rate)
                    ticks[ms] = tick
            if r['roller_current_valid'] == '1' and r['roller_actual_current_mA']:
                stamp = int(r['roller_current_sample_time_us'])
                ms = ((stamp - epoch + 2**31) % 2**32 - 2**31) / 1000
                current[ms] = float(r['roller_actual_current_mA'])
    edges = [e for e in command_edges if e[1] != 0]
    if not edges or edges[0][1] != 300:
        raise ValueError(f'No applied +300 mA startup in {folder}')
    kick_end = next((ms for ms, cmd in command_edges if cmd == 0 and ms > edges[0][0]), None)
    if kick_end is None or not 95 <= kick_end - edges[0][0] <= 110:
        raise ValueError(f'Unexpected applied startup duration in {folder}')
    start = int(zeros[0]['zero_cross_time_ms'])
    end = int(zeros[1]['zero_cross_time_ms'])
    if not (kick_end < peaks[0]['peak_time_ms'] < start < peaks[1]['peak_time_ms'] < end):
        raise ValueError(f'Unexpected event order in {folder}')
    if not current or not imu:
        raise ValueError(f'Missing startup telemetry in {folder}')
    ts = np.array(sorted(imu))
    angles, rates = np.array([imu[t] for t in ts]).T
    tc, measured = np.array(sorted(current.items())).T
    if (ts[0] > 10 or tc[0] > 30 or ts[-1] < end or tc[-1] < end or
            np.diff(ts[(0 <= ts) & (ts <= end)]).max() > 30 or
            np.diff(tc[(0 <= tc) & (tc <= end)]).max() > 80):
        raise ValueError(f'Insufficient timestamp coverage for the first two excursions in {folder}')
    grid = np.arange(end + 701, dtype=float)
    return dict(run=run_id, a=np.interp(grid, ts, angles), v=np.interp(grid, ts, rates),
                i=np.interp(grid, tc, measured), current_times=tc, ticks=ticks, kick_end=kick_end,
                zeros=zeros[:2], peaks=peaks[:2])


def segment(run, phase):
    start = 0 if phase == 0 else run['zeros'][0]['zero_cross_time_ms']
    end = run['zeros'][phase]['zero_cross_time_ms']
    return int(start), int(end)


def equilibrium(run, reference):
    return run['a'][0] if reference == 'rest' else 0.


def isolated_current(run, end):
    # Never interpolate across the next ZERO command, even when current
    # telemetry brackets the crossing sparsely. Extend only the coast tail.
    last_clean = run['current_times'][run['current_times'] < end][-1]
    cut = min(end-12, int(np.floor(last_clean)))
    current = run['i'].copy()
    current[cut:] = current[cut] * np.exp(-np.arange(len(current)-cut) / 70.)
    return current


def fit(runs, phase, reference):
    """Fit velocity increments over 30 ms windows, 12 ms apart."""
    design, observed = [], []
    for run in runs:
        start, end = segment(run, phase)
        idx = np.arange(start, end - 6)
        v = run['v'][idx]
        terms = np.column_stack((isolated_current(run, end)[idx], -v,
                                 equilibrium(run, reference) - run['a'][idx]))
        primitive = .001 * np.cumsum(terms, axis=0)
        begin = np.arange(0, len(idx) - 30, 12)
        design.extend(primitive[begin+30] - primitive[begin])
        observed.extend(v[begin+30] - v[begin])
    coeff, _, rank, _ = np.linalg.lstsq(design, observed, rcond=None)
    if rank != 3 or min(coeff) <= 0:
        raise ValueError(f'No identifiable stable oscillator for {reference}, phase {phase}')
    return coeff


def first_recognized_peak(run, angles, rates, outward_seed=False):
    """Replay the first-peak tracker at logged IMU times, optionally gating its seed."""
    side, confirm = 0, 0
    maximum, peak_tick = 0., 0
    grid = np.arange(len(angles))
    for stamp, tick in sorted(run['ticks'].items()):
        if tick <= run['kick_end'] or stamp < 0 or stamp > len(angles)-1:
            continue
        angle = float(np.interp(stamp, grid, angles))
        rate = float(np.interp(stamp, grid, rates))
        if angle == 0 or (not side and outward_seed and angle*rate <= 0):
            continue
        if not side or (np.sign(angle) == side and abs(angle) >= maximum):
            side, maximum, peak_tick, confirm = np.sign(angle), abs(angle), tick, 0
        elif abs(angle) < maximum and np.sign(rate) == -side:
            confirm += 1
            if confirm == 3:
                return dict(side=int(side), deg=side*maximum, peak_ms=peak_tick, confirmed_ms=tick)
        else:
            confirm = 0
    return None


def simulate(run, phase, coeff, reference, reverse=False):
    start, end = segment(run, phase)
    current = isolated_current(run, end)
    sign = -1 if reverse else 1
    direction = sign if phase == 0 else -sign
    gain, damping, restoring = coeff
    eq = equilibrium(run, reference)
    angles, rates = [run['a'][start]], [run['v'][start]]
    peak = crossed = None
    for ms in range(start, start+700):
        x, v = angles[-1], rates[-1]
        vn = v + .001 * (gain * sign * current[ms] - damping * v - restoring * (x-eq))
        xn = x + .0005 * (v + vn)
        angles.append(xn)
        rates.append(vn)
        if peak is None and ms > start+40 and direction*v > 0 >= direction*vn:
            peak = dict(ms=ms, deg=x)
        if peak and direction*x > 0 >= direction*xn:
            fraction = x / (x-xn)
            crossed = dict(ms=ms+fraction, rate_dps=v+fraction*(vn-v))
            break
    result = dict(peak=peak, next_zero=crossed)
    if phase == 0:
        result['model_angle_100_ms_deg'] = angles[100]
        result['recognized_first_peak'] = first_recognized_peak(run, angles, rates)
        result['recognized_with_outward_seed'] = first_recognized_peak(run, angles, rates, outward_seed=True)
    return result


def analyze_run(run, fitted, reference):
    baseline, moving = fitted
    actual = []
    for p, z in zip(run['peaks'], run['zeros']):
        actual.append(dict(peak=dict(ms=p['peak_time_ms'], deg=p['detector_peak_angle_deg']),
                           next_zero=dict(ms=z['interpolated_crossing_time_ms'], rate_dps=z['zero_cross_rate_dps'])))
    end = int(run['zeros'][0]['zero_cross_time_ms'])
    angles, rates = run['a'][:end+1], run['v'][:end+1]
    actual[0]['recognized_first_peak'] = first_recognized_peak(run, angles, rates)
    actual[0]['recognized_with_outward_seed'] = first_recognized_peak(run, angles, rates, outward_seed=True)
    return dict(run=run['run'], initial_angle_deg=run['a'][0], actual=actual,
                recorded_start=simulate(run, 0, baseline, reference),
                recorded_negative=simulate(run, 1, moving, reference),
                reversed_start=simulate(run, 0, baseline, reference, reverse=True),
                reversed_with_moving_negative_gain=simulate(run, 0, moving, reference, reverse=True))


def score(rows, key, phase):
    out = {}
    for event, quantity in [('peak', 'deg'), ('peak', 'ms'), ('next_zero', 'ms'), ('next_zero', 'rate_dps')]:
        errors = [r[key][event][quantity]-r['actual'][phase][event][quantity]
                  for r in rows if r[key][event] is not None]
        out[event+'_'+quantity] = dict(count=len(errors), mae=float(np.mean(np.abs(errors))) if errors else None)
    return out


def replay(train, evaluate):
    if len(train) < 2 or len({w['run'] for w in train+evaluate}) != len(train+evaluate):
        raise ValueError('Use at least two training runs and disjoint evaluation runs')
    result = {}
    for reference in ('rest', 'mechanical_zero'):
        coeff = [fit(train, p, reference) for p in (0, 1)]
        folds = []
        for run in train:
            other = [w for w in train if w is not run]
            folds.append(analyze_run(run, [fit(other, p, reference) for p in (0, 1)], reference))
        held = [analyze_run(w, coeff, reference) for w in evaluate]
        stats = {name: {k: score(rows, k, p) for p,k in enumerate(('recorded_start','recorded_negative'))}
                 for name,rows in [('leave_one_training_run_out', folds), ('held_out', held)]}
        # Use measured angle/rate and exactly the same logged sample grid for
        # both detectors. A later confirmation tick can reflect unwritten IMU samples.
        detector_check = []
        for row in folds + held:
            a = row['actual'][0]
            detector_check.append(dict(run=row['run'], recorded=a['peak'],
                                       stock=a['recognized_first_peak'],
                                       outward=a['recognized_with_outward_seed']))
        result[reference] = dict(gain_damping_restoring=[b.tolist() for b in coeff],
                                 scores=stats, measured_first_peak_check=detector_check, evaluation=held)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--train', type=Path, nargs='+', required=True)
    parser.add_argument('--evaluate', type=Path, nargs='+', required=True)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = replay([load_start(f) for f in args.train], [load_start(f) for f in args.evaluate])
    output = json.dumps(report, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(output + '\n', encoding='utf-8')
    else:
        print(output)
