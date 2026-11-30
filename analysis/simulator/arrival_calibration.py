"""Fit past ZERO arrivals and replay the firmware selector on decoded runs."""
import csv
import json
import math
import subprocess
import tempfile
from itertools import combinations
from pathlib import Path

import numpy as np


HERE = Path(__file__).resolve().parent
TRAIN = {69501075, 224021399, 69728952, 205922296, 50784949, 52400264, 45820669, 239670034}
HOLD = {33125639, 216664125}
FIELDS = 'run zero_ms rate_dps q_mas previous_peak_deg next_peak_deg original_ms old_predicted_deg target_deg i0_ma goal_ma tau_s'.split()
Q_LIMIT = 13.27138  # positive-side training range of the inherited Q model


def extract(directories):
    rows = []
    seen = set()
    for folder in directories:
        header = json.loads((folder / 'header.json').read_text(encoding='utf8'))
        run = int(header['run_start_us'])
        if run in seen or run not in TRAIN | HOLD:
            raise ValueError(f'Unexpected or duplicate run {run}')
        seen.add(run)
        data = json.loads((folder / 'metadata.json').read_text(encoding='utf8'))
        with (folder / 'walking_energy.csv').open(encoding='utf8', newline='') as f:
            audit = list(csv.DictReader(f))
        events = data['energy_control_autonomous_zero_cross_events']
        peaks = data['energy_control_autonomous_peak_events']
        for event in events:
            if event['event_kind'] != 'energy_control_zero_cross' or event['physical_next_peak_side'] != 1:
                continue
            t, previous = event['zero_cross_time_ms'], event['previous_peak_time_ms']
            peak = next((p for p in peaks if p['peak_time_ms'] > t), None)
            if not peak or peak['physical_peak_side'] != 1 or peak['peak_time_ms'] - t > 750:
                continue
            if any(e is not event and e['output_executed'] and previous < e['zero_cross_time_ms'] < peak['peak_time_ms'] for e in events):
                continue
            matches = [a for a in audit if a['side']=='1' and a['optional']=='False' and a['rescue']=='False'
                       and int(a['peak_ms'])==previous and abs(int(a['time_ms'])-t)<=8]
            if len(matches)!=1:
                raise ValueError(f'Ambiguous energy audit for run {run} time {t}')
            a = matches[0]
            powered = bool(event['output_executed'])
            if powered and (a['planned_duration_completed']!='True' or a['completion_valid']!='True'):
                continue
            rows.append(dict(zip(FIELDS, [run, t, event['zero_cross_abs_rate_dps'], event['q_effective_pred_mA_s'] if powered else 0,
                event['previous_peak_amplitude_deg'], peak['peak_amplitude_deg'], event['pulse_width_ms'] if powered else 0,
                event['predicted_next_peak_amplitude_deg'], event['startup_target_deg'], event['aligned_initial_current_mA'],
                event['predicted_current_goal_mA'],event['predicted_current_rise_tau_s']])))
    if seen != TRAIN | HOLD:
        raise ValueError(f'Missing runs {(TRAIN | HOLD) - seen}')
    return sorted(rows, key=lambda r: (r['run'],r['zero_ms']))


def potential(deg):
    a=abs(math.radians(deg))
    r,h,x=.150,.120,.005
    center=math.sqrt(r*r-x*x)
    s=math.sin(a/2)**2
    dh=-2*h*s+x*math.sin(a) if a<=math.asin(x/r) else r-center+2*(center-h)*s
    return .1997*9.80665*dh


def angle(energy):
    lo,hi=0.,math.degrees(math.asin(.045/.15))
    for _ in range(40):
        mid=(lo+hi)/2
        if potential(mid)<energy: lo=mid
        else: hi=mid
    return (lo+hi)/2


def features(r,with_previous=False):
    w=math.radians(r['rate_dps'])
    f=[1.,w*w,w*r['q_mas']]
    return f+[potential(r['previous_peak_deg'])] if with_previous else f


def fit(rows,with_previous=False):
    # Nonnegative least squares on the small set of active coefficient subsets.
    x=np.array([features(r,with_previous) for r in rows])
    y=np.array([potential(r['next_peak_deg']) for r in rows])
    best=np.zeros(x.shape[1]); best_error=y@y
    for size in range(1,x.shape[1]+1):
        for subset in combinations(range(x.shape[1]),size):
            coefficients=np.linalg.lstsq(x[:,subset],y,rcond=None)[0]
            if min(coefficients)<0: continue
            residual=x[:,subset]@coefficients-y
            if residual@residual<best_error:
                best_error=residual@residual; best=np.zeros(x.shape[1]); best[list(subset)]=coefficients
    return best


def recording_folders(paths):
    if len(paths) == 1 and not (paths[0] / 'header.json').is_file():
        paths = sorted(p for p in paths[0].iterdir() if (p / 'header.json').is_file())
    folders = {}
    for path in paths:
        run = json.loads((path / 'header.json').read_text(encoding='utf-8'))['run_start_us']
        if run not in TRAIN | HOLD:
            continue
        if run in folders:
            raise ValueError(f'Duplicate {run}; pass the ten individual recording folders')
        folders[run] = path
    if set(folders) != TRAIN | HOLD:
        raise ValueError(f'Missing recordings: {(TRAIN | HOLD) - set(folders)}')
    return folders


def firmware_choices(rows):
    fields = 'rate_dps previous_peak_deg target_deg i0_ma goal_ma tau_s original_ms'.split()
    payload = ''.join(' '.join(str(row[k]) for k in fields) + '\n' for row in rows)
    with tempfile.TemporaryDirectory() as directory:
        exe = Path(directory) / 'verify_arrival.exe'
        subprocess.run(['g++', '-std=c++17', '-O2', '-I', HERE.parents[1] / 'src',
                        HERE / 'arrival_calibration.cpp', '-o', exe], check=True)
        output = subprocess.run([exe], input=payload, capture_output=True, text=True, check=True)
    lines = output.stdout.splitlines()
    if len(lines) != len(rows):
        raise ValueError('Incomplete firmware replay')
    return [(bool(int(line.split()[0])), int(line.split()[1])) for line in lines]


def right_phase_rows(folder, cutoff_s):
    """One physical negative ZERO and its first confirmed peak per unassisted pulse."""
    meta = json.loads((folder / 'metadata.json').read_bytes())
    block = meta['walking_energy']
    if block.get('truncated') or len(block['records']) != block['total']:
        raise ValueError(f'Incomplete energy events in {folder}')
    zeros = {z['previous_peak_time_ms']: z for z in meta['energy_control_autonomous_zero_cross_events']
             if z['event_kind'] == 'energy_control_zero_cross' and z['physical_next_peak_side'] == -1}
    pulses = {a['peak_ms']: a for a in block['records'] if a['side'] == -1 and not
              (a['optional'] or a['rescue'] or a['return_event'] or a['assisted_cycle'])}
    peaks = meta['energy_control_autonomous_peak_events']
    rows = []
    for depart, arrive in zip(peaks, peaks[1:]):
        start, end = depart['peak_time_ms'], arrive['peak_time_ms']
        pulse, zero = pulses.get(start), zeros.get(start)
        if not pulse or not zero or depart['physical_peak_side'] != 1 or arrive['physical_peak_side'] != -1:
            continue
        if not (pulse['valid'] and pulse['executed'] and pulse['completion_valid']
                and pulse['planned_duration_completed'] and arrive['pending_command_matched']):
            continue
        t = pulse['time_ms']
        if not (3500 < t < cutoff_s * 1000 and 60 < end - t < 600 and pulse['output_end_ms'] < end):
            continue
        # t and rate are available when issuing the command. The next peak is the outcome.
        rows.append((t - start, zero['zero_cross_abs_rate_dps'] ** 2,
                     pulse['available_j'] + pulse['output_work_pred_j'], arrive['peak_amplitude_deg']))
    if not rows:
        raise ValueError(f'No matched unassisted negative ZERO after startup in {folder}')
    return np.array(rows)


def evaluate_right_phase(train, holdout, cutoff):
    """Fit missing arrival energy in microjoules on whole runs and score untouched runs."""
    folders = list(train) + list(holdout)
    if len(folders) != len(cutoff) or not all(math.isfinite(s) and s > 3.5 for s in cutoff):
        raise ValueError('Provide one valid upper event time in seconds per input, in order')
    ids = [json.loads((p / 'header.json').read_bytes())['run_start_us'] for p in folders]
    if len(set(ids)) != len(ids):
        raise ValueError('A recording appears more than once')
    samples = [right_phase_rows(p, limit) for p, limit in zip(folders, cutoff)]
    def basis(rows):
        return np.column_stack([np.ones(len(rows)), rows[:, :2]])
    older = np.concatenate(samples[:len(train)])
    energy_gap = (np.array([potential(a) for a in older[:, 3]]) - older[:, 2]) * 1e6
    coeff, _, rank, _ = np.linalg.lstsq(basis(older), energy_gap, rcond=None)
    if rank != 3:
        raise ValueError('Insufficient variation in approach time and speed')
    report = {'training_events': len(older), 'coefficients_uJ_ms_dps_squared': coeff.tolist(), 'holdout': []}
    for run, rows in zip(ids[len(train):], samples[len(train):]):
        delta = basis(rows) @ coeff * 1e-6
        def mae(joules):
            return float(np.mean([abs(angle(j) - real) for j, real in zip(joules, rows[:, 3])]))
        report['holdout'].append(dict(run=run, events=len(rows), original_mae_deg=mae(rows[:, 2]),
                                      corrected_mae_deg=mae(rows[:, 2] + delta)))
    return report


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=evaluate_right_phase.__doc__)
    parser.add_argument('--train', nargs='+', required=True, type=Path, help='decoded training directories')
    parser.add_argument('--holdout', nargs='+', required=True, type=Path, help='decoded validation directories')
    parser.add_argument('--cutoff', nargs='+', required=True, type=float, help='last ZERO time, seconds, per directory')
    args = parser.parse_args()
    print(json.dumps(evaluate_right_phase(args.train, args.holdout, args.cutoff), indent=2))
