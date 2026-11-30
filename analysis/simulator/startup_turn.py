"""Predict the early change of heading for walkers that complete the first cycles.

Train on decoded +300 mA, 100 ms starts. Time starts at the first recognized
roll peak. Each row then covers two alternating half-cycles in gait_turn.csv.
A positive foot imbalance means larger right-leg swing; positive yaw is a
physical left turn. Reverse-start variations are hypotheses, not calibrated
reverse-start predictions. The model does not decide if another step occurs.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def read_run(folder, cycles):
    header = json.loads((folder / 'header.json').read_bytes())
    metadata = json.loads((folder / 'metadata.json').read_bytes())
    starts = [row for row in metadata['energy_control_autonomous_zero_cross_events']
              if row['event_kind'] == 'strong_start_kick' and row['output_executed']]
    if len(starts) != 1 or (starts[0]['pulse_width_ms'], starts[0]['command_current_mA'],
                            starts[0]['q_command_direction']) != (100, 300, -1):
        raise ValueError(f'Expected the recorded normal 100 ms strong start in {folder}')
    peaks = metadata['energy_control_autonomous_peak_events']
    needed = 2 * cycles + 1
    if [p['physical_peak_side'] for p in peaks[:needed]] != [(-1)**k for k in range(needed)]:
        raise ValueError(f'Incomplete or nonalternating startup in {folder}')
    with (folder / 'gait_turn.csv').open(encoding='utf-8-sig', newline='') as stream:
        windows = list(csv.DictReader(stream))[:cycles]
    if len(windows) != cycles:
        raise ValueError(f'Expected {cycles} completed cycles in {folder}')
    imbalance, yaw = [], []
    last = None
    for k, window in enumerate(windows):
        start, middle, end = [int(window[j]) for j in ('start_ms', 'mid_ms', 'end_ms')]
        peak_times = [p['peak_time_ms'] for p in peaks[2*k:2*k+3]]
        if (not start < middle < end or (last is not None and last != start) or
                max(abs(a-b) for a,b in zip((start, middle, end), peak_times)) > 50):
            raise ValueError(f'Discontinuous or misaligned complete cycle in {folder}')
        left, right, turn = [float(window[j]) for j in ('left_swing_deg','right_swing_deg','yaw_delta_deg')]
        if not all(np.isfinite([left, right, turn])) or min(left, right) < 0:
            raise ValueError(f'Missing foot span or yaw in {folder}')
        imbalance.append(right-left)
        yaw.append(turn)
        last = end
    frames = [f for f in metadata['foot_frames']
              if all(f[k] for k in ('frame_valid','timestamp_valid','zero_ready','left_valid','right_valid',
                                    'left_control_range_ok','right_control_range_ok'))]
    anchor = next((f for f in frames if f['state_id']==3 and f['measurement_time_us']>=0),None)
    if anchor is None:
        raise ValueError(f'No calibrated foot-camera clock in {folder}')
    epoch = anchor['frame_us']-anchor['measurement_time_us']
    t = np.array([((f['frame_us']-epoch+2**31) % 2**32 - 2**31)/1000 for f in frames])
    right = np.array([f['right_deg'] for f in frames])
    peak_ms = peaks[1]['peak_time_ms']
    j = np.searchsorted(t, peak_ms)
    standing = right[(t>=-150)&(t<=0)]
    if (len(standing)<2 or np.any(np.diff(t)<=0) or j==0 or j==len(t) or t[j]-t[j-1]>75):
        raise ValueError(f'Inadequate early foot observations in {folder}')
    first_swing = float(np.interp(peak_ms, t, right)-np.median(standing))
    return dict(run=header['run_start_us'], first_right_swing_deg=first_swing, spans=imbalance,
                yaw_delta_deg=yaw, start_ms=int(windows[0]['start_ms']), end_ms=last)


def fit(runs):
    """Identify one two-cycle launch transient and one recurrent swing equation."""
    seed = np.array([r['first_right_swing_deg'] for r in runs])
    x = np.array([r['spans'] for r in runs])
    yaw = np.array([r['yaw_delta_deg'] for r in runs])
    if np.any(seed<=0) or not np.any(x[:,0]):
        raise ValueError('No usable normal first-swing seed')
    seed_scale = np.dot(seed,x[:,0])/np.dot(seed,seed)
    second_scale = np.dot(x[:,0],x[:,1])/np.dot(x[:,0],x[:,0])
    def line(predictor, response):
        a = np.column_stack((np.ones(predictor.size),predictor.ravel()))
        coefficients, _, rank, _ = np.linalg.lstsq(a, response.ravel(), rcond=None)
        if rank != 2:
            raise ValueError('Training samples do not identify slope and intercept')
        return coefficients.tolist()
    return dict(normal_first_swing_deg=float(np.median(seed)), seed_scale=seed_scale,
                second_scale=second_scale, foot_intercept_and_memory=line(x[:,1:-1],x[:,2:]),
                yaw_intercept_and_slope=line(x,yaw))


def rollout(model, seed, bias, cycles):
    """Start with signed first ordinary swing; then propagate without new observations."""
    intercept, memory = model['foot_intercept_and_memory']
    offset, slope = model['yaw_intercept_and_slope']
    x = [model['seed_scale']*seed]
    x.append(model['second_scale']*x[0])
    while len(x)<cycles:
        x.append(intercept*bias+memory*x[-1])
    step = [offset*bias+slope*value for value in x]
    return dict(signed_first_swing_deg=float(seed), bias=float(bias), spans=x,
                yaw_delta_deg=step, yaw_deg=np.cumsum(step).tolist())


def evaluate(training, evaluation, cycles):
    model = fit(training)
    prediction = rollout(model,model['normal_first_swing_deg'],1.,cycles)
    final = prediction['yaw_deg'][-1]
    average = np.mean([sum(r['yaw_delta_deg']) for r in training])
    rows = []
    for r in evaluation:
        actual = np.cumsum(r['yaw_delta_deg'])
        rows.append(dict(run=r['run'], start_ms=r['start_ms'], end_ms=r['end_ms'],
                         yaw_deg=actual.tolist(), predicted_yaw_deg=prediction['yaw_deg'],
                         final_error_deg=float(final-actual[-1]),
                         training_mean_final_error_deg=float(average-actual[-1]),
                         mean_absolute_curve_error_deg=float(np.abs(actual-prediction['yaw_deg']).mean())))
    return rows


def compare(training, evaluation, left_swing, cycles):
    if len(training)<3 or not evaluation:
        raise ValueError('Provide at least three training runs and one separate evaluation run')
    if len(set(r['run'] for r in training+evaluation)) != len(training)+len(evaluation):
        raise ValueError('Training and evaluation must each contain distinct runs, with no overlap')
    if not left_swing or not all(np.isfinite(v) and v>=0 for v in left_swing):
        raise ValueError('Reverse-start left-swing amplitudes must be finite and nonnegative')
    baseline = fit(training)
    folds = [evaluate(training[:i]+training[i+1:], [r],cycles)[0] for i,r in enumerate(training)]
    def accuracy(rows):
        return dict(final_yaw_mae_deg=float(np.mean([abs(r['final_error_deg']) for r in rows])),
                    training_mean_final_mae_deg=float(np.mean([abs(r['training_mean_final_error_deg']) for r in rows])),
                    cycle_curve_mae_deg=float(np.mean([r['mean_absolute_curve_error_deg'] for r in rows])))
    held = evaluate(training,evaluation,cycles)
    cases = {}
    for name,h in [('fixed',1.),('no_net_bias',0.),('reversed',-1.)]:
        cases[name] = [rollout(baseline,-v,h,cycles) for v in left_swing]
    return dict(cycles=cycles, reference='yaw at first roll peak, one increment per pair of half-cycles',
                model=baseline, training_runs=[r['run'] for r in training], evaluation=held,
                leave_one_run_out=dict(scores=accuracy(folds), rows=folds), held_out_scores=accuracy(held),
                reverse=cases, independent_start_signs_in_training=1)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--train', required=True, type=Path, nargs='+')
    parser.add_argument('--evaluate', required=True, type=Path, nargs='+')
    parser.add_argument('--cycles', type=int, default=6, choices=range(4,9))
    parser.add_argument('--reverse-left-swing', type=float, nargs='+', required=True,
                        help='assumed first major left swing from standing in degrees; zero means negligible leg swing')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = compare([read_run(p,args.cycles) for p in args.train],
                     [read_run(p,args.cycles) for p in args.evaluate],args.reverse_left_swing,args.cycles)
    report = json.dumps(result,indent=2,allow_nan=False)
    if args.output:
        args.output.write_text(report+'\n',encoding='utf-8')
    else:
        print(report)
