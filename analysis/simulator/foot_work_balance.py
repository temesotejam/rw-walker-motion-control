"""Replay equal and opposite changes in wheel work on a pair of ordinary ZEROs.

The foot error comes only from images available before the pair. The capacity
at its second ZERO and both following peaks are retrospective measurements.
This estimates an upper bound at the recorded timing, not a closed-loop walk.
"""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import median

from arrival_calibration import angle, potential


# Positive body half-cycle swings the left foot. Parameters were fitted on
# earlier trials 58540203 and 168252285, not on the two energy7 recordings.
ONSET = {1: 3.90, -1: 3.45}  # body angle, degrees
PEAK_GAIN = {1: .5788042, -1: 1.0961082}  # peak energy / modeled command work
FOOT_GAIN = 1.96                        # foot degrees / body degree above onset
WORK_GAIN = .0342528834                 # J / (rad/s * A s)
Q_MIN, Q_MAX = .352383703, 17.34774971  # calibrated positive charge, mA s
RATE_MIN, RATE_MAX = 7.822225571, 44.548332214


def slope(side, reference_foot_deg=4.):
    theta = ONSET[side] + reference_foot_deg / FOOT_GAIN
    joules_per_degree = (potential(theta + .01) - potential(theta - .01)) / .02
    return FOOT_GAIN * PEAK_GAIN[side] / joules_per_degree


GAIN = 1. / (slope(1) + slope(-1))  # command J / degree of foot difference


def split_work(right_minus_left, left_room, right_room, left_spare, right_spare):
    """Signed change in left-swing work. The right-swing change is its negative."""
    wanted = GAIN * right_minus_left
    return (min(wanted, max(0., left_room), max(0., right_spare)) if wanted >= 0
            else -min(-wanted, max(0., right_room), max(0., left_spare)))


def limits(audit, zero):
    # Allow the entire calibrated charge interval even when the time or wheel
    # guard prevents using it. Thus a zero upper bound is especially informative.
    rate = zero['zero_cross_abs_rate_dps']
    q = audit['output_q_pred_mas']
    if q is None or not (Q_MIN <= q <= Q_MAX and RATE_MIN <= rate <= RATE_MAX):
        return None
    bias = audit['arrival_bias_j'] or 0.
    def model(charge):
        nominal = WORK_GAIN * math.radians(rate) * charge * .001
        return nominal + max(-.5 * nominal, min(.5 * nominal, bias))
    if abs(model(q) - audit['output_work_pred_j']) > 1.e-8:
        raise ValueError(f"logged work disagrees with the replay at {audit['time_ms']} ms")
    # Keep an active donor pulse within calibration even after trimming it.
    return max(0., model(Q_MAX) - model(q)), max(0., model(q) - model(Q_MIN))


def analyze(folder, until_s):
    meta = json.loads((folder / 'metadata.json').read_bytes())
    if meta['walking_energy']['work_model'] != 'fixed_coast_plus_rate_charge':
        raise ValueError('expected the event work model')
    with (folder / 'gait_turn.csv').open(encoding='utf8', newline='') as stream:
        gait = list(csv.DictReader(stream))
    peaks = meta['energy_control_autonomous_peak_events']
    zeros = [z for z in meta['energy_control_autonomous_zero_cross_events']
             if z['event_kind'] == 'energy_control_zero_cross']
    zero = {z['previous_peak_time_ms']: z for z in zeros}
    if len(zero) != len(zeros):
        raise ValueError('duplicate ordinary ZERO for a departure peak')
    frames = [f for f in meta['foot_frames'] if f['timestamp_valid'] and f['frame_valid']
              and f['zero_ready'] and f['left_valid'] and f['right_valid']
              and f['state_id'] == 3 and f['measurement_time_us'] >= 0
              and f['control_observed_us'] >= f['frame_us'] > 0
              and all(isinstance(f.get(k),(float,int)) and math.isfinite(f[k])
                      for k in ('left_deg','right_deg'))]
    energy = meta['walking_energy']
    if energy.get('truncated') or len(energy['records']) != energy['total']:
        raise ValueError('incomplete energy records')
    main = {a['peak_ms']: a for a in energy['records'] if a['valid'] and not
            (a['return_event'] or a['optional'] or a['rescue'])}

    def measured(p, before_ms):
        # Read the closest observed angle within one 40-Hz period of the peak.
        # Convert receipt time to the measurement clock for the causality test.
        field = 'left_deg' if p['physical_peak_side'] == 1 else 'right_deg'
        admissible = [f for f in frames if abs(f['measurement_time_us'] - 1000*p['peak_time_ms']) <= 25000
                      and f['measurement_time_us'] + f['control_observed_us'] - f['frame_us'] <= 1000*before_ms]
        if admissible:
            return min(admissible, key=lambda f: abs(f['measurement_time_us']-1000*p['peak_time_ms']))[field]

    pairs = []
    confirmed = 0
    eligible_rate_charge = 0
    for i in range(1, len(peaks) - 2):
        prev, start, middle, end = peaks[i-1:i+3]
        if [p['physical_peak_side'] for p in (prev,start,middle,end)] != [-1,1,-1,1]:
            continue
        if end['peak_time_ms'] > until_s * 1000:
            continue
        anchors = [start['peak_time_ms'], middle['peak_time_ms']]
        if any(t not in zero or t not in main for t in anchors):
            continue
        cuts = [main[t] for t in anchors]
        for t,a,side in zip(anchors,cuts,(-1,1)):
            z = zero[t]
            if not (a['side'] == z['physical_next_peak_side'] == side
                    and abs(a['time_ms'] - z['zero_cross_time_ms']) <= 8):
                raise ValueError(f'ordinary ZERO and command disagree at {t} ms')
        t0 = cuts[0]['time_ms']
        cycles = [g for g in gait if int(g['end_ms']) <= t0]
        if not cycles:
            continue
        g = cycles[-1]
        if (g['reason'] != 'confirmed' or t0 - int(g['end_ms']) > int(g['end_ms']) - int(g['start_ms'])
                or not 0 <= int(g['end_ms']) - start['peak_time_ms'] <= 25):
            continue
        confirmed += 1
        if not all(a['executed'] and a['completion_valid'] and a['planned_duration_completed'] for a in cuts):
            continue
        capacity = [limits(a, zero[t]) for a,t in zip(cuts, anchors)]
        if None in capacity:
            continue
        eligible_rate_charge += 1
        left, right = measured(start, t0), measured(prev, t0)
        if left is None or right is None:
            continue
        error = right - left
        if error * int(g['weak_side']) >= 0:
            continue
        (right_room, right_spare), (left_room, left_spare) = capacity
        delta = split_work(error, left_room, right_room, left_spare, right_spare)
        foot_changes = {}
        for s,p in ((-1,middle),(1,end)):
            old = p['peak_amplitude_deg']
            new = angle(max(0., potential(old) + s * PEAK_GAIN[s] * delta))
            foot_changes[s] = FOOT_GAIN * (max(0.,new-ONSET[s]) - max(0.,old-ONSET[s]))
        pairs.append(dict(t_s=t0*.001, foot_gap_deg=error, wanted_uJ=1e6*GAIN*error,
                          possible_uJ=1e6*delta, left_room_uJ=1e6*left_room, right_spare_uJ=1e6*right_spare,
                          predicted_left_change_deg=foot_changes[1], predicted_right_change_deg=foot_changes[-1]))
    return dict(confirmed_pairs=confirmed, supported_pairs=eligible_rate_charge, scored_pairs=len(pairs),
                medians={k:median(p[k] for p in pairs) for k in pairs[0] if k!='t_s'} if pairs else {},
                pairs=pairs)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('decoded', type=Path, nargs='+')
    parser.add_argument('--until', type=float, required=True, help='last verified flat-floor time in seconds')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    results = {str(p.parent.name): analyze(p,args.until) for p in args.decoded}
    args.output.write_text(json.dumps(dict(gain_uJ_per_degree=1e6*GAIN,until_s=args.until,runs=results),
                                      indent=2,allow_nan=False),encoding='utf8')
    for key,r in results.items():
        print(key,r['confirmed_pairs'],r['scored_pairs'],r['medians'])
