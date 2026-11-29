"""Calibrate one energy correction at mechanical ZERO from CRC-checked RWLOGs.

Usage: python analysis/simulator/optimize_zero_work.py DOWNLOADS --output REPORT.json

The design period is Nov 20/22; Nov 25 and Nov 27 are separate comparisons.
Nov 16/17 is an additional older-firmware transfer check. Its alternate robot
trial (40505704) is excluded. No input is sent to a device. NumPy is required.
"""

import argparse
import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np

from arrival_calibration import potential

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from convert_rwlog_to_csv import expand_tables, parse_header, verify_crc


DESIGN = (69501075, 224021399, 69728952, 205922296, 50784949, 52400264, 45820669,
          239670034, 33125639, 216664125, 70067320, 195727101, 135284989, 68907120,
          41749536, 37339215, 33406765)
NOV25 = (41018458, 33863489, 34374950, 38871004, 44453706, 31326458)
NOV27 = (64352791, 72996579, 105712643, 302756926)
EARLIER = (52370695, 202970048, 36545387, 174064087, 41601702, 38091117,
           117625571, 46492793, 201405726)
WORK_GAIN = .0342528834  # J per (rad/s * A s), the walk8-energy1 baseline
RESPONSE_FACTORS = (.5, 1., 2.)
MAX_ANGLE = math.degrees(math.asin(.045 / .15))


def extract(directory, run):
    path, = directory.glob(f'energy_control_autonomous_run_*_{run}.rwlog')
    raw = path.read_bytes()
    header = parse_header(raw)
    if (header['run_start_us'] != run or not verify_crc(raw, header)
            or header['crc_offset'] + 4 != len(raw)
            or header['header_size'] + header['metadata_json_size'] != header['samples_offset']):
        raise ValueError(f'Invalid or incomplete RWLOG: {path}')
    meta = expand_tables(json.loads(raw[header['header_size']:header['samples_offset']]))
    energy_log = meta['walking_energy']
    if (meta.get('metadata_event_detail_truncated') or meta['energy_control_autonomous_event_overflow']
            or energy_log['truncated'] or energy_log['total'] != energy_log['stored']):
        raise ValueError(f'Incomplete event history: {run}')

    records = energy_log['records']
    peaks = meta['energy_control_autonomous_peak_events']
    next_peak = {p['peak_time_ms']: q for p, q in zip(peaks, peaks[1:])}
    events = meta['energy_control_autonomous_zero_cross_events']
    restart_log = meta.get('walking_restart', {})
    restarts = [r['start_ms'] for values in restart_log.get('rows', [])
                if (r := dict(zip(restart_log['columns'], values)))['queued']]
    rows, excluded = [], Counter()
    for event in events:
        if event['event_kind'] != 'energy_control_zero_cross':
            continue
        t = event['zero_cross_time_ms']
        dep = event['previous_peak_time_ms']
        side = event['physical_next_peak_side']
        peak = next_peak.get(dep)
        if (not peak or peak['physical_peak_side'] != side or event['previous_peak_side'] != -side
                or not t < peak['peak_time_ms'] <= t + 1500
                or abs(peak['peak_amplitude_deg']) > MAX_ANGLE):
            excluded['no_matching_peak'] += 1
            continue
        if any(other is not event and other['output_executed']
               and dep < other['zero_cross_time_ms'] <= peak['peak_time_ms'] for other in events):
            excluded['other_pulse_in_half_cycle'] += 1
            continue
        if any(dep < start <= peak['peak_time_ms'] for start in restarts):
            excluded['overlapping_restart'] += 1
            continue
        drive = event['output_executed']
        audit = [r for r in records if r['peak_ms'] == dep and r['side'] == side
                 and abs(r['time_ms'] - t) <= 5 and r['executed'] == drive
                 and not any(r.get(k) for k in ('rescue', 'optional', 'return_event', 'assisted_cycle'))]
        if len(audit) != 1:
            excluded['no_unique_ordinary_audit'] += 1
            continue
        a = audit[0]
        if drive and (not a['valid'] or not a['planned_duration_completed'] or not a['completion_valid']
                      or a['output_end_ms'] > peak['peak_time_ms'] or event['q_command_direction'] != side):
            excluded['incomplete_or_misdirected_pulse'] += 1
            continue
        if not drive and event['reason'] != 'VALID_NO_OUTPUT':
            excluded['no_ordinary_coast'] += 1
            continue
        state = [event.get(k) for k in ('aligned_initial_current_mA', 'predicted_current_goal_mA',
                                        'predicted_current_rise_tau_s', 'detector_angle_after_deg')]
        if (any(v is None or not math.isfinite(v) for v in state) or state[1] <= 0 or state[2] <= 0
                or not a.get('target_j') or (drive and a.get('output_q_pred_mas') is None)):
            excluded['missing_decision_state'] += 1
            continue
        initial, goal, tau, angle = state
        rate = event['zero_cross_abs_rate_dps']
        omega = math.radians(rate)
        inertia, offset = ((.0003345881499, .0001630156686) if side == 1
                           else (.0002164565952, .0002624748594))
        cap = min(80, a.get('envelope_before_ms', 80), event['work_brake_cap_ms'])
        coast = 1e6 * (potential(angle) + inertia * omega**2 + offset * min(rate / 20., 1.)**2)
        work = 1000. * WORK_GAIN * omega * (a['output_q_pred_mas'] if drive else 0.)
        rows.append(dict(run=run, side=side, time=t, peak=peak['peak_time_ms'],
                         departure_ms=dep, departure_energy=1e6*potential(event['previous_peak_amplitude_deg']),
                         ready=max(peak['peak_time_ms'], peak['peak_telemetry_capture_time_ms']),
                         restart_ms=max((start for start in restarts if start <= t), default=0),
                         matched=bool(peak.get('pending_command_matched') and peak.get('model_residual_observed')),
                         drive=drive, width=event['pulse_width_ms'] if drive else 0, cap=cap,
                         initial=initial, goal=goal, tau=tau, omega=omega, body_deg=angle,
                         coast=coast, target=1e6*a['target_j'], work=work,
                         actual=1e6*potential(peak['peak_amplitude_deg'])))
    return rows, excluded


def pulse_table(d):
    seconds = np.arange(81) / 1000
    q = (d['goal'][:, None] * seconds + ((d['initial']-d['goal'])*d['tau'])[:, None]
         * -np.expm1(-seconds/d['tau'][:, None]))
    return np.maximum(0., 1000 * WORK_GAIN * d['omega'][:, None] * q)


def choose_width(work_table, cap, demand):
    # First admissible millisecond reaching the request, else the recorded cap.
    return np.argmax((work_table >= demand[:, None]) | (np.arange(81) >= cap[:, None]), axis=1)


def previous_error(d, margin, confirmations):
    correction = np.zeros(len(d['run']))
    source_peak_ms = np.zeros(len(d['run']), dtype=np.int64)
    history = {}
    for i, (run, side) in enumerate(zip(d['run'], d['side'])):
        indices = history.setdefault((run, side), [])
        # Only a peak already published on the PC's replay clock may inform this decision.
        if indices and d['time'][i] < d['ready'][indices[-1]]:
            raise ValueError('Peak result from after the next same-side decision')
        if indices and (d['time'][i] - d['peak'][indices[-1]] > 3000
                        or d['restart_ms'][i] >= d['peak'][indices[-1]]):
            indices.clear()
        if len(indices) >= confirmations:
            prev = indices[-confirmations:]
            err = d['actual'][prev] - d['coast'][prev] - d['work'][prev]
            sign = np.sign(err[-1])
            correction[i] = sign * max(0., np.min(sign*err - margin*d['target'][prev]))
            source_peak_ms[i] = d['peak'][prev[-1]]
        if d['drive'][i] and d['matched'][i] and d['work'][i] > .1*d['target'][i]:
            indices.append(i)
    return correction, source_peak_ms


def score(d, table, demand, correction, retention=1.):
    # Inverting C + W + clip(b, -W/2, W/2) is piecewise linear in the work deficit.
    request = np.clip(demand - correction, demand/1.5, demand/.5)
    width = choose_width(table, d['cap'], request)
    # Scenario bound for ordinary wheel-speed protection. Its attenuation depends
    # on the actual intervening wheel trajectory after an earlier changed command.
    width = np.ceil(retention*width).astype(int)
    score_work = d['coast'] + d['work'] + np.clip(correction, -.5*d['work'], .5*d['work'])
    # Anchor each scenario at the measured peak for the recorded action. Alternate
    # commands affect this one peak only; later entry states are actual recorded states.
    work_difference = table[np.arange(len(width)), width] - d['work']
    simulated_error = np.array([d['actual'] + factor*work_difference - d['target']
                                for factor in RESPONSE_FACTORS])
    return width, score_work - d['actual'], simulated_error


def arrays(rows):
    return {k: np.array([r[k] for r in rows]) for k in rows[0]}


def select_rule(rows):
    d = arrays(rows)
    table = pulse_table(d)
    demand = np.maximum(0., d['target'] - d['coast'])
    _, _, baseline = score(d, table, demand, np.zeros(len(rows)))
    ranking = []
    for count in (1, 2):
        for margin in (0., .05, .10, .15, .20, .25, .30):
            correction, _ = previous_error(d, margin, count)
            _, _, predicted = score(d, table, demand, correction)
            gain = np.abs(baseline) - np.abs(predicted)
            gain_per_run = np.array([gain[:, d['run'] == r].mean(axis=1) for r in sorted(set(d['run']))])
            ranking.append(dict(margin=margin, confirmations=count,
                                worst_gain_uJ=float(gain_per_run.min()), mean_gain_uJ=float(gain_per_run.mean())))
    # Always retain an unchanged control option when every active rule makes a design run worse.
    feasible = [r for r in ranking if r['worst_gain_uJ'] >= -1e-9]
    winner = max(feasible, key=lambda r:r['mean_gain_uJ'], default=None)
    if winner is None or winner['mean_gain_uJ'] <= 0:
        return None, ranking
    return winner, ranking


def summarize(rows, rule):
    d = arrays(rows)
    table = pulse_table(d)
    demand = np.maximum(0., d['target'] - d['coast'])
    old = score(d, table, demand, np.zeros(len(rows)))
    bias = previous_error(d, rule['margin'], rule['confirmations'])[0] if rule else np.zeros(len(rows))
    new = score(d, table, demand, bias)

    def subset(m):
        if not m.any():
            return dict(n=0)
        def rounded(v):
            return np.round(v, 5).tolist()
        active = d['drive'][m]
        return dict(n=int(m.sum()), powered=int(active.sum()), coast=int((~active).sum()),
                    peak_prediction_mae_uJ=rounded([abs(p[1][m]).mean() for p in (old,new)]),
                    peak_prediction_mae_coast_uJ=rounded([abs(p[1][m][~active]).mean() for p in (old,new)]) if not active.all() else None,
                    more_same_less_ms=[int((old[0][m] < new[0][m]).sum()),int((old[0][m]==new[0][m]).sum()),int((old[0][m]>new[0][m]).sum())],
                    mean_width_ms=rounded([p[0][m].mean() for p in (old,new)]),
                    simulated_target_mae_uJ=rounded([abs(p[2][:,m]).mean(axis=1) for p in (old,new)]),
                    simulated_shortfall_uJ=rounded([np.maximum(0.,-p[2][:,m]).mean(axis=1) for p in (old,new)]),
                    simulated_excess_uJ=rounded([np.maximum(0.,p[2][:,m]).mean(axis=1) for p in (old,new)]))
    guard_sensitivity={}
    for retention in (.75,.875,1.):
        guard_sensitivity[retention]=[
            float(np.abs(score(d,table,demand,b,retention)[2][1]).mean())
            for b in (np.zeros(len(rows)),bias)]
    return dict(total=subset(np.ones(len(rows), dtype=bool)), guard_sensitivity_uJ=guard_sensitivity,
                by_run={int(k):subset(d['run']==k) for k in sorted(set(d['run']))},
                by_side={int(k):subset(d['side']==k) for k in (-1,1)})


def kinetic_scale(side):
    return 1e6*(.0003345881499 if side==1 else .0002164565952)


def return_fraction(design):
    """Within-run slope of ZERO kinetic energy versus previous peak potential."""
    slopes = {}
    for side in (-1,1):
        cov = var = 0.
        for run in {r['run'] for r in design}:
            group = [r for r in design if r['run']==run and r['side']==side]
            if len(group)<2:
                continue
            x = np.array([r['departure_energy'] for r in group])
            y = np.array([kinetic_scale(side)*r['omega']**2 for r in group])
            x -= x.mean()
            cov += x @ (y-y.mean())
            var += x @ x
        if not var>0:
            raise ValueError('No measurable departure energy variation')
        slopes[side] = float(np.clip(cov/var,0.,1.))
    return slopes


def chain_check(rows, slope, rule):
    """Three alternating ordinary transitions. Future contact disturbances stay as recorded.

    A change of preceding peak energy changes the next entry speed. Each policy
    updates its own peak feedback; a failed or out-of-range transition ends the branch.
    Windows overlap and contain only observed consecutive ZERO crossings.
    """
    by_run={}
    for r in rows:
        by_run.setdefault(r['run'],[]).append(r)
    checked=[]
    for run,records in by_run.items():
        records.sort(key=lambda r:r['time'])
        d=arrays(records)
        nominal=pulse_table(d)
        before,source_peaks=previous_error(d,rule['margin'],rule['confirmations'])
        for start in range(len(records)-2):
            chain=records[start:start+3]
            if not all(a['peak']==b['departure_ms'] and a['side']==-b['side']
                       for a,b in zip(chain,chain[1:])):
                continue
            for response in RESPONSE_FACTORS:
                ends={}
                for policy in ('as_recorded','fixed','corrected'):
                    perturbation=0.
                    learned={}
                    for j,r in enumerate(chain,start):
                        side=r['side']
                        kin=kinetic_scale(side)*r['omega']**2
                        new_kin=kin+slope[side]*perturbation
                        if new_kin<=0:
                            break
                        omega=math.sqrt(new_kin/kinetic_scale(side))
                        offset=163.0156686 if side==1 else 262.4748594
                        rolloff=lambda w:min(math.degrees(w)/20.,1.)**2
                        coast=r['coast']+(new_kin-kin)+offset*(rolloff(omega)-rolloff(r['omega']))
                        works=nominal[j]*omega/r['omega']
                        if policy=='as_recorded':
                            width=r['width']
                        else:
                            deficit=max(0.,r['target']-coast)
                            # Previous measured history seeds the first decision on each side.
                            active_bias,source_ms=learned.get(side,(before[j],source_peaks[j]))
                            fresh=source_ms>r['restart_ms'] and 0<=r['time']-source_ms<=3000
                            bias=active_bias if policy=='corrected' and fresh else 0.
                            request=np.clip(deficit-bias,deficit/1.5,deficit/.5)
                            width=int(np.argmax((works>=request)|(np.arange(81)>=r['cap'])))
                        work=works[width]
                        delta_work=work-nominal[j,r['width']]
                        peak=r['actual']+(coast-r['coast'])+response*delta_work
                        if peak<0 or peak>1e6*potential(MAX_ANGLE):
                            break
                        perturbation=peak-r['actual']
                        if policy=='corrected':
                            # Once a side has branched, never re-seed it from a later factual peak.
                            learned.setdefault(side,(before[j],source_peaks[j]))
                            if width>0 and r['matched'] and work>.1*r['target']:
                                err=peak-coast-work
                                learned[side]=(math.copysign(max(0.,abs(err)-rule['margin']*r['target']),err),
                                               r['peak'])
                    else:
                        ends[policy]=float(peak-chain[-1]['target'])
                if 'as_recorded' not in ends or abs(ends['as_recorded']-(chain[-1]['actual']-chain[-1]['target']))>1e-5:
                    raise ValueError(f'Factual replay drift in {run} at {chain[0]["time"]}')
                checked.append((response,ends))
    results=[]
    for response in RESPONSE_FACTORS:
        group=[g for gain,g in checked if gain==response]
        paired=[g for g in group if 'fixed' in g and 'corrected' in g]
        results.append(dict(response_ratio=response,windows=len(group),paired=len(paired),
                            censored={p:sum(p not in g for g in group) for p in ('fixed','corrected')},
                            third_peak_target_mae_uJ={p:float(np.mean([abs(g[p]) for g in paired])) if paired else None
                                                      for p in ('fixed','corrected')}))
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('downloads', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--chains',action='store_true',help='Also simulate three consecutive eligible half-cycles')
    args = parser.parse_args()
    periods = {'design_1120_1122': DESIGN, 'comparison_1125': NOV25,
               'comparison_1127': NOV27, 'other_firmware_1116_1117': EARLIER}
    report = {'response_factors': RESPONSE_FACTORS, 'periods': {}}
    for name, runs in periods.items():
        rows, excluded = [], Counter()
        for run in runs:
            data, missing = extract(args.downloads, run)
            rows.extend(data)
            excluded.update(missing)
        if name == 'design_1120_1122':
            rule, candidates = select_rule(rows)
            report.update(selected=rule, design_candidates=candidates)
            if args.chains:
                slopes=return_fraction(rows)
                report['conditional_return_fraction']=slopes
        report['periods'][name] = dict(excluded=excluded, **summarize(rows, rule))
        if args.chains and rule:
            report['periods'][name]['three_half_cycles']=chain_check(rows,slopes,rule)
            report['periods'][name]['return_sensitivity']={
                fraction:chain_check(rows,{-1:fraction,1:fraction},rule) for fraction in (0.,.5,1.)}
    formatted = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(formatted+'\n', encoding='utf-8')
    for name, period in report['periods'].items():
        print(name, period['total'])
    print('selected', rule)


if __name__ == '__main__':
    main()
