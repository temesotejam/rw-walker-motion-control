"""Predict ZERO arrival energy from one causal observation during the inward swing.

Rebuild from directories produced by tools/convert_rwlog_to_csv.py. Outer tests
are entire trials. An action before ZERO or reversal censors the no-input target.
Its measured outcome can still validate the response to that recorded action.
Units are microjoules, degrees, deg/s and ms. All calculations are offline.

Use --state to call the single frozen candidate without access to private logs,
or --raw-dir and --output to reproduce the cohort calibration and simulations.
"""
from __future__ import annotations

import argparse
import contextlib
import csv
import io
import itertools
import json
import math
import sys
import tempfile
from collections import Counter
from pathlib import Path

import numpy as np

from return_model import first_outcome, read_rows


RECENT = {64352791, 72996579, 105712643, 302756926}
EXTERNAL = {70067320,195727101,135284989,46492793,201405726}
TRAIN_DAYS = ((69501075,224021399,69728952,205922296,50784949,52400264,45820669,239670034,33125639,216664125),
              (68907120,41749536,37339215,33406765), (41018458,33863489,34374950,38871004,44453706,31326458))
TRAIN = set().union(*TRAIN_DAYS)
TERMINALS = {(64352791, 11021), (72996579, 18990)}
KINETIC = {-1: .06593645, 1: .1019214}  # effective lateral coefficient, µJ/(deg/s)^2
GRAVITY = .1997 * 9.80665 * 1e3  # µJ per mm
SECTIONS = (.5, 1., 1.5, 2.)  # motion away from the confirmed departing peak
DECISION_SECTION = 1.  # fixed before testing controller tradeoffs; one choice per approach
TAU_MS = 31.652216
WORK = .0342528834
# Frozen after calibration on TRAIN. The external cohort does not enter the fit.
FROZEN = (-47.57489706, -23.85956743, 2.51017321, .0135015342, .8961343483)


def work_uj(rate, ms, i0, goal, tau=TAU_MS):
    """Incremental body-work model, with mA, ms and deg/s as inputs."""
    charge = goal*ms + (i0-goal)*tau*(-math.expm1(-ms/tau))
    return WORK*math.radians(rate)*charge


def goal_current(vbat):
    saturation = 329.547119+46.253815*(vbat-7.5)
    return 1200/(1+(1200/saturation)**3.86)**(1/3.86)


def potential(angle):
    angle = abs(math.radians(angle))
    center = math.sqrt(.150**2 - .005**2)
    if angle <= math.asin(.005/.150):
        h = .120 * (math.cos(angle) - 1.) + .005 * math.sin(angle)
    else:
        h = .150 - center + (center-.120)*(1.-math.cos(angle))
    return h*GRAVITY*1000


def pose(left, right, pitch, angle):
    """Exact circular-rocker extrema with the same clamped CAD sole edges as firmware."""
    s, c = math.sin(math.radians(angle)), math.cos(math.radians(angle))
    z = []
    for i, foot in enumerate((left, right)):
        sa, ca = math.sin(math.radians(foot+pitch)), math.cos(math.radians(foot+pitch))
        u = 150*s/math.hypot(s, c*ca)
        u = min(45., max(5., u)) if i else min(-5., max(-45., u))
        x = (.997904 if i else -1.002092) + u
        local_z = sa*(-28. if sa >= 0 else 27.) + ca*(67.09089-math.sqrt(22500.-u*u))
        z.append(-s*x+c*local_z)
    return c*37.174236*math.cos(math.radians(pitch))-min(z), z[0]-z[1]


def number(row, key):
    return float(row.get(key) or 'nan')


def read_run(folder):
    run = json.loads((folder/'header.json').read_bytes())['run_start_us']
    meta = json.loads((folder/'metadata.json').read_bytes())
    if meta.get('metadata_event_detail_truncated') or meta.get('energy_control_autonomous_event_overflow'):
        raise ValueError(f'Incomplete event history in {run}')
    peaks = meta['energy_control_autonomous_peak_events']
    energy = meta['walking_energy']
    commands = [p for p in energy['records'] if p['executed']]
    starts = {p['output_start_ms']: p['output_end_ms'] for p in commands}
    zeros = {}
    for event in meta['energy_control_autonomous_zero_cross_events']:
        if event['output_executed']:
            starts.setdefault(event['pulse_start_ms'], event['pulse_end_ms'])
        if event['event_kind'] == 'energy_control_zero_cross':
            zeros[event['previous_peak_time_ms']] = (event['zero_cross_time_ms'], abs(event['zero_cross_rate_dps']))
    pulse_times = sorted(starts)
    recorded_pulses = {p['output_start_ms']:p for p in commands}
    frames = {f['sequence']: f for f in meta.get('foot_frames', [])}
    packets = read_rows(folder, 'foot_periodic')
    publication = np.array([int(p['publish_us'])/1000 for p in packets])
    timeseries = [r for r in read_rows(folder, 'timeseries') if r['state_id'] == '3' and r['pitch_mekf_detector_relative_deg']]
    t = np.array([int(r['t_test_ms']) for r in timeseries])
    x = np.array([number(r,'pitch_mekf_detector_relative_deg') for r in timeseries])
    rates = np.array([(number(r,'gy_dps')-number(r,'mekf_bias_y_dps'))*meta['mekf_gyro_y_scale'] for r in timeseries])
    fore0 = energy.get('fore_aft_motion_guard', {}).get('start_roll_deg')
    if fore0 is None:
        raise ValueError(f'Missing relative fore/aft reference in {run}')
    rows = []
    counts = Counter()
    for n, peak in enumerate(peaks):
        pk, side = peak['peak_time_ms'], -peak['physical_peak_side']
        confirmed = peak['peak_telemetry_capture_time_ms']
        end = min(pk+1000, peaks[n+1]['peak_time_ms'] if n+1 < len(peaks) else t[-1])
        i0, i1 = np.searchsorted(t, [pk,end])
        if i1-i0 < 2 or t[i0]-pk > 25:
            continue
        distance, speed = -side*x, side*rates
        outcome, last, event_ms, ve, proof_ms = first_outcome(t,distance,speed,i0,i1,zeros.get(pk))
        observed = None if outcome == 'censored' else KINETIC[side]*ve*ve
        # Detector may accept/commit the ZERO on the following sample. A pulse
        # dispatched at that observed event is permitted by the coasting label.
        first_decision = min([p['time_ms'] for p in commands if p['peak_ms']==pk] +
                             [zeros.get(pk, (end+1,))[0], end+1])
        counts[outcome] += 1
        for section in SECTIONS:
            # Restrict to the earliest fresh eligible observation and at most
            # 0.25 deg beyond the physical event. Later dropout recovery cannot
            # retrospectively turn an unobserved early phase into a prediction.
            for i in range(i0, last+1):
                elapsed = t[i]-pk
                released = peak['peak_amplitude_deg']-distance[i]
                if t[i] < confirmed or released < section:
                    continue
                if t[i] >= first_decision or released > section+.25 or elapsed>500:
                    break
                if not (.35 <= distance[i] <= 12 and 3 <= speed[i] <= 42):
                    continue
                r = timeseries[i]
                if (r['pulse_active'] != '0' or r['motor_cmd_mA'] != '0' or
                        r['roller_speed_valid'] != '1' or r['roller_current_valid'] != '1' or
                        not 0 <= number(r,'imu_sample_age_us') <= 10000):
                    continue
                j = np.searchsorted(publication,t[i],side='right')-1
                if j < 0:
                    continue
                p = packets[j]
                if p['left_sequence'] != p['right_sequence'] or int(p['left_sequence']) == 0:
                    continue
                age = max(number(p,'left_age_us'),number(p,'right_age_us'))/1000 + t[i]-publication[j]
                left, right = number(p,'left_est_deg'), number(p,'right_est_deg')
                fore = number(r,'roll_mekf_abs_deg')-fore0
                if not (0 <= age <= 75 and abs(left)<=20 and abs(right)<=20 and abs(fore)<=10):
                    continue
                f = frames.get(int(p['left_sequence']))
                if f is None or not all(f.get(k) for k in ('frame_valid','zero_ready','timestamp_valid',
                      'left_valid','right_valid','left_control_range_ok','right_control_range_ok')):
                    continue
                # Only samples published before the decision are features. The
                # future IMU labels and true actions are used exclusively to score.
                intervened = any(a < proof_ms and starts[a] > t[i] for a in pulse_times)
                target = None if intervened else observed
                h, gap = pose(left,right,fore,x[i])
                cad = GRAVITY*(h-pose(left,right,fore,0)[0])
                receiver, other = (right,left) if side>0 else (left,right)
                history = np.searchsorted(t, t[i]-25,side='right')-1
                if (history < i0 or t[i]-t[history] > 35 or
                        np.max(np.diff(t[history:i+1])) > 12):
                    continue
                prior_speed = speed[history]
                delta = KINETIC[side]*(speed[i]**2-prior_speed*abs(prior_speed))
                started = [a for a in pulse_times if t[i] <= a < event_ms]
                actual_work = 0.
                for a in started:
                    rec = recorded_pulses.get(a)
                    if not rec or not rec['completion_valid'] or rec['side'] != side:
                        actual_work = None
                        break
                    width = max(0.,min(starts[a],event_ms)-a)
                    actual_work += work_uj(rec['start_rate_dps'],width,rec['start_i0_ma'],
                                           rec['start_goal_ma'],rec['start_tau_s']*1000)
                previous = [p for p in commands if p['completion_valid'] and p['output_end_ms'] < t[i]]
                if previous:
                    last_command = max(previous,key=lambda p:p['output_end_ms'])
                    i0_at_decision = (side*last_command['side']*last_command['elapsed_current_end_pred_ma']*
                                      math.exp(-(t[i]-last_command['output_end_ms'])/70.))
                else:
                    i0_at_decision = side*number(r,'roller_actual_current_mA')
                vbat = number(r,'roller_battery_mV')/1000
                row = dict(run=run, peak_ms=pk, side=side, section=section, time_ms=int(t[i]),
                           distance_deg=float(distance[i]), rate_dps=float(speed[i]), foot_age_ms=float(age),
                           receiver_deg=receiver, other_deg=other, fore_deg=fore,
                           kinetic=KINETIC[side]*speed[i]**2, nominal=potential(x[i]), cad=cad, gap_mm=side*gap,
                           delta=delta, advance=max(0.,receiver-other), speed_zero=ve if math.isfinite(ve) else None,
                           target=target, outcome=outcome, event_ms=float(event_ms), preceding_control=intervened,
                           old_decision_ms=int(first_decision), lead_ms=int(first_decision-t[i]),
                           peak_target_uj=potential(peak['target_peak_deg']), actual_work_to_event=actual_work,
                           original_action_count=len(started), goal_current_ma=goal_current(vbat), vbat=vbat,
                           i0_ma=i0_at_decision)
                rows.append(row)
                break
    return rows, dict(counts)


FEATURE_SETS = [('kinetic',),('kinetic','nominal'),('kinetic','cad'),('kinetic','nominal','cad'),
                ('kinetic','nominal','advance'),('kinetic','nominal','cad','advance'),
                ('kinetic','delta'),('kinetic','cad','delta'),('kinetic','advance','delta')]


def design(rows, fields):
    return np.array([[r['side']<0,r['side']>0]+[(-r[k] if k=='advance' else r[k]) for k in fields] for r in rows],dtype=float)


def fit(rows, fields):
    # Active-set enumeration for up to four nonnegative slopes. The two
    # directional offsets account for an unresolved mean loss/reservoir. No
    # candidate can claim extra energy from greater differential forward swing.
    a = design(rows,fields)
    b = np.array([r['target'] for r in rows])
    best_sse, best = math.inf, None
    for count in range(len(fields)+1):
        for subset in itertools.combinations(range(2,a.shape[1]),count):
            ix = [0,1,*subset]
            coef = np.linalg.lstsq(a[:,ix], b, rcond=None)[0]
            if np.any(coef[2:] < 0):
                continue
            residual = b-a[:,ix]@coef
            sse = residual@residual
            if sse < best_sse:
                best_sse = sse
                best = np.zeros(a.shape[1])
                best[ix] = coef
    return best


def score(rows, values):
    observed = np.array([r['target'] for r in rows])
    threshold = np.array([KINETIC[r['side']]*25 for r in rows])
    p = np.asarray(values)
    return dict(n=len(rows), mae=float(np.mean(np.abs(np.maximum(0.,p)-observed))),
                risk=int(np.sum(observed<threshold)), tp=int(np.sum((p<threshold)&(observed<threshold))),
                false=int(np.sum((p<threshold)&(observed>=threshold))))


def crosscheck(rows):
    results = []
    for section in SECTIONS:
        old = [r for r in rows if r['section']==section and r['run'] in TRAIN and r['target'] is not None]
        new = [r for r in rows if r['section']==section and r['run'] in RECENT and r['target'] is not None]
        if not old or not new:
            continue
        for fields in FEATURE_SETS:
            cv_rows, cv_values = [], []
            for run in sorted({r['run'] for r in old}):
                train = [r for r in old if r['run'] != run]
                test = [r for r in old if r['run'] == run]
                cv_rows.extend(test)
                cv_values.extend(design(test,fields)@fit(train,fields))
            coef = fit(old,fields)
            results.append(dict(section=section, fields=fields, coefficients=coef.tolist(),
                                old_loro=score(cv_rows,cv_values), recent=score(new,design(new,fields)@coef)))
    if not results:
        raise ValueError('No evaluable old/recent split')
    # Fix design without referring to any recent trial or terminal label. MAE
    # alone cannot reward firing on trials with unknown no-pulse outcomes.
    return results, min((a for a in results if a['section']==DECISION_SECTION),
                        key=lambda a:(round(a['old_loro']['mae'],5),len(a['fields'])))


def factual(row):
    return (row['speed_zero'] is not None and row['actual_work_to_event'] is not None
            and row['original_action_count'] <= 1)


def fit_response(rows, fields):
    """Grouped trials identify an empirical action slope; reversals are upper bounds.

    An observed reversal only says that latent arrival energy is insufficient.
    Projected least squares uses a zero upper bound for that row,
    and puts physical nonnegative bounds on energy gains/forward-foot losses.
    """
    a = np.column_stack((design(rows,fields),[r['actual_work_to_event'] for r in rows]))
    scale = np.sqrt(np.mean(a**2,axis=0))
    scale[scale==0] = 1.
    a /= scale
    y = np.array([KINETIC[r['side']]*r['speed_zero']**2 for r in rows])
    rev = np.array([r['outcome']=='reversed' for r in rows])
    coef = np.zeros(a.shape[1])
    # Projected gradient with a global Lipschitz step, offline fitting only.
    step = 1/np.linalg.norm(a,2)**2
    for _ in range(3000):
        residual = a@coef-y
        residual[rev] = np.maximum(0.,residual[rev])
        new = coef-step*(a.T@residual)
        new[2:] = np.maximum(0.,new[2:])
        new[-1] = min(scale[-1],new[-1])  # transmitted fraction, 0..1
        if np.max(np.abs(new-coef)) < 1e-6:
            break
        coef = new
    return coef/scale


def fit_compare(rows, fields):
    old = [r for r in rows if r['run'] in TRAIN and factual(r)]
    new = [r for r in rows if r['run'] in RECENT and factual(r)]
    old_predictions = []
    for run in sorted({r['run'] for r in old}):
        train = [r for r in old if r['run']!=run]
        test = [r for r in old if r['run']==run]
        c = fit_response(train,fields)
        for r, pred in zip(test,design(test,fields)@c[:-1]):
            old_predictions.append((r,float(pred),float(c[-1])))
    c = fit_response(old,fields)
    new_predictions = [(r,float(p),float(c[-1])) for r,p in zip(new,design(new,fields)@c[:-1])]
    def measures(data):
        result={}
        for name, rows in [('all',data), ('coast',[q for q in data if q[0]['target'] is not None]),
                           ('aid',[q for q in data if q[0]['original_action_count']==1])]:
            error=[abs(max(0.,base+eta*r['actual_work_to_event'])-KINETIC[r['side']]*r['speed_zero']**2)
                   for r,base,eta in rows]
            result[name]=dict(n=len(rows),mae=float(np.mean(error)))
        return result
    return dict(fields=fields, coefficients=c.tolist(), old_loro=measures(old_predictions),
                recent=measures(new_predictions)),old_predictions


def peak_after(row,e,remaining):
    """Next-peak energy in µJ if the remaining pulse is fully used at ZERO."""
    v=math.sqrt(max(0.,e)/KINETIC[row['side']])
    offset=163.0156686 if row['side']>0 else 262.4748594
    return max(0.,e)+offset*min(v/20.,1.)**2+work_uj(v,remaining,0.,row['goal_current_ma'])

def necessary_zero_energy(row):
    """Invert Epeak(v,80) = A v²+B v+C on its monotone piece."""
    k = KINETIC[row['side']]
    offset=163.0156686 if row['side']>0 else 262.4748594
    target=row['peak_target_uj']
    b=work_uj(1.,80,0,row['goal_current_ma'])
    if target <= peak_after(row,400*k,80):
        a, c = k+offset/400, target
    else:
        a, c = k, target-offset
    speed = 2*c/(b+math.sqrt(b*b+4*a*c))
    return k*speed**2


def plan(row, predicted, eta):
    """One candidate for the 1-deg return event; ZERO remeasures after a pulse.

    The 80 ms half-cycle is a shared envelope. Compare the same total available
    duration, including the second current rise. This offline estimate neglects
    the current tail at a later ZERO, and contact force is unobserved.
    """
    baseline=peak_after(row,predicted,80)
    required=necessary_zero_energy(row)
    empty = dict(pre_ms=0,remaining_ms=80,required_pre_uj=0.,pre_work_uj=0.,zero_required_uj=required,
                 peak_base_uj=baseline,peak_plan_uj=baseline,zero_plan_uj=predicted)
    k=KINETIC[row['side']]
    if (row['gap_mm']<0 or eta<=0 or eta*row['rate_dps']<=math.sqrt(max(0.,predicted)/k) or
            baseline>=row['peak_target_uj']):
        return empty
    deficit=max(0.,required-predicted)/eta
    def work(width):
        return work_uj(row['rate_dps'],width,row['i0_ma'],row['goal_current_ma'])
    width=next((w for w in range(1,80) if work(w)>=deficit),79)
    added=work(width)
    arrival=predicted+eta*added
    peak=peak_after(row,arrival,80-width)
    if peak<=baseline:
        return empty
    return dict(pre_ms=width,remaining_ms=80-width,required_pre_uj=deficit,pre_work_uj=added,
                zero_required_uj=required,peak_base_uj=baseline,peak_plan_uj=peak,zero_plan_uj=arrival)


def one_event(side, theta, speed, left, right, pitch, goal, vbat, initial_current):
    """Inputs at a confirmed one-degree return; speed/current aligned to receiving side."""
    if not (side in (-1,1) and .35<=-side*theta<=12 and 3<=speed<=42 and 0<goal<17 and
            abs(left)<=20 and abs(right)<=20 and abs(pitch)<=10 and 6<=vbat<=9 and math.isfinite(initial_current)):
        raise ValueError('Expected a valid inward approach, fresh measured feet and a positive target angle')
    h,gap=pose(left,right,pitch,theta)
    cad=GRAVITY*(h-pose(left,right,pitch,0)[0])
    row=dict(side=side,rate_dps=speed,gap_mm=side*gap,peak_target_uj=potential(goal),
             goal_current_ma=goal_current(vbat),i0_ma=initial_current)
    b=FROZEN[1] if side>0 else FROZEN[0]
    predicted=b+FROZEN[2]*KINETIC[side]*speed**2+FROZEN[3]*cad
    return dict(coast_zero_uj=predicted,receiving_gap_mm=side*gap,
                **plan(row,predicted,FROZEN[-1]))


def evaluate(data, eta_sensitivity=None):
    rows=[]
    for r, p, eta in data:
        eta=eta if eta_sensitivity is None else eta_sensitivity
        action=plan(r,p,eta)
        if r['original_action_count']==1:
            pred=max(0.,p+eta*r['actual_work_to_event'])
        else:
            pred=max(0.,p)
        rows.append((r,action['pre_ms'],abs(pred-KINETIC[r['side']]*r['speed_zero']**2)))
    healthy=[(r,w) for r,w,_ in rows if r['target'] is not None and r['speed_zero']>=5]
    adequate=[(r,w) for r,w in healthy if peak_after(r,r['target'],80)>=r['peak_target_uj']]
    reverse=[w for r,w,_ in rows if r['outcome']=='reversed']
    return dict(n=len(rows), warnings=sum(w>0 for r,w,e in rows), observed_reversals=len(reverse),
                warnings_before_observed_reversals=sum(w>0 for w in reverse),
                proven_coast=len(healthy), warnings_on_proven_coast=sum(w>0 for r,w in healthy),
                full_envelope_enough_at_actual_zero=len(adequate),
                warnings_on_enough_envelope=sum(w>0 for r,w in adequate),
                factual_mae_uj=float(np.mean([e for _,_,e in rows])) if rows else None)


def robustness(rows, fields, replicates):
    training=[r for r in rows if r['run'] in TRAIN and factual(r)]
    by_run={run:[r for r in training if r['run']==run] for run in sorted(TRAIN)}
    dates={}
    for day,ids in zip(('11-20','11-22','11-25'),TRAIN_DAYS):
        c=fit_response([r for r in training if r['run'] not in ids],fields)
        test=[r for r in training if r['run'] in ids]
        predictions=design(test,fields)@c[:-1]
        dates[day]=evaluate([(r,p,c[-1]) for r,p in zip(test,predictions)])
    if replicates < 0:
        raise ValueError('Bootstrap replicate count must be nonnegative')
    if not replicates:
        return dict(held_out_training_day=dates)
    terminal=[r for r in rows if (r['run'],r['peak_ms']) in TERMINALS]
    rng=np.random.default_rng(20261129)
    coefficients, widths=[],{str(r['run']):[] for r in terminal}
    for _ in range(replicates):
        draw=rng.choice(sorted(by_run),len(by_run),replace=True)
        c=fit_response([r for run in draw for r in by_run[run]],fields)
        coefficients.append(c)
        for r,p in zip(terminal,design(terminal,fields)@c[:-1] if terminal else ()):
            widths[str(r['run'])].append(plan(r,p,c[-1])['pre_ms'])
    return dict(held_out_training_day=dates, bootstrap_whole_training_runs=replicates,
                bootstrap_coefficients_p05_p50_p95=np.percentile(coefficients,[5,50,95],axis=0).tolist(),
                terminal_widths={k:dict(proposed=sum(w>0 for w in v),p05_p50_p95=np.percentile(v,[5,50,95]).tolist())
                                 for k,v in widths.items()})


def decoded_inputs(args):
    yield from args.decoded
    if not args.raw_dir:
        return
    sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
    from convert_rwlog_to_csv import convert
    for run in sorted(TRAIN|RECENT|EXTERNAL):
        files=sorted(args.raw_dir.glob(f'*_{run}.rwlog'))
        if len(files)!=1:
            raise ValueError(f'Expected one RWLOG for run {run} in {args.raw_dir}')
        with tempfile.TemporaryDirectory(prefix='walker-energy-') as work:
            folder=Path(work)
            with contextlib.redirect_stdout(io.StringIO()):
                convert(files[0],folder)
            if json.loads((folder/'header.json').read_bytes())['run_start_us']!=run:
                raise ValueError(f'Run identity mismatch in {files[0].name}')
            yield folder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('decoded',type=Path,nargs='*',help='Each directory contains metadata.json and decoded CSVs')
    parser.add_argument('--raw-dir',type=Path,help='Decode available study inputs from a directory of RWLOGs')
    parser.add_argument('--state',type=float,nargs=9,metavar=('SIDE','THETA','SPEED','LEFT','RIGHT','PITCH',
                        'GOAL_DEG','VBAT','ALIGNED_I0_MA'),help='Apply the frozen rule to one fresh 1-deg return event')
    parser.add_argument('--output',type=Path)
    parser.add_argument('--bootstrap',type=int,default=0,help='Optional whole-trial bootstrap replicate count')
    args=parser.parse_args()
    if args.state is not None:
        print(json.dumps(one_event(*args.state),indent=2))
        return
    if not args.output:
        parser.error('--output is required for a cohort comparison')
    rows, counts, unavailable = [], {}, {}
    for directory in decoded_inputs(args):
        run=json.loads((directory/'header.json').read_bytes())['run_start_us']
        if not (directory/'foot_periodic.csv').exists():
            unavailable[run]='missing periodic foot acquisition'
            continue
        r, c = read_run(directory)
        if not r:
            unavailable[run]='no valid 1-deg approach observation'
            continue
        run=r[0]['run']
        if run in counts:
            raise ValueError(f'Duplicate run {run}')
        counts[run] = c
        rows.extend(r)
    candidates, selected = crosscheck(rows)
    fields, coef = selected['fields'], selected['coefficients']
    chosen=[r for r in rows if r['section']==selected['section']]
    response, validation_predictions = {}, {}
    for basis in FEATURE_SETS:
        response[basis], validation_predictions[basis] = fit_compare(chosen,basis)
    # Same events across all alternatives. Prefer a shorter law when its
    # old-trial factual error is within one microjoule of the lowest error.
    best_error=min(m['old_loro']['all']['mae'] for m in response.values())
    basis=min((f for f in response if response[f]['old_loro']['all']['mae']<=best_error+1.),
              key=lambda f:(len(f),response[f]['old_loro']['all']['mae']))
    selected_response=response[basis]
    response_coef=selected_response['coefficients']
    if set(counts)&TRAIN != TRAIN:
        raise ValueError(f'Missing training run(s): {sorted(TRAIN-set(counts))}')
    if basis!=('kinetic','cad') or not np.allclose(response_coef,FROZEN,rtol=1e-5,atol=1e-6):
        raise ValueError('Calibration differs from the frozen rule; verify the training inputs')
    frozen={}
    for group,ids in [('recent',RECENT),('external',EXTERNAL)]:
        test=[r for r in chosen if r['run'] in ids and factual(r)]
        frozen[group]=[(r,float(p),response_coef[-1]) for r,p in zip(test,design(test,basis)@response_coef[:-1])] if test else []
    for r, value in zip(chosen,design(chosen,fields)@coef):
        r['coast_only_comparison_uj'] = float(value)
    for r, value in zip(chosen,design(chosen,basis)@response_coef[:-1]):
        r['response_coast_uj']=float(value)
        r.update(plan(r,value,response_coef[-1]))
        r['zero_carry_shortfall_uj']=float(max(0.,KINETIC[r['side']]*25-value))
        # An early real ZERO terminates a pre-pulse. This diagnostic flags
        # requests which could need that cutoff under a constant-speed bound.
        fast=max(r['rate_dps'],math.sqrt(max(0.,r['zero_plan_uj'])/KINETIC[r['side']]))
        r['possible_zero_cut']=r['pre_ms']>0 and r['pre_ms']+5>1000*r['distance_deg']/fast
    args.output.mkdir(parents=True,exist_ok=True)
    with (args.output/'events.csv').open('w',newline='',encoding='utf8') as stream:
        writer=csv.DictWriter(stream,fieldnames=chosen[0].keys())
        writer.writeheader()
        writer.writerows(chosen)
    validation={'old_leave_one_run_out':validation_predictions[basis],**frozen}
    summary=dict(run_counts=counts, unavailable=unavailable, candidates=candidates, selected=selected,
                 response_candidates=list(response.values()), response=selected_response,
                 robustness=robustness(chosen,basis,args.bootstrap),
                 score={k:evaluate(v) for k,v in validation.items()},
                 sensitivity={k:{str(f):evaluate(v,f) for f in (0.,.25,.5,1.)} for k,v in validation.items()},
                 by_run={run:evaluate([item for item in val if item[0]['run']==run]) for val in validation.values()
                         for run in sorted({item[0]['run'] for item in val})},
                 recent_first_warnings=[r for r in chosen if r['run'] in RECENT and r['pre_ms']>0],
                 terminal=[r for r in chosen if (r['run'],r['peak_ms']) in TERMINALS])
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False,default=int),encoding='utf8')
    print(json.dumps({k:summary[k] for k in ('response','score','terminal')},indent=2,default=int))


if __name__ == '__main__':
    main()
