"""Which plant errors can a single instrumented walk distinguish? PC-only sensitivity experiment.

Boxes are about the existing machine. All backgrounds and both signs use a single frozen
feedback law. Floor truth is excluded from the feature vector and from classification.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import json
from pathlib import Path

import numpy as np

import robust_step_energy as study


sim = study.sim
DT = sim.SAMPLE
RAD = sim.gait.RAD
# Nominal, +/- physical perturbation, native unit. The last two describe the measurement.
FACTORS = {
    'mu': (.20, .03, 'coefficient'), 'left_loss': (.006, .0011, 'N m'),
    'right_heel_relief_mm': (.40, .08, 'mm'), 'right_resistance_width_deg': (1.8, .15, 'deg'),
    'geometry_offset_deg': (-2., .18, 'deg'), 'pitch_deg': (.4, .12, 'deg'),
    'drive_scale': (1., .08, 'factor'), 'restoring_scale': (1., .05, 'factor'),
    'voltage': (7.39, .21, 'V'), 'max_rpm': (550., 30., 'rpm'),
    'foot_delay': (.035, .010, 's'), 'wheel_delay': (.010, .005, 's'),
    'miss_every': (19., 6., 'frames'), 'yaw_drift': (0., .065, 'deg/s'),
}
# Resolution floors for distance scaling, plus groups so modalities carry equal weight.
FEATURES = {
    'camera_age_ms': (2.5, 'acquisition'), 'frame_gap_percent': (1., 'acquisition'),
    'drive_gain': (.04, 'drive'), 'drive_extra_lag_ms': (3., 'drive'),
    'rpm_span': (12., 'drive'), 'high_command_fraction': (.03, 'drive'),
    'restoring_residual_s2': (3., 'body'), 'roll_residual_rad_s2': (.12, 'body'),
    'right_peak_deg': (.3, 'body'), 'left_peak_deg': (.3, 'body'),
    'right_dwell_ms': (15., 'body'), 'left_dwell_ms': (15., 'body'),
    'left_forward_deg': (.3, 'feet'), 'right_forward_deg': (.3, 'feet'),
    'left_return_deg': (.3, 'feet'), 'right_return_deg': (.3, 'feet'),
    'yaw_right_deg_s': (.4, 'heading'),
}
DIRECT_CHECKS = {
    'mu':'yaw_right_deg_s', 'left_loss':'left_forward_deg', 'right_heel_relief_mm':'right_return_deg',
    'right_resistance_width_deg':'right_forward_deg', 'geometry_offset_deg':'right_dwell_ms',
    'pitch_deg':'left_return_deg', 'drive_scale':'drive_gain', 'restoring_scale':'restoring_residual_s2',
    'voltage':'drive_gain', 'max_rpm':'rpm_span', 'foot_delay':'camera_age_ms',
    'wheel_delay':'drive_extra_lag_ms', 'miss_every':'frame_gap_percent','yaw_drift':'yaw_right_deg_s',
}
FAMILY = {'mu':'contact_and_geometry', 'left_loss':'contact_and_geometry', 'right_heel_relief_mm':'contact_and_geometry',
          'right_resistance_width_deg':'contact_and_geometry', 'geometry_offset_deg':'contact_and_geometry',
          'pitch_deg':'contact_and_geometry', 'drive_scale':'drive', 'voltage':'drive', 'max_rpm':'drive',
          'restoring_scale':'roll_restoring', 'foot_delay':'camera', 'miss_every':'camera',
          'wheel_delay':'encoder_timing', 'yaw_drift':'gyro_heading', 'baseline':'baseline'}


class Recorder(study.Sensors):
    def __init__(self, case, settings):
        super().__init__(case, settings)
        self.rows = []

    def command(self, machine, tick, captured, angle, rate, heading, momentum, feet):
        current = super().command(machine, tick, captured, angle, rate, heading, momentum, feet)
        rpm = (rate-momentum/sim.gait.WHEEL_INERTIA)/sim.gait.RPM_TO_RAD_S
        self.rows.append((tick*DT, angle, rate, heading+tick*DT*self.drift, rpm, current,
                          *self.feet, self.capture*DT))
        return current


def features(samples, begin=.5, end=None):
    """5 ms samples: t, right roll/rate/yaw (rad), encoder rpm, mA, L/R beta (rad), capture s.

    Feet are the latest *delivered* measured joint angles, held until a new image.
    The response calculation uses nominal voltage and encoder delay. Do not feed
    interpolated/predicted camera angles or inferred floor contacts back in here.
    """
    samples = np.asarray(samples, float)
    if end is not None:
        samples = samples[samples[:, 0] < end]
    t, angle, rate, yaw, rpm, command, left, right, captured = samples.T
    start = np.searchsorted(t, begin)
    if len(t)-start < 30 or not np.allclose(np.diff(t), DT, atol=1e-5):
        raise ValueError('Too few points on the 5 ms diagnostic grid in the requested window')
    fresh = (np.diff(captured, prepend=-1.)>0.) & (captured>=0.)
    measured = fresh & (t>=begin)
    capture_times = captured[measured]
    if len(capture_times)<4:
        raise ValueError('Need four distinct valid camera captures after startup')
    gaps = np.diff(capture_times)/.025
    result = dict(camera_age_ms=1000.*np.median(t[measured]-capture_times),
                  frame_gap_percent=100.*np.maximum(0., np.round(gaps)-1).sum()/np.maximum(1., np.round(gaps)).sum())
    # Offline align both feet to the estimated frame acquisition time, then use
    # the same startup zero for the two amplitudes and for return-to-centre.
    feet = np.array([np.interp(t, captured[fresh], v[fresh]) for v in (left, right)])
    aligned = feet-feet[:, [0]]
    model = sim.WheelHistory(correct_moderate=True)
    predicted = np.array([model.step(c, w, 7.39) for c, w in zip(command, rpm)])
    # Integrated wheel momentum gives the body reaction, including coasting. Average
    # over 50 ms and use a nominal 10 ms encoder delay. Regression of measured torque on
    # predicted torque and its derivative resolves signed gain and apparent extra lag.
    n = 10
    idx = np.arange(start+start%2, len(t)-n-3, 2)
    aw = np.interp(t+.010, t, rpm)*sim.gait.RPM_TO_RAD_S-rate
    observed_tau = sim.gait.WHEEL_INERTIA*(aw[idx+n]-aw[idx])/(n*DT)
    def averages(values):
        integrals = np.r_[0., np.cumsum(values)]
        return (integrals[idx+n]-integrals[idx])/n
    torque, slope = averages(predicted), (predicted[idx+n]-predicted[idx])/(n*DT)
    active = (np.abs(rpm[idx])<435.) & (np.abs(rpm[idx+n])<435.)
    gain = lag = np.nan
    if np.sum(active)>=20:
        fit = np.column_stack((torque[active], -slope[active]))
        if np.linalg.matrix_rank(fit)==2:
            gain, lag = np.linalg.lstsq(fit, observed_tau[active], rcond=None)[0]
            lag = 1000.*lag/gain if abs(gain)>.1 else np.nan
    result.update(drive_gain=gain, drive_extra_lag_ms=lag,
                  rpm_span=np.diff(np.quantile(rpm[start:], [.05,.95]))[0],
                  high_command_fraction=np.mean(abs(command[start:])>=.9*study.CURRENT_LIMIT))
    g, offset, slope_roll, damping, lf, rf, plus_angle, plus_rate = sim.WITH_FEET
    passive = (offset-slope_roll*angle-damping*np.clip(rate/(8*RAD),-1,1)
               + lf*feet[0]+rf*feet[1]+plus_angle*np.maximum(angle,0.)+plus_rate*np.maximum(rate,0.))
    residual = (rate[idx+n]-rate[idx])/(n*DT)-1000.*g*observed_tau-averages(passive)
    design = np.column_stack((np.ones(len(idx)), -averages(angle)))
    result['roll_residual_rad_s2'], result['restoring_residual_s2'] = np.linalg.lstsq(design,residual,rcond=None)[0]
    for foot, side, positive, f in (('left','right',1,0), ('right','left',-1,1)):
        peak, dwell, advance, returned = [], [], [], []
        for a,b in sim.gait.true_runs(positive*angle>0.):
            if a<start or b>=len(t) or t[b]>captured[fresh][-1] or (b-a)*DT<.075:
                continue
            tilt = positive*angle[a:b]
            if max(tilt)<1.5*RAD:
                continue
            peak.append(max(tilt)/RAD)
            dwell.append(1000.*DT*np.count_nonzero(tilt>=4*RAD))
            advance.append((np.max(aligned[f,a:b])-aligned[f,a])/RAD)
            returned.append(aligned[f,b]/RAD)
        for key, data in ((side+'_peak_deg',peak), (side+'_dwell_ms',dwell),
                          (foot+'_forward_deg',advance), (foot+'_return_deg',returned)):
            result[key] = np.median(data) if data else np.nan
    result['yaw_right_deg_s'] = np.polyfit(t[start:], yaw[start:]/RAD, 1)[0]
    return {k: float(result[k]) if np.isfinite(result[k]) else None for k in FEATURES}


def readout_stress(samples, seed):
    """Perturb logged readings retrospectively. This tests diagnostic sensitivity only."""
    rng = np.random.default_rng(seed)
    observed = np.array(samples, dtype=float)
    t = observed[:, 0]
    n = len(t)
    observed[:,1] += RAD*(rng.uniform(-.15,.15)+rng.normal(0.,.015,n))
    observed[:,2] = observed[:,2]*rng.uniform(.99,1.01) + RAD*rng.normal(0.,.20,n)
    observed[:,3] += RAD*(rng.uniform(-.04,.04)*t+rng.normal(0.,.015,n))
    times = t+rng.uniform(-.0025,.0025,n)
    observed[:,4] = np.interp(times,t,observed[:,4])*rng.uniform(.995,1.005)+rng.normal(0.,.5,n)
    fresh = np.flatnonzero((np.diff(observed[:,8],prepend=-1)>0.) & (observed[:,8]>=0.))
    keep = rng.uniform(size=len(fresh))>=.02
    keep[0] = True
    fresh = fresh[keep]
    receipt = np.maximum.accumulate(t[fresh]+rng.uniform(0.,.0125,len(fresh)))
    idx = np.searchsorted(receipt,t,side='right')-1
    recorded = observed[fresh,6:8]*rng.uniform(.985,1.015,2) + RAD*(rng.uniform(-.25,.25,2)+rng.normal(0.,.10,(len(fresh),2)))
    valid = idx>=0
    observed[valid,6:8] = recorded[idx[valid]]
    observed[valid,8] = observed[fresh,8][idx[valid]]
    observed[~valid,8] = -DT
    return observed


def cases(n_backgrounds):
    rng = np.random.default_rng(71381)
    nominal = {k:v[0] for k,v in FACTORS.items()}
    for b in range(n_backgrounds):
        # A different repeatable initial state and a small unknown background at each holdout.
        base = {k:v[0]+.20*v[1]*rng.uniform(-1,1) for k,v in FACTORS.items()}
        start = rng.uniform(-.5,.5)
        changes = [('reference',[],nominal), ('baseline',[],base)]
        for k, (_, delta, _) in FACTORS.items():
            for sign in (-1,1):
                changes.append(('single',[(k,sign)],dict(base, **{k:base[k]+sign*delta})))
        for a,c in (('drive_scale','restoring_scale'), ('mu','right_heel_relief_mm'), ('left_loss','geometry_offset_deg')):
            # Reverse the mixture in every other pair of backgrounds.
            direction = 1 if b%4<2 else -1
            adjustment = {a:base[a]+direction*FACTORS[a][1], c:base[c]-direction*FACTORS[c][1]}
            changes.append(('mixture',[(a,direction),(c,-direction)],dict(base, **adjustment)))
        for kind, offsets, values in changes:
            attrs = {k:v for k,v in values.items() if k in sim.Machine.__dataclass_fields__}
            machine = replace(study.trials.NOMINAL, **attrs, sign=1 if b%2==0 else -1, start_roll_deg=start)
            change = sim.PlantChange(0., machine.mu, values['drive_scale'], values['restoring_scale'])
            case = study.Case(str(b), machine, (change,), values['yaw_drift'], round(values['miss_every']))
            yield b,kind,offsets,case,values


def run_one(args):
    serial,(bg,kind,offsets,case,params),settings,seconds,cad = args
    observer = Recorder(case,settings)
    trace = sim.run(case.machine, sim.SELECTED, seconds, cad, controller=observer, changes=case.changes)
    window_summaries = {f'{max(.5,end-4.):g}-{end:g}':features(observer.rows,max(.5,end-4.),end)
                        for end in np.arange(4.,seconds+.001,4.) if end<=trace[-1,0]+.001}
    return dict(background=bg, start_sign=case.machine.sign, start_roll_deg=case.machine.start_roll_deg,
                kind=kind, offsets=offsets, parameters=params, seconds=float(trace[-1,0]),
                measured=features(observer.rows), time_windows=window_summaries,
                stressed=features(readout_stress(observer.rows, 92451+serial)))


def array(row, field='measured'):
    return np.array([row[field][k] for k in FEATURES], float)


def distance(train, query, groups):
    floor = np.array([v[0] for v in FEATURES.values()])
    scale = np.maximum(floor, np.nanmedian(abs(train),axis=0))
    keep = np.isfinite(train).all(axis=0) & np.isfinite(query)
    standardized = (train[:,keep]-query[keep])/scale[keep]
    names = groups[keep]
    by_group = [np.mean(standardized[:,names==g]**2,axis=1) for g in np.unique(names)]
    return np.sqrt(np.mean(by_group,axis=0))


def diagnose(rows, observed_field='measured'):
    """One unseen background at a time, same known start direction. Never train on a mixture."""
    groups = np.array([v[1] for v in FEATURES.values()])
    backgrounds = sorted({r['background'] for r in rows})
    references = {r['background']:array(r) for r in rows if r['kind']=='reference'}
    matches, effects = [], {}
    direct = {k:dict(feature=f, true_positive=0, positive=0, false_positive=0, negative=0,
                     mixture_detected=0, mixture_with_factor=0) for k,f in DIRECT_CHECKS.items()}
    for b in backgrounds:
        # A single real run has no copy with the true unperturbed background.
        # Subtract the nominal prediction for its known start only. Matched twins
        # below describe sensitivities, not measurements available on the robot.
        training = [r for r in rows if r['background']!=b and r['background']%2==b%2 and r['kind'] in ('single','baseline')]
        if not training:
            continue
        training_vectors = np.array([array(r)-references[r['background']] for r in training])
        thresholds = {}
        for k, f in DIRECT_CHECKS.items():
            j = list(FEATURES).index(f)
            other = [i for i,r in enumerate(training) if not r['offsets'] or r['offsets'][0][0]!=k]
            thresholds[k] = max(FEATURES[f][0], np.nanquantile(abs(training_vectors[other,j]), .95))
        for r in rows:
            if r['background']!=b or r['kind']=='reference':
                continue
            vector = array(r, observed_field)-references[b]
            d = distance(training_vectors, vector, groups)
            per_factor = {}
            for i in np.argsort(d):
                off = training[i]['offsets']
                name, direction = off[0] if off else ('baseline',0)
                if name not in per_factor:
                    per_factor[name] = (float(d[i]),int(direction))
            ordered = list(per_factor)
            best, second = per_factor[ordered[0]], per_factor[ordered[1]]
            separation = (second[0]-best[0])/max(second[0],1.e-9)
            matches.append(dict(background=b, kind=r['kind'], truth=r['offsets'],
                                ranked=ordered[:3], nearest_sign=best[1], distance=best[0], margin=separation))
            truth = {k for k,s in r['offsets']}
            for k, f in DIRECT_CHECKS.items():
                above = abs(vector[list(FEATURES).index(f)])>thresholds[k]
                counts = direct[k]
                if r['kind']=='mixture':
                    counts['mixture_with_factor'] += int(k in truth)
                    counts['mixture_detected'] += int(k in truth and above)
                elif k in truth:
                    counts['positive'] += 1
                    counts['true_positive'] += int(above)
                else:
                    counts['negative'] += 1
                    counts['false_positive'] += int(above)
    for name in FACTORS:
        diffs = []
        for b in backgrounds:
            pair = {r['offsets'][0][1]:array(r) for r in rows if r['kind']=='single' and r['background']==b and r['offsets'][0][0]==name}
            diffs.append(.5*(pair[1]-pair[-1]))
        a = np.asarray(diffs)
        effects[name] = {k: dict(median=float(np.nanmedian(v)), positive=int(np.sum(v>0)), negative=int(np.sum(v<0)),
                                  n=int(np.sum(np.isfinite(v)))) for k,v in zip(FEATURES,a.T) if np.isfinite(v).any()}
    out = {}
    for k in FACTORS:
        subset = [m for m in matches if m['kind']=='single' and m['truth'][0][0]==k]
        guesses = [m['ranked'][0] for m in subset]
        out[k] = dict(n=len(subset), first=sum(g==k for g in guesses),
                      signed_first=sum(m['ranked'][0]==k and m['nearest_sign']==m['truth'][0][1] for m in subset),
                      top3=sum(k in m['ranked'] for m in subset),
                      confusion={g:guesses.count(g) for g in sorted(set(guesses))})
    by_family = {}
    for family in sorted(set(FAMILY.values())-{'baseline'}):
        subset = [m for m in matches if m['kind']=='single' and FAMILY[m['truth'][0][0]]==family]
        guesses = [FAMILY[m['ranked'][0]] for m in subset]
        by_family[family] = dict(n=len(subset), first=guesses.count(family),
                                 confusion={g:guesses.count(g) for g in sorted(set(guesses))})
    # Fixed illustrative acceptance thresholds. Report false identifications and rejections.
    accepted = [m for m in matches if m['distance']<=1. and m['margin']>=.20]
    confidence = {}
    for kind in ('single','baseline','mixture'):
        subset = [m for m in accepted if m['kind']==kind]
        confidence[kind] = dict(total=sum(m['kind']==kind for m in matches), accepted=len(subset),
                                first_in_truth=sum(m['ranked'][0] in ({k for k,_ in m['truth']} or {'baseline'}) for m in subset))
    return dict(by_factor=out, by_family=by_family, direct_channel_checks=direct, acceptance=confidence,
                half_high_minus_low=effects, blind_predictions=matches)


def compare_windows(rows):
    summaries = {}
    for window in sorted({w for row in rows for w in row['time_windows']}):
        segment = [dict(row, measured=row['time_windows'][window]) for row in rows if window in row['time_windows']]
        # If an integration ends before the requested window, leave its paired
        # experiment out of this comparison rather than inventing its observations.
        complete = {bg for bg in {row['background'] for row in segment}
                    if sum(r['background']==bg and r['kind'] in ('reference','baseline','single') for r in segment)
                    == 2+2*len(FACTORS)}
        matched = [r for r in segment if r['background'] in complete]
        if len(complete) < 4:
            continue
        diag = diagnose(matched)
        summaries[window] = dict(rows=len(matched), single=len([r for r in matched if r['kind']=='single']),
                                 first=sum(x['first'] for x in diag['by_factor'].values()),
                                 top3=sum(x['top3'] for x in diag['by_factor'].values()),
                                 direct_channel_checks=diag['direct_channel_checks'])
    return summaries


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--workers', type=int, default=2)
    p.add_argument('--backgrounds', type=int, default=6)
    p.add_argument('--seconds', type=float, default=12.)
    p.add_argument('--settings', type=Path, help='JSON dictionary of fixed common Settings (or object with settings member)')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--cad', type=Path, default=sim.gait.plant.SOURCE)
    args = p.parse_args()
    if args.workers < 1 or args.backgrounds < 4 or args.backgrounds % 2 or args.seconds < 4.:
        p.error('use at least one worker, an even number of at least four backgrounds, and at least four seconds')
    if args.settings:
        values = json.loads(args.settings.read_text(encoding='utf-8-sig'))
        settings = study.Settings(**values.get('settings',values))
    else:
        settings = study.FROZEN
    jobs = [(i,c,settings,args.seconds,args.cad) for i,c in enumerate(cases(args.backgrounds))]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(run_one,jobs))
    stress = diagnose(rows, observed_field='stressed')
    result = dict(settings=asdict(settings), seed=71381, factors=FACTORS, scales_and_groups=FEATURES,
                  duration_s=args.seconds, backgrounds=args.backgrounds, rows=rows,
                  diagnostics=diagnose(rows), fixed_windows=compare_windows(rows),
                  readout_stress={key:stress[key] for key in ('by_factor','by_family','direct_channel_checks','acceptance')})
    args.out.parent.mkdir(exist_ok=True, parents=True)
    temporary = args.out.with_suffix('.tmp')
    temporary.write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    temporary.replace(args.out)
    print(len(rows),'closed-loop walks;',len(result['diagnostics']['blind_predictions']),'withheld classifications')


if __name__=='__main__':
    main()
