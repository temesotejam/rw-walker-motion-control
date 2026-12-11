"""Estimate the energy of an inward return from onboard observations at low roll speed."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

import walk_run_diagnostics as diagnostics


RAD = np.pi / 180.
# Same roll inertia as the firmware, and a separate flywheel axial inertia.
BODY_I = 1. / (1000. * diagnostics.plant.WITH_FEET[0])
WHEEL_I = diagnostics.plant.gait.WHEEL_INERTIA
MODELS = {
    'side': (),
    'lean': ('lean_deg',),
    'wheel': ('lean_deg', 'wheel_virtual_mj'),
    'feet': ('lean_deg', 'wheel_virtual_mj', 'support_deg', 'free_deg'),
    'net': ('net_virtual_mj',),
    'lean_net': ('lean_deg', 'net_virtual_mj'),
    'wheel_quiet': ('lean_deg', 'wheel_virtual_mj', 'quiet_fraction'),
    'quiet': ('quiet_fraction',),
}


def shaft_momentum(raw, meta, times):
    """Shaft-angle-derived angular momentum, for retrospective work estimates only."""
    pt, vals = raw['position']
    if len(pt) < 2:
        return np.full_like(times, np.nan)
    wrap = (2**32)*.01
    delta = (np.diff(vals[:,0])+wrap/2) % wrap-wrap/2
    pos = np.r_[0.,np.cumsum(delta)][:,None]
    def positions(t):
        return diagnostics.interpolate(pt,pos,t,.025)[:,0]
    rpm = (positions(times+.010)-positions(times-.010))*meta['wheel_position_to_speed_sign']/.120
    rate = diagnostics.interpolate(*raw['shaft_body_rate'],times,.025)[:,0]*RAD
    assert meta['wheel_speed_to_body_sign'] == -1
    return WHEEL_I*(rpm*np.pi/30.-rate)


def anchors(t, angle, rate, start):
    """One slow point per excursion; a dwell needs a separate 100 ms at low speed."""
    last = None
    dwell = None
    rows = []
    for i in range(len(t)):
        if t[i] < start:
            continue
        slow = abs(angle[i]) >= 4. and abs(rate[i]) <= 4.
        if last is not None and abs(angle[i]-angle[last]) >= 1. and abs(rate[i]) >= 8.:
            last = dwell = None
        if not slow:
            continue
        if last is None:
            last = i
            rows.append((i,'turn'))
        q = np.searchsorted(t,t[i]-.100)
        if (dwell is None and t[i]-t[q]>=.090 and np.max(np.diff(t[q:i+1]))<=.012
                and np.ptp(angle[q:i+1])<=.5 and np.mean(abs(rate[q:i+1])<=4.)>=.80):
            dwell = i
            rows.append((i,'dwell'))
    return rows


def events(path, cutoff):
    folder = path/'decoded'
    meta = json.loads((folder/'metadata.json').read_bytes())
    audit = meta['step_energy_audit']
    with (folder/'step_energy_decisions.csv').open(encoding='utf-8-sig',newline='') as file:
        rows = list(csv.DictReader(file))
    def col(key):
        return np.array([float(r[key] or 'nan') for r in rows])
    t = col('decision_us')*1.e-6
    angle, rate = col('angle_rad')/RAD, col('rate_rad_s')/RAD
    left, right = (col(s+'_rad')/RAD-audit['initial_'+s+'_rad']/RAD for s in ('left','right'))
    applied, rpm = col('applied_ma'), col('encoder_rpm')
    good = (col('valid')==1) & (col('decision_us')-col('capture_us') <= 75000)
    _, _, samples, epoch, _ = diagnostics.clock_and_rows(folder)
    raw, _ = diagnostics.streams(samples,meta,audit['epoch_boot_us'])
    momentum = shaft_momentum(raw,meta,t)
    # t_test_ms is measured from the test epoch and rounded down to milliseconds.
    vt, volts = raw['voltage']
    vt = vt+.001+diagnostics.relative_ms(epoch,audit['epoch_boot_us'])*.001
    indices = np.searchsorted(vt,t,side='right')-1
    torque = np.array([diagnostics.plant.field_wheel_torque(u,n,volts[v,0]) if v>=0 else np.nan
                       for u,n,v in zip(applied,rpm,indices)])
    result = []
    points = anchors(t,angle,rate,3.)
    # Fixed 100 ms landmarks, using only prior measurements to identify a quiet pose.
    for i in np.searchsorted(t,np.arange(3.,cutoff,.1)):
        if i>=len(t):
            break
        q = np.searchsorted(t,t[i]-.100)
        if abs(angle[i])>=4. and np.ptp(angle[q:i+1])<=.5 and np.mean(abs(rate[q:i+1])<=4.)>=.80:
            points.append((i,'quiet_grid'))
    for i,kind in points:
        j, k, b = np.searchsorted(t, [t[i]+.120, t[i]+.250, t[i]+.500])
        # Use the newest *past* observation at or before t-40 ms.
        prev = np.searchsorted(t,t[i]-.040,side='right')-1
        q = np.searchsorted(t,t[i]-.100)
        if (prev<0 or b>=len(t) or t[b]>cutoff or np.max(np.diff(t[q:b+1]))>.012 or not good[i]
                or not np.all(np.isfinite(torque[q:i+1])) or not np.all(np.isfinite(rate[q:b+1]))
                or not np.all(np.isfinite(angle[q:b+1]))):
            continue
        side = 1 if angle[i]>0 else -1
        inward = -side*rate
        x = -side*(angle[i:b+1]-angle[i])
        moving = (x>=1.) & (inward[i:b+1]>=8.)
        # Require two successive observations to reject isolated IMU spikes.
        idx = np.flatnonzero(moving[:-1]&moving[1:])
        onset = i+idx[0] if len(idx) else None
        shaft = momentum[i:b+1]
        work = np.cumsum(np.r_[0.,500.*(rate[i:b]+rate[i+1:b+1])*RAD*np.diff(shaft)])
        def measured_work(index):
            return float(work[index-i]) if index is not None and np.isfinite(work[index-i]) else None
        support, free = (right[i],left[i]) if side==1 else (left[i],right[i])
        a_in = (inward[i]-inward[prev])*RAD/(t[i]-t[prev])
        # Equivalent work for one degree of *hypothetical* inward displacement.
        wheel_nm = torque[i]
        kinetic = 500.*BODY_I*(inward[j]*RAD)*abs(inward[j]*RAD)
        record = dict(run=path.name,kind=kind,side='right' if side==1 else 'left',t=t[i],
                           lean_deg=abs(angle[i]),support_deg=support,free_deg=free,
                           wheel_virtual_mj=-side*1000.*wheel_nm*RAD,net_virtual_mj=1000.*BODY_I*a_in*RAD,
                           extra_virtual_mj=-side*1000.*RAD*(wheel_nm-np.mean(torque[q:i])),
                           quiet_fraction=float(np.mean(abs(rate[q:i+1])<=4.)),
                           held=bool(np.ptp(angle[q:i+1])<=.5 and np.mean(abs(rate[q:i+1])<=4.)>=.80),
                           initial_kinetic_mj=500.*BODY_I*inward[i]*abs(inward[i])*RAD**2,
                           signed_kinetic_mj=kinetic,released=bool(onset is not None and onset<k),
                           onset_s=None if onset is None else t[onset]-t[i],
                           crossed=bool(np.any(side*angle[i:b+1]<=0.)),
                           work_at_120ms=measured_work(j),work_at_onset=measured_work(onset))
        if kind=='dwell':
            # Follow the same inhibited side, including delayed restarts. Re-anchor
            # at motion onset so the long wait does not accumulate encoder noise.
            record['departure'] = None
            record['follow_end'] = 'cutoff'
            record['inward_attempts'] = []
            n = np.searchsorted(t,cutoff)
            for h in range(i+1,min(n,len(t))-1):
                if t[h]-t[h-1]>.012:
                    record['follow_end']='gap'
                    break
                if abs(angle[h]-angle[i])>=2. and side*(angle[h]-angle[i])>0:
                    record['follow_end']='outward'
                    break
                if inward[h]<8. or inward[h-1]>=8.:
                    continue
                end = min(n,np.searchsorted(t,t[h]+.150),len(t))
                targets = np.flatnonzero(side*(angle[h]-angle[h:end])>=1.)
                if not len(targets):
                    continue
                z = h+targets[0]
                if np.max(np.diff(t[h:z+1]))>.012:
                    record['follow_end']='gap'
                    break
                before = np.searchsorted(t,t[h]-.060)
                avg_rate = .5*(rate[h:z]+rate[h+1:z+1])*RAD
                w = 1000.*np.sum(avg_rate*np.diff(momentum[h:z+1]))
                tau = -side*1000.*(momentum[h]-momentum[before])/(t[h]-t[before])
                record['departure']=dict(t=t[h],one_deg_s=t[z],delay_s=t[h]-t[i],lean_deg=abs(angle[h]),
                    support_deg=(right[h] if side==1 else left[h]) if good[h] else None,
                    free_deg=(left[h] if side==1 else right[h]) if good[h] else None,
                    mean_inward_mNm=tau if np.isfinite(tau) else None,
                    first_degree_work_mj=w if np.isfinite(w) else None)
                end = min(n,np.searchsorted(t,t[h]+.8),len(t))
                zero = np.flatnonzero(side*angle[z:end]<=0.)
                record['departure']['central_crossing_s'] = None
                if len(zero):
                    crossing = z+zero[0]
                    if np.max(np.diff(t[h:crossing+1]))<=.012:
                        record['departure']['central_crossing_s'] = t[crossing]
                record['follow_end']='departed'
                break
            # Scan until the actual displacement, including any pause between
            # the first gyro spike and sustained inward motion.
            hit = record['departure']['one_deg_s'] if record['departure'] else None
            stop = np.searchsorted(t,hit,side='right') if hit is not None else h+1
            origin = None
            indicated = False
            for u in range(i+1,stop):
                if inward[u]<8. or t[u]-t[u-1]>.012:
                    origin, indicated = None, False
                elif origin is None:
                    origin = u
                elif not indicated and t[u]-t[origin]>=.010 and side*(angle[origin]-angle[u])>=.2:
                    indicated = True
                    reached = bool(hit is not None and 0. <= hit-t[u] <= .150)
                    record['inward_attempts'].append(dict(t=t[u],reached=reached,
                        lead_s=hit-t[u] if reached else None))
            # Alternative requiring net displacement over 40 ms; individual
            # gyro samples can dip below the speed gate during a real return.
            record['displacement_attempts'] = []
            indicated = False
            for u in range(i+1,stop):
                prev40 = np.searchsorted(t,t[u]-.040,side='right')-1
                if prev40<i:
                    continue
                movement = side*(angle[prev40]-angle[u])
                if movement<=0. or np.max(np.diff(t[prev40:u+1]))>.012:
                    indicated = False
                elif not indicated and movement>=.25 and inward[u]>=4.:
                    indicated = True
                    reached = bool(hit is not None and 0.<=hit-t[u]<=.150)
                    record['displacement_attempts'].append(dict(t=t[u],reached=reached,
                        lead_s=hit-t[u] if reached else None))
        result.append(record)
    return result


def fit(train, test, features):
    """Affine work approximation with side-specific intercepts and common slopes."""
    def design(rows):
        return np.array([[1.,float(r['side']=='right'),*(r[key] for key in features)] for r in rows])
    a = design(train)
    y = np.array([r['signed_kinetic_mj'] for r in train])
    coef = np.linalg.lstsq(a,y,rcond=None)[0]
    return coef, design(test) @ coef


def compare(rows, holdout):
    train = [r for r in rows if r['run']!=holdout and r['kind']=='turn']
    result = {}
    for model, features in MODELS.items():
        cv = []
        for run in sorted({r['run'] for r in train}):
            test = [r for r in train if r['run']==run]
            _, pred = fit([r for r in train if r['run']!=run],test,features)
            cv.extend(abs(p-r['signed_kinetic_mj']) for r,p in zip(test,pred))
        other = [r for r in rows if r['run']==holdout]
        coef, pred = fit(train,other,features)
        for r,p in zip(other,pred):
            r.setdefault('prediction',{})[model] = float(p)
        result[model] = dict(coef=coef.tolist(), cv_mae_mj=float(np.mean(cv)), holdout={})
        for kind in ('turn','dwell','quiet_grid'):
            for side in ('left','right','both'):
                group = [r for r in other if r['kind']==kind and (side=='both' or r['side']==side)]
                if group:
                    result[model]['holdout'][kind+'_'+side] = float(np.mean([
                        abs(r['prediction'][model]-r['signed_kinetic_mj']) for r in group]))
    return result


def quiet_validation(rows, holdout):
    """Test balanced gravity/contact in a held pose. No fitted release threshold."""
    results = {}
    for group in ('previous','held_out'):
        sample = [r for r in rows if r['kind']=='quiet_grid' and (r['run']==holdout)==(group=='held_out')]
        metrics = {}
        for name, key in [('at_rest',None),('wheel','wheel_virtual_mj'),('change','extra_virtual_mj')]:
            forecasts = [r['initial_kinetic_mj']+(r[key] if key else 0.) for r in sample]
            errors = [abs(f-r['signed_kinetic_mj']) for f,r in zip(forecasts,sample)]
            metrics[name] = dict(mae_mj=float(np.mean(errors)) if errors else None)
        # Evaluate the compound rule separately in each unseen run; no grid
        # landmark or dwell enters the ordinary-turn coefficient fit.
        for kind in ('turn','quiet_grid'):
            chosen = [r for r in rows if r['kind']==kind and (r['run']==holdout)==(group=='held_out')]
            errors = {k:[] for k in ('wheel_everywhere','rest_when_held','wheel_when_held')}
            for run in sorted({r['run'] for r in chosen}):
                train = [r for r in rows if r['kind']=='turn' and r['run'] not in (run,holdout)]
                test = [r for r in chosen if r['run']==run]
                _, ordinary = fit(train,test,MODELS['wheel'])
                for r,p in zip(test,ordinary):
                    actual, rest = r['signed_kinetic_mj'], r['initial_kinetic_mj']
                    errors['wheel_everywhere'].append(abs(p-actual))
                    errors['rest_when_held'].append(abs((rest if r['held'] else p)-actual))
                    errors['wheel_when_held'].append(abs((rest+r['wheel_virtual_mj'] if r['held'] else p)-actual))
            metrics[kind] = {k:float(np.mean(v)) if v else None for k,v in errors.items()}
        results[group] = dict(n=len(sample),released=sum(r['released'] for r in sample),metrics=metrics)
    return results


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--trial',action='append',nargs=2,required=True,metavar=('FOLDER','END_S'))
    parser.add_argument('--holdout',required=True)
    args = parser.parse_args()
    rows = [r for path,end in args.trial for r in events(Path(path),float(end))]
    if not any(r['run']==args.holdout for r in rows):
        parser.error('held-out run missing from events')
    if len({r['run'] for r in rows if r['run']!=args.holdout and r['kind']=='turn'})<2:
        parser.error('need at least two training runs with observed turns')
    models = compare(rows,args.holdout)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(dict(holdout=args.holdout,cutoff_s={Path(p).name:float(end) for p,end in args.trial},
                                          models=models,quiet=quiet_validation(rows,args.holdout),
                                          events=rows),indent=2,allow_nan=False),encoding='utf8')
