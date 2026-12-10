"""Compare yaw and floor motion before/after peak roll in the same field cycles.

Input is the field JSON from cycle_work_response.py and its decoded trial folders.
Positive yaw is right. Floor marker displacements use the forward and left axes
at the beginning of each half-cycle, shared by its outbound and return phases.
"""
import argparse
import json
from pathlib import Path

import numpy as np

import support_marker_replay as support


def split_at_peak(t, roll, lo, hi, sign):
    if not support.bracket(t, lo, hi):
        return None
    i = np.flatnonzero((t >= lo) & (t <= hi))
    if not len(i):
        return None
    peak = i[np.argmax(sign*roll[i])]
    if sign*roll[peak] < np.deg2rad(1.5) or min(t[peak]-lo, hi-t[peak]) < .02:
        return None
    return (lo, t[peak], hi)


def delta(t, values, lo, hi):
    return float(np.interp(hi,t,values)-np.interp(lo,t,values))


def confirmed_positive_peak(t, roll, lo, hi):
    best = None
    for i in np.flatnonzero((t >= lo) & (t <= hi)):
        if best is None or roll[i] >= roll[best]:
            best = i
        elif (roll[best] >= np.deg2rad(1.5) and t[i]-t[best] >= .010
              and roll[best]-roll[i] >= np.deg2rad(.1)):
            return t[best], t[i]
    return None


def early_return(t, roll, td, yaw, lo, mid, end):
    confirmed = confirmed_positive_peak(t,roll,lo,mid)
    if not confirmed or confirmed[1]+.080 >= mid or not support.bracket(td,lo,end):
        return None
    at = confirmed[1]+.080
    # Only the last heading sample available at each event enters the predictor.
    i0, ip, ia = np.searchsorted(td,[lo,confirmed[0],at],side='right')-1
    fixed = {}
    for ms in (60,80,100):
        sample = confirmed[1]+ms*.001
        if sample < mid:
            j = np.searchsorted(td,sample,side='right')-1
            fixed[ms] = float(np.rad2deg((yaw[j]-yaw[i0])+(yaw[j]-yaw[ip])))
    return dict(at=at, peak=confirmed[0], confirmed=confirmed[1],
                so_far=float(np.rad2deg(yaw[ia]-yaw[i0])), since_peak=float(np.rad2deg(yaw[ia]-yaw[ip])),
                full_cycle=float(np.rad2deg(delta(td,yaw,lo,end))), unit_slope_deg=fixed)


def gyro_only(folder, until):
    ti, roll, *_ = support.replay.recorded_motion(folder/'decoded', sensor_time=True, need_feet=False)
    td, _, _, yaw = support.replay.drive_and_heading(folder/'decoded')
    crosses = np.flatnonzero(np.diff(np.signbit(roll)))+1
    estimates = []
    for i,j,k in zip(crosses,crosses[1:],crosses[2:]):
        lo, mid, end = ti[[i,j,k]]
        if roll[i] <= 0 or lo < 3 or end > until or not (.12 <= mid-lo <= .8 and .12 <= end-mid <= .8):
            continue
        if not support.bracket(ti,lo,end) or min(roll[j:k]) > -np.deg2rad(1.5):
            continue
        prediction = early_return(ti,roll,td,yaw,lo,mid,end)
        if prediction is not None:
            estimates.append(dict(start=lo, mid=mid, end=end, **prediction))
    return estimates


def turn_forecast(runs):
    """Test a single slope on whole unseen runs, for a fixed 80 ms observation."""
    groups = {k: [r['early_return'] for r in rows if 'early_return' in r] for k,rows in runs.items()}
    results = {}
    for run, test in groups.items():
        train = [r for k,group in groups.items() if k != run for r in group]
        if not train or not test:
            continue
        x = np.array([r['since_peak'] for r in train])
        y = np.array([r['full_cycle']-r['so_far'] for r in train])
        if x@x == 0:
            continue
        slope = float((x@y)/(x@x))
        results[run] = dict(slope=slope, predictions=[r['so_far']+slope*r['since_peak'] for r in test])
    return results


def analyze(folder, rows):
    report = json.loads((folder/f'walk-{folder.name}.json').read_bytes())
    visits = report['controller_observation'].get('timing_probe',{}).get('visits',[])
    cad = support.replay.sim.gait.plant.SOURCE
    markers, soles = support.marker_geometry(cad)
    ti, roll, *_ = support.replay.recorded_motion(folder/'decoded', sensor_time=True)
    td, _, _, yaw = support.replay.drive_and_heading(folder/'decoded')
    last = max(r['end'] for r in rows)
    time, _, _, _, _, _, torso = support.capture(folder, markers, soles, 145, end_s=last+.1)
    grid = np.loadtxt(folder/'video/floor.csv',delimiter=',',skiprows=1)
    grid = grid[grid[:,3] < 9.]
    tv = grid[:,0]
    initial = json.loads((folder/'video/floor-summary.json').read_bytes())['145']['initial_heading']
    heading = np.deg2rad(initial + grid[:,1])
    # Match the observed torso and foot angles while allowing simulated yaw to evolve.
    # Compare the same three sole contact assumptions on all four walks.
    models = {}
    for k, torsion in [('equal',(4.,4.)), ('left_soft',(.5,4.)), ('right_soft',(4.,.5))]:
        models[k] = support.model_trace(folder, markers, cad, torsion_mm=torsion,
                                        sliding_friction=.35, duration=last)
    result = []
    for r in rows:
        for sign, lo, hi in [(1,r['start'],r['mid']), (-1,r['mid'],r['end'])]:
            bounds = split_at_peak(ti,roll,lo,hi,sign)
            if bounds is None or not support.bracket(td,lo,hi):
                continue
            item = dict(start=lo, peak=bounds[1], end=hi, swing='left' if sign==1 else 'right')
            # The controller names the visit for its *next* swing. The crossing
            # ending this return belongs to that visit, not the preceding one.
            matched = [v for v in visits if v.get('central_crossing_s') is not None
                       and abs(v['central_crossing_s']-hi) <= .015 and v['start_s'] < hi < v['end_s']
                       and v['side'] != item['swing']]
            if len(matched) == 1:
                v = matched[0]
                item['return_probe'] = dict(assignment=v['assignment'], marked_ticks=v['marked_ticks'])
            if sign==1:
                estimate = early_return(ti,roll,td,yaw,lo,hi,r['end'])
                if estimate is not None:
                    item['early_return'] = estimate
            for name, a, b in zip(('out','back'),bounds,bounds[1:]):
                part = dict(gyro=float(np.rad2deg(delta(td,yaw,a,b))),model={})
                if support.bracket(time,a,b):
                    part['torso_video'] = delta(time,torso['nominal'],a,b)
                if support.bracket(tv,lo,hi):
                    axis = np.interp(lo,tv,heading)
                    part['floor'] = {side: support.displacement(tv,grid[:,col:col+2],a,b,axis)
                                     for side,col in [('left',8),('right',6),('upper_hip',10)]}
                for k,m in models.items():
                    t = m[:,0]
                    ty = t-support.replay.sim.SAMPLE  # yaw is sampled before the physics step
                    if support.bracket(ty,lo,hi) and support.bracket(t,lo,hi):
                        axis = -np.interp(lo,ty,m[:,3])
                        part['model'][k] = dict(yaw=float(np.rad2deg(delta(ty,m[:,3],a,b))),
                            **{s: support.displacement(t,np.c_[-m[:,j+2],m[:,j]],a,b,axis)
                               for s,j in [('left',8),('right',9)]})
                item[name] = part
            result.append(item)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('field', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--trials', type=Path, default=Path('analysis/local'))
    parser.add_argument('--gyro-check', action='append', nargs=2, default=[], metavar=('TRIAL','END_S'))
    args = parser.parse_args()
    runs = json.loads(args.field.read_bytes())['runs']
    data = {name: analyze(args.trials/name, rows) for name, rows in runs.items() if rows}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    holdout = {name: gyro_only(args.trials/name,float(end)) for name,end in args.gyro_check}
    args.output.write_text(json.dumps(dict(runs=data,forecast=turn_forecast(data),gyro_check=holdout),
                                      indent=2,allow_nan=False),encoding='utf8')
