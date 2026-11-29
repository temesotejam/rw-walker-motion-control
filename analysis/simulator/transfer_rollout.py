"""Short-horizon body rollouts with changed wheel pulses and frozen initial foot pose.

Fit only on the named development walks. Validation uses the applied command sequence
to replay the recorded input. Counterfactuals replace that sequence from the branch.
All times in ms, body/foot angles in degrees, excitation current in mA.
"""
import argparse
import csv
import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

from foot_kinematics import FootHistory
from return_model import read_rows

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'support'))
from score_observed_transfers import gyro_samples, measurement_epoch


STEP = 5
HORIZONS = (25, 75, 125)
DEVELOPMENT = (31326458, 33863489, 34374950, 38871004, 41018458, 44453706)
EVALUATION = (64352791, 72996579, 105712643, 302756926)
STOP_PEAK = {64352791: 11021, 72996579: 18990}
WORK_GAIN = .0342528834
COAST_GAIN = (0.0002164565952, 0.0003345881499)
CURRENT_TAU_MS = 31.652


def physical_gain(velocity):
    # d(c*omega^2)/dt = k*omega*i; effective acceleration in deg/s² per mA.
    return np.degrees(WORK_GAIN / (2 * np.where(velocity >= 0, COAST_GAIN[1], COAST_GAIN[0]))) / 1000


def shaped_current(initial, goal, dt):
    tau = np.where(goal == 0, 70., CURRENT_TAU_MS)
    return goal + (initial - goal) * np.exp(-dt / tau)


def pulse_slot(initial, start, end, goal, offset):
    """Mean current and end current over a slot crossing up to two switch edges."""
    before = np.clip(start-offset, 0., STEP)
    on = np.maximum(0., np.clip(end-offset, 0., STEP)-before)
    charge = 0.
    current = initial
    for dt,target,tau in ((before,0.,70.),(on,goal,CURRENT_TAU_MS),(STEP-before-on,0.,70.)):
        rise = -np.expm1(-dt/tau)
        charge += target*dt + (current-target)*tau*rise
        current = current + (target-current)*rise
    return charge/STEP,current


class Walk:
    def __init__(self, folder, expected_id):
        meta = json.loads((folder / 'metadata.json').read_bytes())
        self.run = json.loads((folder / 'header.json').read_bytes())['run_start_us']
        if self.run != expected_id or meta['walking_energy']['truncated']:
            raise ValueError(f'Unexpected or incomplete trial in {folder}')
        self.peaks = meta['energy_control_autonomous_peak_events']
        self.records = [r for r in meta['walking_energy']['records'] if r['executed']]
        rows = list(read_rows(folder, 'timeseries'))
        epoch = measurement_epoch(meta)
        t, speed, angle = gyro_samples(meta, rows, epoch)
        last = min(t[-1], self.peaks[-1]['peak_time_ms'] + 500)
        self.t = np.arange(0, last, STEP)
        # Interpolation uses both bounds for observed targets. At initialization use
        # only the most recent IMU event actually received by the control tick.
        self.yv = np.interp(self.t, t, speed, left=np.nan, right=np.nan)
        self.yx = np.interp(self.t, t, angle, left=np.nan, right=np.nan)
        stamps = np.asarray(t)
        left = np.clip(np.searchsorted(stamps, self.t, 'right') - 1, 0, len(t)-1)
        self.ygood = (self.t >= t[0]) & (self.t <= t[-1]) & (
            stamps[np.minimum(left+1, len(t)-1)] - stamps[left] <= 15)
        receipts = {}
        commands = {}
        for r in rows:
            if r['state_id'] != '3':
                continue
            raw = int(r['body_rate_sample_time_us'] or 0)
            if raw:
                receipts.setdefault((raw-epoch) & 0xffffffff, int(r['t_test_ms']) + 1)
            stamp = int(r['roller_applied_command_time_us'] or 0)
            if stamp and r['roller_applied_current_mA'] and r['roller_battery_mV']:
                elapsed = ((stamp - epoch + 2**31) % 2**32 - 2**31) / 1000
                commands.setdefault(elapsed, (int(r['roller_applied_current_mA']), float(r['roller_battery_mV']) / 1000))
        ready = np.maximum(stamps, [receipts[round(x*1000)] for x in t])
        j = np.clip(np.searchsorted(ready, self.t, 'right') - 1, 0, len(t)-1)
        self.x = np.asarray(angle, dtype=float)[j]
        self.v = np.asarray(speed)[j]
        self.ts = stamps[j]
        self.good = (self.t >= ready[0]) & (self.t-self.ts <= 10)
        feet = FootHistory.from_folder(folder)
        self.foot = np.full(len(self.t), np.nan)
        for k, time in enumerate(self.t):
            pair = feet.at(time)
            if pair.left and pair.right:
                self.foot[k] = pair.right.angle_deg - pair.left.angle_deg
        images = [f for f in meta['foot_frames'] if f['state_id']==3 and
                  all(f.get(field) for field in ('timestamp_valid','frame_valid','zero_ready',
                      'right_valid','left_valid','right_control_range_ok','left_control_range_ok'))]
        images.sort(key=lambda f:f['measurement_time_us'])
        ft = np.array([f['measurement_time_us']/1000 for f in images])
        measured = np.array([f['right_deg']-f['left_deg'] for f in images])
        fl = np.searchsorted(ft,self.t,'right')-1
        fr = np.clip(fl+1,0,len(ft)-1)
        usable = (fl>=0) & (self.t<=ft[-1]) & (ft[fr]-ft[fl]<=50)
        self.yfoot = np.where(usable,np.interp(self.t,ft,measured),np.nan)
        self.a0 = np.full(len(self.t), np.nan)
        lag = 20 // STEP
        intervals = self.ts[lag:] - self.ts[:-lag]
        valid = self.good[lag:] & self.good[:-lag] & (intervals >= 10) & (intervals <= 30)
        self.a0[lag:] = np.divide(1000*(self.v[lag:]-self.v[:-lag]), intervals,
                                  out=np.full(len(intervals), np.nan), where=valid)
        # Extrapolate the last received body angle to the slot without using a later frame.
        self.x += self.v * (self.t-self.ts) / 1000
        if not commands:
            raise ValueError(f'No applied command history in {folder}')
        times, inputs = zip(*sorted(commands.items()))
        commands_ma, volts = np.asarray(inputs).T
        saturation = 329.547119 + 46.253815*(volts-7.50)
        self.command_times = np.asarray(times)
        self.goals = commands_ma / (1 + (np.abs(commands_ma)/saturation)**3.86)**(1/3.86)
        voltages = [(int(r['t_test_ms'])+1, int(r['roller_battery_mV'])/1000)
                    for r in rows if r['state_id']=='3' and r['roller_battery_mV']]
        vt,vb = np.asarray(voltages).T
        known = np.searchsorted(vt,self.t,'right')-1
        local_sat = 329.547119+46.253815*(vb[known]-7.50)
        self.full_goals = np.where(known>=0,1200/(1+(1200/local_sat)**3.86)**(1/3.86),np.nan)
        # Integrate at the actual applied switch times; initial current before START is zero.
        self.edge_i = [0.]
        for idx, dt in enumerate(np.diff(times)):
            self.edge_i.append(float(shaped_current(self.edge_i[-1], self.goals[idx], dt)))
        self.edge_i = np.asarray(self.edge_i)
        self.current = self.waveform(self.t)
        self.mid_current = self.waveform(self.t + STEP / 2)

    def waveform(self, query):
        k = np.searchsorted(self.command_times, query, 'right') - 1
        return np.where(k >= 0, shaped_current(self.edge_i[k], self.goals[k],
                                               np.maximum(0., query-self.command_times[k])), 0.)

    def starts(self, span, spacing):
        indices = np.arange(0, len(self.t)-span//STEP, spacing//STEP)
        indices = indices[(self.t[indices] >= 300) & self.good[indices] &
                          np.isfinite(self.x[indices]+self.v[indices]+self.foot[indices]+self.a0[indices]) &
                          (np.abs(self.v[indices]) >= 3) & (np.abs(self.v[indices]) <= 65) &
                          (np.abs(self.x[indices]) <= 12)]
        return indices[np.all(self.ygood[indices[:, None]+np.arange(span//STEP+1)], axis=1)]


def basis(x, v, feet):
    # Terms encode neutral offset, restoring torque, damping and foot-dependent neutral shift.
    return np.stack((np.ones_like(v), -x, -v, feet), axis=-1)


def fit(walks):
    groups = []
    foot_groups = []
    for w in walks:
        ids = w.starts(20, 20)
        end = ids + 20//STEP
        interval = (w.t[end] - w.ts[ids]) / 1000
        avg_i = w.mid_current[ids[:, None] + np.arange(20//STEP)].mean(axis=1)
        # Integrated velocity balance over a short measured interval. Use midpoint
        # angle/rate for damping and restoration when identifying the plant offline.
        v = (w.v[ids]+w.yv[end])/2
        b = basis((w.x[ids]+w.yx[end])/2, v, w.foot[ids])
        a = (w.yv[end]-w.v[ids])/interval
        groups.append((b, avg_i*physical_gain(v), a))
        # Identify passive leg motion separately from the body response. Measured camera
        # timestamps are labels here; the free rollout only reads feet at the initial time.
        fx = np.stack([np.ones(len(ids)),w.x[ids],w.v[ids],w.yfoot[ids]],axis=1)
        fy = (w.yfoot[end]-w.yfoot[ids]) / .020
        good = np.isfinite(fy) & np.isfinite(fx).all(axis=1)
        foot_groups.append((fx[good]/np.sqrt(good.sum()),fy[good]/np.sqrt(good.sum())))
    sizes = [len(g[0]) for g in groups]
    design = np.vstack([np.column_stack((b, current))/np.sqrt(n) for (b,current,_),n in zip(groups,sizes)])
    obs = np.concatenate([a/np.sqrt(n) for (_,_,a),n in zip(groups,sizes)])
    # Fixed work gain and a diagnostic freely identified gain. Never infer causality
    # from the latter on commanded, feedback-selected data.
    beta = np.linalg.lstsq(design[:, :-1], obs-design[:, -1], rcond=None)[0]
    free = np.linalg.lstsq(design, obs, rcond=None)[0]
    foot = np.linalg.lstsq(np.vstack([x for x,y in foot_groups]),np.concatenate([y for x,y in foot_groups]),rcond=None)[0]
    return {'event_gain': (beta, 1., None), 'short_gain': (free[:-1], float(free[-1]), None),
            'coupled': (free[:-1], float(free[-1]),foot)}


def rollout(w, ids, plant, tau_ms, schedules=None, gain_ratio=1., length=125):
    beta,gain,foot_model=plant
    gain *= gain_ratio
    x, v, feet = w.x[ids].copy(), w.v[ids].copy(), w.foot[ids].copy()
    initial_i = w.current[ids]
    i = initial_i.copy()
    residual = w.a0[ids] - (basis(x,v,feet) @ beta + physical_gain(v)*gain*i)
    traces = [(x.copy(), v.copy(), feet.copy())]
    for offset in range(0, length, STEP):
        if schedules is None:
            midpoint_i = w.mid_current[ids + offset//STEP]
        else:
            delay, width, goal = schedules
            midpoint_i,i = pulse_slot(i,delay,delay+width,goal,offset)
        a = basis(x,v,feet) @ beta + physical_gain(v)*gain*midpoint_i
        if tau_ms:
            a += residual * np.exp(-(offset+STEP/2)/tau_ms)
        dt = STEP/1000
        if foot_model is not None:
            b,kx,kv,kf=foot_model
            feet += dt*(b+kx*x+kv*v+kf*feet)
        x += v*dt + a*dt*dt/2
        v += a*dt
        traces.append((x.copy(), v.copy(), feet.copy()))
    return np.stack(traces)


def errors(w, plant, memory, length):
    ids = w.starts(length, 50)
    if not len(ids):
        raise ValueError(f'No usable rollout in {w.run}')
    traj = rollout(w, ids, plant, memory, length=length)[-1]
    end = ids+length//STEP
    error = traj-np.stack([w.yx[end],w.yv[end],w.yfoot[end]])
    substantial = np.max(abs(w.mid_current[ids[:,None]+np.arange(length//STEP)]),axis=1) >= 100
    return dict(n=len(ids), angle_mae_deg=float(abs(error[0]).mean()),
                speed_mae_dps=float(abs(error[1]).mean()), energized_count=int(substantial.sum()),
                foot_difference_mae_deg=float(np.nanmean(abs(error[2]))),
                energized_speed_mae_dps=float(abs(error[1,substantial]).mean()),
                low_current_speed_mae_dps=float(abs(error[1,~substantial]).mean()),
                constant_speed_mae_dps=float(abs(w.v[ids]-w.yv[end]).mean()))


def scenario(w, plant, memory, at, length=125):
    idx = int(np.searchsorted(w.t, at))
    ids = np.array([idx])
    if idx not in w.starts(length, STEP):
        return {'branch_ms': int(w.t[idx]), 'unavailable': True}
    d = float(np.sign(w.v[idx]))
    baseline = rollout(w, ids, plant, memory, length=length)[:, :, 0]
    end = idx+length//STEP
    first = next((r for r in w.records if r['peak_ms'] == STOP_PEAK[w.run]), None)
    full = w.full_goals[idx]
    data = []
    for delay,width in ((0,0),(0,40),(0,80),(25,80),(50,80)):
        sensitivity = []
        for ratio in (.5,1.,1.5):
            trace = rollout(w,ids,plant,memory,(delay,width,d*full),ratio,length)[:,:,0]
            sensitivity.append(dict(gain_ratio=ratio, end_deg=float(trace[-1,0]), end_dps=float(d*trace[-1,1]),
                                    reversal=bool(np.any(d*trace[:,1]<=0)),
                                    crosses_zero=bool(np.any(d*trace[:,0]>=0))))
        data.append(dict(delay_ms=delay,width_ms=width,sensitivity=sensitivity))
    return dict(branch_ms=int(w.t[idx]), evaluation_horizon_ms=length, first_logged_start_ms=first['output_start_ms'],
                entry_deg=float(w.x[idx]), entry_dps=float(d*w.v[idx]), predicted_original_dps=float(d*baseline[-1,1]),
                measured_original_dps=float(d*w.yv[end]), measured_original_deg=float(w.yx[end]),
                predicted_original_deg=float(baseline[-1,0]), alternatives=data)


def video_check(w, rows, fit_params, memory):
    """Replay the applied commands from one initial sensor state per optical interval."""
    checked = []
    for row in rows:
        if int(row['run']) != w.run:
            continue
        lo, hi = float(row['log_start_ms']), float(row['log_end_ms'])
        if hi<=lo:
            continue
        idx = int(np.searchsorted(w.t,lo,'right')-1)
        # If a packet is missing at the event, roll from the last complete state
        # within one camera period. No sample after the label start initializes it.
        while idx>=0 and lo-w.t[idx]<=25 and not (w.good[idx] and
                  np.isfinite(w.x[idx]+w.v[idx]+w.foot[idx]) and
                  (not memory or np.isfinite(w.a0[idx]))):
            idx-=1
        if idx<0 or lo-w.t[idx]>25:
            continue
        length = STEP * math.ceil((hi-w.t[idx])/STEP)
        if idx+length//STEP>=len(w.t) or not w.ygood[idx:idx+length//STEP+1].all():
            continue
        trace = rollout(w,np.array([idx]),fit_params,memory,length=length)[:,0,0]
        x0,x1 = np.interp([lo,hi],w.t[idx]+np.arange(len(trace))*STEP,trace)
        rate = (x1-x0)*1000/(hi-lo)
        checked.append(dict(run=w.run, frame=int(row['frame_hi']), start_ms=lo, end_ms=hi, branch_ms=int(w.t[idx]),
                            optical_dps=float(row['camera_logger_rate_dps']), imu_dps=float(row['imu_rate_dps']),
                            simulated_dps=float(rate), constant_dps=float(w.v[idx])))
    return checked


def policy_branches(w, rows, plant, memory):
    """Compare each proposed advance with the logged commands and the same pulse delayed."""
    results = []
    for row in rows:
        if int(row['run'])!=w.run or int(row['pre_ms'])<=0:
            continue
        ms = int(row['time_ms'])
        idx = int(np.searchsorted(w.t,ms,'right')-1)
        horizon = max(HORIZONS)
        if idx < 0 or idx+horizon//STEP>=len(w.t) or not w.good[idx]:
            continue
        if not np.isfinite(w.x[idx]+w.v[idx]+w.foot[idx]):
            continue
        direction = int(row['side'])
        goal = direction * w.full_goals[idx]
        if direction*w.v[idx]<=0 or not np.isfinite(goal):
            continue
        width = int(row['pre_ms'])
        ids = np.array([idx])
        # 2 ms nominal queue latency; compare against the first actual pulse on this peak.
        delay = ms-w.t[idx]+2
        actual = next((a for a in w.records if a['peak_ms']==int(row['peak_ms']) and
                       a['output_start_ms']>=ms and a['side']==direction),None)
        alternatives = dict(early=(delay,width,goal),coast=(0,0,goal))
        if actual is not None:
            alternatives['same_width_at_recorded_start']=(actual['output_start_ms']-w.t[idx],width,goal)
        def consume(seq,ratio=1.):
            track = rollout(w,ids,plant,memory,seq,gain_ratio=ratio,length=horizon)[:,:,0]
            return dict(end_deg=float(track[-1,0]),end_dps=float(direction*track[-1,1]),
                        reaches_zero=bool(np.any(direction*track[:,0]>=0)),
                        reverses=bool(np.any(direction*track[:,1]<=0)))
        end=idx+horizon//STEP
        result=dict(run=w.run,peak_ms=int(row['peak_ms']),side=direction,branch_ms=int(w.t[idx]),
                    decision_ms=ms,width_ms=width,logged_start_ms=actual['output_start_ms'] if actual else None,
                    observed_deg=float(w.yx[end]),observed_dps=float(direction*w.yv[end]),
                    replay=consume(None), alternatives={k:consume(v) for k,v in alternatives.items()},
                    early_gain_sensitivity={ratio:consume(alternatives['early'],ratio) for ratio in (0.,.5,1.5)})
        if result['peak_ms']==STOP_PEAK.get(w.run):
            result['paths']={'ms':(w.t[idx:end+1]-w.t[idx]).tolist(), 'observed':w.yx[idx:end+1].tolist()}
            for key,sched in [('recorded_input',None),*alternatives.items()]:
                result['paths'][key]=rollout(w,ids,plant,memory,sched,length=horizon)[:,0,0].tolist()
        results.append(result)
    return results


def draw(result, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    branches=[r for r in result.get('policy_branches',[]) if 'paths' in r]
    fig=plt.figure(figsize=(10.5,5.4),layout='constrained')
    grid=fig.add_gridspec(max(1,len(branches)),2 if branches else 1)
    for idx,branch in enumerate(branches):
        motion=fig.add_subplot(grid[idx,0])
        data=branch['paths']
        for field,color,style,label in (
                ('observed','#1a2634','-','Original motion, measured'),
                ('recorded_input','#3479a0',':','Original command, simulated'),
                ('early','#c55620','-','Earlier input, simulated'),
                ('same_width_at_recorded_start','#888888','--','Same width at original start, sim.')):
            if field in data:
                motion.plot(data['ms'],data[field],style,color=color,lw=1.7,label=label)
        motion.set_ylabel('Body angle (deg)')
        motion.set_title(f"Run {branch['run']}   |   earlier input {branch['width_ms']} ms")
        motion.grid(axis='y',alpha=.2)
        motion.legend(fontsize=7.4)
        if idx==len(branches)-1:
            motion.set_xlabel('Time after common initial state (ms)')
    optical=fig.add_subplot(grid[:,-1])
    for key,group in result.get('video_windows',{}).items():
        if group:
            optical.scatter([r['optical_dps'] for r in group],[r['simulated_dps'] for r in group],
                            s=27,alpha=.8,label=f'Run {key}')
    optical.plot([-65,65],[-65,65],color='gray',lw=1)
    optical.set(xlabel='Video body rate (deg/s)',ylabel='Simulated mean body rate (deg/s)',
                title='Optical foot-edge change | next 3 frames',aspect='equal')
    if any(result.get('video_windows',{}).values()):
        optical.legend(fontsize=8)
    fig.savefig(path,dpi=165)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--local', type=Path, default=Path('analysis/local'))
    p.add_argument('--raw-dir', type=Path, help='Decode the ten original RWLOGs with CRC checks instead of reading local CSVs')
    p.add_argument('--video-windows', type=Path, help='Synchronized intervals from the external camera analysis')
    p.add_argument('--plans', type=Path, help='Causal per-half-cycle proposals from approach_energy.py (events.csv)')
    p.add_argument('--plot',type=Path,help='Save a comparison of measured and simulated motion')
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    def read(run):
        if args.raw_dir is None:
            folder = (args.local/'pc-trials/dense/older'/str(run) if run in DEVELOPMENT
                      else args.local/str(run)/'decoded')
            return Walk(folder,run)
        from simulate import decode
        files = list(args.raw_dir.glob(f'*_{run}.rwlog'))
        if len(files) != 1:
            raise ValueError(f'Expected a single *_{run}.rwlog in {args.raw_dir}')
        with tempfile.TemporaryDirectory() as tmp:
            return Walk(decode(files[0],Path(tmp)),run)
    dev = [read(run) for run in DEVELOPMENT]
    tests = [read(run) for run in EVALUATION]
    grids = (0, 15, 35, 70)
    methods = ('event_gain','short_gain','coupled')
    validation = {mode:{ms:[] for ms in grids} for mode in methods}
    fold_gain = {}
    for w in dev:
        fits = fit([other for other in dev if other is not w])
        fold_gain[w.run] = fits['short_gain'][1]
        for mode in methods:
            for ms in grids:
                validation[mode][ms].append(errors(w,fits[mode],ms,75)['speed_mae_dps'])
    scores = {mode:{ms:float(np.mean(v)) for ms,v in per_ms.items()} for mode,per_ms in validation.items()}
    chosen = {mode:min(grids,key=scores[mode].get) for mode in methods}
    selected = min(methods,key=lambda mode:scores[mode][chosen[mode]])
    fits = fit(dev)
    result = dict(development=DEVELOPMENT, held_out=EVALUATION,
                  development_mae_dps=scores, memory_ms=chosen, selected_model=selected,
                  plants={k:{'beta':b.tolist(),'motor_gain_ratio':g,
                             'feet':None if f is None else f.tolist()} for k,(b,g,f) in fits.items()},
                  training_fold_gain=fold_gain, tests={}, stop_branches={})
    for w in tests:
        result['tests'][w.run] = {mode:{h:errors(w,fits[mode],chosen[mode],h) for h in HORIZONS}
                                  for mode in methods}
        if w.run in STOP_PEAK:
            # Retrospective comparison at the same state for all alternatives. Peak+65 ms
            # selects the comparison window; it is not an online trigger.
            result['stop_branches'][w.run] = {
                mode:scenario(w,fits[mode],chosen[mode],STOP_PEAK[w.run]+65) for mode in methods}
    if args.video_windows:
        with args.video_windows.open(encoding='utf8',newline='') as f:
            rows=list(csv.DictReader(f))
        result['video_candidate_count']=len(rows)
        result['video_windows']={w.run:video_check(w,rows,fits[selected],chosen[selected])
                                 for w in tests if any(int(r['run'])==w.run for r in rows)}
    if args.plans:
        with args.plans.open(encoding='utf8',newline='') as f:
            rows=list(csv.DictReader(f))
        result['policy_branches'] = [r for w in tests for r in policy_branches(w,rows,fits[selected],chosen[selected])]
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n',encoding='utf8')
    if args.plot:
        args.plot.parent.mkdir(parents=True,exist_ok=True)
        draw(result,args.plot)
    print('development choice', selected, chosen, 'fitted/fixed torque ratio', round(fits['short_gain'][1],3))
    for w in tests:
        print(w.run, result['tests'][w.run][selected][75])


if __name__ == '__main__':
    main()
