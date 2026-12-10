"""PC-only counterfactual: shift the energy request for exactly one full sway.

All three continuations use the active C++ policy, the same initial condition
and the same observations up to intervention. Positive yaw is right, lateral
marker displacement is left-positive. Units are mJ, degrees and mm.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import ctypes
from dataclasses import replace
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np

import short_step_comparison as experiment
import support_marker_replay as support
from return_contact_study import onboard_midpoint


def replay(job):
    library, mu, lean, sign, bias, delay, height, min_turn, friction_offset = job
    sim = experiment.SIM
    initial = next(experiment.fore_aft_trials.walking_cases(1928039, 1, True, november_contact=True))
    machine = replace(support.replay.NOMINAL, forward_stop_deg=5., sign=sign, start_roll_deg=lean,
                      geometry_offset_deg=0., mu=mu, sole_height_difference_mm=height, rocker_transition_deg=4.,
                      voltage=initial.machine.voltage, free_pitch=True, roll_contact=True,
                      wheel_model=sim.FIELD_WHEEL_MODEL, rear_clearance_deg=.8,
                      sagittal_com_mm=10., bearing_arm_mm=3.)
    case = replace(initial, machine=machine, changes=())
    native = experiment.firmware_closed_loop.NativePolicy(library, True, case)
    set_bias = native.lib.set_cycle_bias
    set_bias.argtypes, set_bias.restype = [ctypes.c_double], None
    set_bias(0.)
    crossings = []
    crossing_yaw = {}
    falling = []
    start = stop = None
    previous_yaw = None
    trigger_yaw = None
    armed = False
    falling_armed = False

    def observe(tick, roll, rate, yaw, pitch):
        nonlocal armed, falling_armed, start, stop, previous_yaw, trigger_yaw
        native.observe_attitude(tick, roll, rate, yaw, pitch)
        t = tick*sim.SAMPLE
        if roll < -np.deg2rad(1.):
            armed = True
        if roll > np.deg2rad(1.):
            falling_armed = True
        if falling_armed and roll <= 0.:
            falling_armed = False
            falling.append((t, yaw))
        if armed and roll >= 0.:
            armed = False
            measured_yaw = yaw + t*native.yaw_drift
            turn = np.rad2deg(measured_yaw-previous_yaw) if previous_yaw is not None else None
            previous_yaw = measured_yaw
            crossings.append(t)
            crossing_yaw[t] = yaw
            fresh_turn = (turn is not None and .24 <= t-crossings[-2] <= 1.6)
            if start is None and t >= delay and (min_turn == 0 or (fresh_turn and abs(turn) >= min_turn)):
                start = t
                trigger_yaw = turn
                set_bias(bias)
            elif start is not None and stop is None:
                stop = t
                set_bias(0.)
        if start is not None and stop is None and t-start >= 1.6:
            stop = t
            set_bias(0.)

    sensors = experiment.gait.Sensors(case, experiment.gait.TRANSFER_V2)
    sensors.control = native
    sensors.observe_attitude = observe
    markers, _ = support.marker_geometry(sim.gait.plant.SOURCE)
    midpoints = []
    ids = []

    def sample(model, data, at):
        if at == 0.:
            support.replay.november_contact_hypothesis(model, data, at, sliding_friction=mu)
            if friction_offset:
                # Equal contact priority: let each sole set its sliding coefficient.
                model.geom_friction[0, 0] = 0.
                for side, value in [('left', mu-friction_offset), ('right', mu+friction_offset)]:
                    model.geom_friction[model.geom_bodyid == model.body(side).id, 0] = value
            ids.extend((model.body(s).id, p*.001) for s, p in markers.items())
        # Keep the original sole-centre sites for the independent walking score.
        point = sum(data.xpos[i] + data.xmat[i].reshape(3,3) @ p for i,p in ids)*500.
        midpoints.append([at, -point[0], -point[1]])

    try:
        raw = sim.run(machine, sim.SELECTED, 30., sim.gait.plant.SOURCE, controller=sensors, replay_constraints=sample)
    finally:
        set_bias(0.)
        native.close()
    trace = experiment.fore_aft_trials.before_sagittal_stop(raw)
    score = experiment.gait.score(trace, 30.)
    output = dict(mu=mu, lean=lean, launch=sign, bias=bias, height=height, delay=delay,
                  min_turn=min_turn, trigger_yaw=trigger_yaw, right_mu_offset=friction_offset,
                  start=start, stop=stop, walk=score['continued_small_body'],
                  forward_mm=sum(score['body_forward_thirds_mm']), duration=trace[-1,0], cycles=[])
    output['half_yaw'] = []
    for lo, hi in zip(crossings,crossings[1:]):
        if lo < 3. or hi > trace[-1,0] or (start is not None and bias and hi > start):
            continue
        middle = [(t,y) for t,y in falling if lo < t < hi]
        if len(middle) == 1:
            mid, y = middle[0]
            if .12 <= mid-lo <= .8 and .12 <= hi-mid <= .8:
                output['half_yaw'].append(dict(start=lo, end=hi, positive=float(np.rad2deg(y-crossing_yaw[lo])),
                                               negative=float(np.rad2deg(crossing_yaw[hi]-y))))
    if start is None or start >= trace[-1,0]:
        return output
    output['prefix_sha256'] = hashlib.sha256(trace[trace[:,0]<=start+1e-10].tobytes()).hexdigest()
    mid = np.asarray(midpoints)
    for index,(lo, hi) in enumerate(zip(crossings,crossings[1:])):
        if lo < start-1.6 or hi > trace[-1,0] or lo > start+3.2 or not .24 <= hi-lo <= 1.6:
            continue
        samples = trace[(trace[:,0]>lo+1e-9)&(trace[:,0]<=hi+1e-9)]
        work = 1000 * sim.SAMPLE * samples[:,15]*samples[:,2]
        tilt_positive = samples[:,1]>0.
        travel = support.displacement(mid[:,0],mid[:,1:],lo,hi,-crossing_yaw[lo])
        moving_positive = samples[:,2] > 0.
        output['cycles'].append(dict(relative=index-crossings.index(start), start=lo, end=hi,
            yaw=float(np.rad2deg(crossing_yaw[hi]-crossing_yaw[lo])),
            work_by_direction_mj=float(work[moving_positive].sum()-work[~moving_positive].sum()),
            work_difference=float(work[tilt_positive].sum()-work[~tilt_positive].sum()), **travel))
    return output


def field_cycles(folder, until):
    halves = json.loads((folder/f'walk-{folder.name}.json').read_bytes())['half_cycles']
    floor = json.loads((folder/'video/floor-summary.json').read_bytes())['145']
    observed = np.loadtxt(folder/'video/floor.csv', delimiter=',', skiprows=1)
    observed = observed[observed[:,3] < 9.]  # Same CAD hip agreement filter as the walking score.
    t = observed[:,0]
    xy = (observed[:,6:8] + observed[:,8:10]) / 2
    heading = np.deg2rad(floor['initial_heading'] + observed[:,1])
    rows = []
    for a, b in zip(halves, halves[1:]):
        lo, mid, hi = a['start_s'], a['end_s'], b['end_s']
        if (a['expected_swing'] != 'left' or b['expected_swing'] != 'right' or
                abs(mid-b['start_s']) > .005 or lo < 3. or hi > until or
                not (.12 <= mid-lo <= .8 and .12 <= hi-mid <= .8)):
            continue
        work = [h['wheel_work_estimate_mj'] for h in (a,b)]
        if any(v is None or not np.isfinite(v) for v in work):
            continue
        row = dict(start=lo, mid=mid, end=hi, yaw=-(a['yaw_left_deg']+b['yaw_left_deg']),
                   positive=-a['yaw_left_deg'], negative=-b['yaw_left_deg'],
                   work_difference=work[0]-work[1])
        if support.bracket(t, lo, hi):
            row['video'] = support.displacement(t, xy, lo, hi, np.interp(lo, t, heading))
        for score in floor['cycles']:
            if max(abs(score[k]-row[k]) for k in ('start', 'mid', 'end')) <= .02:
                row['walk'] = score['good']
                break
        rows.append(row)
    markers, soles = support.marker_geometry(experiment.SIM.gait.plant.SOURCE)
    camera_t, _, _, _, _, _, upper = support.capture(folder, markers, soles, 145, end_s=until+.1)
    windows = [dict(peak=row['start'], end=row['end']) for row in rows]
    onboard_midpoint(folder, windows, markers, soles)
    for row, window in zip(rows, windows):
        lo, mid, hi = (row[k] for k in ('start','mid','end'))
        if support.bracket(camera_t, lo, hi):
            half_turns = np.diff(np.interp([lo,mid,hi],camera_t,upper['nominal']))
            row['torso_video_right_deg'] = half_turns.tolist()
        if 'onboard_8mm' in window:
            row['left_mm'] = window['onboard_8mm']['left_mm']
    return rows


def response_pairs(rows, outcome):
    pairs = []
    for prev, cur, nxt in zip(rows, rows[1:], rows[2:]):
        if max(abs(prev['end']-cur['start']), abs(cur['end']-nxt['start'])) > .005:
            continue
        if outcome in cur and outcome in nxt:
            pairs.append((cur['work_difference']-prev['work_difference'], nxt[outcome]-cur[outcome]))
    return pairs


def validate_field(runs, outcome):
    # The full test run is excluded when fitting its slope. Baseline: last cycle persists.
    pairs = {name: response_pairs(rows, outcome) for name, rows in runs.items()}
    result = {}
    for name, test in pairs.items():
        training = [p for other, values in pairs.items() if other != name for p in values]
        if not training or not test:
            continue
        x, y = np.asarray(training).T
        if x @ x == 0:
            continue
        slope = float((x @ y)/(x @ x))
        u, v = np.asarray(test).T
        result[name] = dict(n=len(test), slope=slope, baseline_mae=float(np.mean(abs(v))),
                            work_mae=float(np.mean(abs(v-slope*u))))
    return result


def turn_persistence(rows, threshold):
    counts = {side: dict(same=0, total=0) for side in ('left','right')}
    for cur, nxt in zip(rows, rows[1:]):
        if abs(cur['end']-nxt['start']) > .005 or abs(cur['yaw']) < threshold:
            continue
        side = 'right' if cur['yaw'] > 0 else 'left'
        counts[side]['total'] += 1
        counts[side]['same'] += int(cur['yaw']*nxt['yaw'] > 0)
    return counts


def build(directory):
    directory.mkdir(parents=True, exist_ok=True)
    src = (experiment.ROOT/'src/walking/step_energy_policy.h').read_text(encoding='utf8')
    key = '        d.work_mj=d.target_mj-d.energy_mj+d.loss_mj+d.correction_mj;'
    if src.count(key)!=1:
        raise ValueError('Cannot identify the energy balance in the active policy')
    src = ('static double cycle_bias_mj=0.;\nextern "C" void set_cycle_bias(double v) { cycle_bias_mj=v; }\n'
           +src.replace(key, '        d.correction_mj+=side_*cycle_bias_mj;\n'+key))
    (directory/'step_energy_policy.h').write_text(src,encoding='utf8')
    return experiment.firmware_closed_loop.build_library(directory,compare_step3=False)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',type=Path)
    p.add_argument('--workers',type=int,default=4)
    p.add_argument('--height',type=float,default=0.)
    p.add_argument('--delay',type=float,default=10.)
    p.add_argument('--min-turn',type=float,default=0.,help='Required magnitude of preceding gyro cycle in degrees')
    p.add_argument('--right-mu-offset',type=float,default=0.,help='Add to right sliding coefficient and subtract from left')
    p.add_argument('--observe-only',action='store_true',help='Run only the unmodified energy request')
    p.add_argument('--field',type=Path,nargs='+',help='Decoded field trial folders, one per cutoff')
    p.add_argument('--until',type=float,nargs='+',help='Last usable second of each field trial')
    args=p.parse_args()
    if args.field or args.until:
        if not args.field or not args.until or len(args.field) != len(args.until):
            p.error('Each trial needs one explicit contact-free cutoff.')
        runs = {f.name: field_cycles(f, end) for f, end in zip(args.field, args.until)}
        rows = dict(runs=runs, validation={k: validate_field(runs,k) for k in ('yaw','left_mm')},
                    preceding_turn_2deg={k: turn_persistence(v, 2.) for k,v in runs.items()})
    else:
        if abs(args.right_mu_offset) > .35:
            p.error('Both sole friction coefficients must be nonnegative.')
        lib=build(args.output.parent/'cycle-work-native')
        biases = (0.,) if args.observe_only else (-.4,0.,.4)
        jobs=[(lib,mu,lean,sign,bias,args.delay,args.height,args.min_turn,args.right_mu_offset) for mu,lean,sign,bias in
              itertools.product((.35,.65),(-1.96,3.71),(-1,1),biases)]
        with ProcessPoolExecutor(args.workers) as pool:
            rows=list(pool.map(replay,jobs))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(rows,indent=2,allow_nan=False),encoding='utf8')
