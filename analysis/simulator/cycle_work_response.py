"""PC-only tests of one-cycle perturbations and return-phase gyro feedback.

All three continuations use the active C++ policy, the same initial condition
and the same observations up to intervention. Positive yaw is right, lateral
marker displacement is left-positive. Units are mJ, degrees and mm.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import ctypes
import csv
from dataclasses import replace
import hashlib
import itertools
import json
import math
from pathlib import Path

import numpy as np

import short_step_comparison as experiment
import support_marker_replay as support
from whole_body_energy import RockerWork
from return_contact_study import onboard_midpoint


def return_work(roll, rate, last_turn_deg, gain, mode='both'):
    """Positive gain removes work on the positive-lean return after a right turn."""
    if abs(roll) < math.radians(.25) or abs(rate) < .13 or roll*rate >= 0.:
        return 0.
    shift = max(-.4, min(.4, gain*last_turn_deg))
    work = -shift if roll > 0. else shift
    if mode == 'add':
        return max(0.,work)
    if mode == 'trim':
        return min(0.,work)
    return work


def replay(job):
    library, mu, lean, sign, bias, delay, height, min_turn, friction_offset, feedback, right_torsion, mode = job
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
    last_turn = 0.
    valid_until = -1.
    requests = []
    armed = False
    falling_armed = False

    def observe(tick, roll, rate, yaw, pitch):
        nonlocal armed, falling_armed, start, stop, previous_yaw, trigger_yaw, last_turn, valid_until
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
            if feedback:
                last_turn = 0.
                if fresh_turn and t >= delay and falling:
                    mid = falling[-1][0]
                    if .12 <= mid-crossings[-2] <= .8 and .12 <= t-mid <= .8:
                        last_turn, valid_until = turn, t+1.6
                        if start is None:
                            start, trigger_yaw = t, turn
            elif start is None and t >= delay and (min_turn == 0 or (fresh_turn and abs(turn) >= min_turn)):
                start = t
                trigger_yaw = turn
                set_bias(bias)
            elif start is not None and stop is None:
                stop = t
                set_bias(0.)
        if feedback:
            requested = return_work(roll, rate, last_turn, bias, mode) if t < valid_until else 0.
            set_bias(requested)
            requests.append(requested)
        elif start is not None and stop is None and t-start >= 1.6:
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
            if right_torsion is not None:
                model.geom_friction[0, 1] = 0.
                model.geom_friction[model.geom_bodyid == model.body('right').id, 1] = right_torsion*.001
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
    if feedback:
        n = len(trace)
        requested = np.asarray(requests[:n])
        output['feedback'] = dict(gain_mj_per_deg=bias, right_torsion_mm=right_torsion, mode=mode,
            active_s=float(np.count_nonzero(requested)*sim.SAMPLE),
            max_request_mj=float(np.max(abs(requested))),
            max_heading_deg=float(np.rad2deg(np.max(abs(trace[:,3]-trace[0,3])))),
            final_heading_deg=float(np.rad2deg(trace[-1,3]-trace[0,3])),
            max_lateral_mm=float(np.max(abs(trace[:,5]-trace[0,5]))),
            forward_thirds_mm=score['body_forward_thirds_mm'])
    for lo, hi in zip(crossings,crossings[1:]):
        if lo < 3. or hi > trace[-1,0] or (not feedback and start is not None and bias and hi > start):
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


def audit_return_current(folder, cycles, gain, usable=False):
    """Evaluate both current commands on the same recorded states and clocks."""
    from walk_run_diagnostics import clock_and_rows, relative_ms
    decoded = folder/'decoded'
    _, meta, _, epoch, _ = clock_and_rows(decoded)
    if not meta['diagnostic_build_id'].endswith(('step6-timing2','step6-footcal1','step6-course1')):
        raise ValueError('This comparison expects the a timing2, footcal1 or course1 decision history.')
    block = meta['step_energy_audit']
    offset = relative_ms(block['epoch_boot_us'],epoch)*.001
    policies = [RockerWork(block['start_sign'],lambda r: None,timing_probe=True,
                          uncapped_course=meta['diagnostic_build_id'].endswith('step6-course1')) for _ in range(2)]
    for policy in policies:
        policy.set_aligned_feet(block['initial_left_rad'],block['initial_right_rad'])
    windows = [(cur['start'],cur['end'],prev['yaw']) for prev,cur in zip(cycles,cycles[1:])
               if abs(cur['start']-prev['end']) <= .005]
    errors, changes = [], {'add': [], 'trim': []}
    unchanged = dict(recovery=0, work_clamp=0, downstream=0)
    with (decoded/'step_energy_decisions.csv').open(encoding='utf-8-sig',newline='') as stream:
        for row in csv.DictReader(stream):
            if not int(row['evaluated']):
                continue
            us = int(row['decision_us'])
            t = us*1.e-6+offset
            roll, rate, yaw, rpm, left, right = [float(row[k] or 'nan') for k in
                ('angle_rad','rate_rad_s','yaw_right_rad','encoder_rpm','left_rad','right_rad')]
            last = next((turn for lo,hi,turn in windows if lo <= t < hi),0.)
            shift = return_work(roll,rate,last,gain)
            outputs = [p.command(int(row['tick']),int(row['capture_us'])/5000.,roll,rate,yaw,rpm,(left,right),
                                 motion=None, decision_us=us, extra_work_mj=v, from_usable=usable)
                       for p,v in zip(policies,(0.,shift))]
            if int(row['valid']):
                errors.append(abs(outputs[0]-float(row['output_ma'])))
                if shift:
                    difference = abs(outputs[1]-outputs[0])
                    changes['add' if shift>0 else 'trim'].append(difference)
                    if difference < 1.e-8:
                        work, cap = float(row['work_mj']), float(row['work_cap_mj'])
                        if int(row['event']) & (8|16):
                            unchanged['recovery'] += 1
                        elif abs(np.clip((np.clip(work,-cap,cap) if usable else work)+shift,
                                         -cap,cap)-np.clip(work,-cap,cap)) < 1.e-8:
                            unchanged['work_clamp'] += 1
                        else:
                            unchanged['downstream'] += 1
    return dict(decisions=len(errors), max_baseline_error_ma=max(errors), windows=len(windows),
                unchanged_output=unchanged,
                **{k: dict(ticks=len(v), changed_1ma=sum(int(d>=1.) for d in v),
                           median_change_ma=float(np.median(v)) if v else None) for k,v in changes.items()})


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


def build(directory, direct_work=False, usable=False):
    directory.mkdir(parents=True, exist_ok=True)
    src = (experiment.ROOT/'src/walking/step_energy_policy.h').read_text(encoding='utf8')
    key = '        d.work_mj=d.target_mj-d.energy_mj+d.loss_mj+d.correction_mj;'
    if src.count(key)!=1:
        raise ValueError('Cannot identify the energy balance in the active policy')
    correction = 'cycle_bias_mj' if direct_work else 'side_*cycle_bias_mj'
    adjusted = '        d.correction_mj+='+correction+';\n'+key
    if usable:
        adjusted = key + '''
        if (cycle_bias_mj != 0.) {
            const double cap = 1000.*kWorkAngle*kMaxTorqueNm;
            const double shifted = bound(d.work_mj,-cap,cap)+cycle_bias_mj;
            d.correction_mj += shifted-d.work_mj;
            d.work_mj = shifted;
        }'''
    src = ('static double cycle_bias_mj=0.;\nextern "C" void set_cycle_bias(double v) { cycle_bias_mj=v; }\n'
           +src.replace(key, adjusted))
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
    p.add_argument('--feedback-gain',type=float,help='Compare zero and both signs of this return-only gain (mJ/deg)')
    p.add_argument('--right-torsion',type=float,help='Optional right sole torsional friction length in mm')
    p.add_argument('--return-work',choices=('both','add','trim'),default='both')
    p.add_argument('--from-usable',action='store_true',help='Apply the shift to attainable work, retaining the same output limits')
    p.add_argument('--field',type=Path,nargs='+',help='Decoded field trial folders, one per cutoff')
    p.add_argument('--audit-from',type=Path,help='Use the cycles from a field JSON to audit current on --field runs')
    p.add_argument('--until',type=float,nargs='+',help='Last usable second of each field trial')
    args=p.parse_args()
    if args.from_usable and args.feedback_gain is None:
        p.error('--from-usable requires gyro-based return feedback')
    if args.audit_from:
        if not args.field or args.feedback_gain is None:
            p.error('A current audit needs field folders and a return feedback gain.')
        cycles = json.loads(args.audit_from.read_bytes())['runs']
        rows = {f.name: audit_return_current(f,cycles[f.name],args.feedback_gain,args.from_usable) for f in args.field}
    elif args.field or args.until:
        if not args.field or not args.until or len(args.field) != len(args.until):
            p.error('Each trial needs one explicit contact-free cutoff.')
        runs = {f.name: field_cycles(f, end) for f, end in zip(args.field, args.until)}
        rows = dict(runs=runs, validation={k: validate_field(runs,k) for k in ('yaw','left_mm')},
                    preceding_turn_2deg={k: turn_persistence(v, 2.) for k,v in runs.items()})
    else:
        if abs(args.right_mu_offset) > .35:
            p.error('Both sole friction coefficients must be nonnegative.')
        feedback = args.feedback_gain is not None
        if feedback and (args.feedback_gain <= 0 or args.observe_only or args.min_turn):
            p.error('Feedback needs a positive gain and both active arms with all completed turns.')
        lib=build(args.output.parent/'cycle-work-native', direct_work=feedback, usable=args.from_usable)
        biases = (-args.feedback_gain,0.,args.feedback_gain) if feedback else ((0.,) if args.observe_only else (-.4,0.,.4))
        jobs=[(lib,mu,lean,sign,bias,args.delay,args.height,args.min_turn,args.right_mu_offset,feedback,args.right_torsion,args.return_work) for mu,lean,sign,bias in
              itertools.product((.35,.65),(-1.96,3.71),(-1,1),biases)]
        with ProcessPoolExecutor(args.workers) as pool:
            rows=list(pool.map(replay,jobs))
        if feedback:
            for row in rows:
                row['feedback']['from_usable'] = args.from_usable
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(rows,indent=2,allow_nan=False),encoding='utf8')
