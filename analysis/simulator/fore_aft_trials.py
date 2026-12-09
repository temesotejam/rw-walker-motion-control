"""PC-only fore/aft experiments on the existing CAD with configurable passive leg stops."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack
import csv
from dataclasses import replace
from functools import lru_cache, partial
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

import pitch_machine_run as sim
import robust_step_energy as gait
import whole_body_energy as event
from foot_release_phase import CAMERA_FLAGS, relative_ms


@lru_cache(maxsize=6)
def recorded_motion(decoded, *, sensor_time=False, need_feet=True):
    """Return roll, forward pitch and aligned feet on the available measurement clock."""
    def read(name):
        with (decoded / name).open(encoding='utf-8-sig', newline='') as source:
            return list(csv.DictReader(source))

    samples = read('timeseries.csv')
    frames = read('foot_angles.csv') if need_feet else ()
    metadata = decoded / 'metadata.json'
    audit = json.loads(metadata.read_bytes()).get('step_energy_audit') if sensor_time and metadata.is_file() else None
    if isinstance(audit, dict) and audit.get('epoch_boot_us') is not None:
        epoch = int(audit['epoch_boot_us'])

        def sensor_series(rows, clock, fields, flags=()):
            points = {}
            for row in rows:
                if row.get('state_id') not in ('3', '6') or not int(row.get(clock) or 0):
                    continue
                t = relative_ms(int(row[clock]), epoch) * .001
                if row['state_id'] == '6' and not -.35 <= t < 0.:
                    continue
                if all(row.get(k) == 'True' for k in flags) and all(row.get(k) for k in fields):
                    points.setdefault(t, [float(row[k]) for k in fields])
            if not points:
                raise ValueError(f'No valid {clock} samples in {decoded}')
            times = np.array(sorted(points))
            return times, np.array([points[t] for t in times]) * gait.RAD

        time, imu = sensor_series(samples, 'body_rate_sample_time_us',
                                  ('pitch_mekf_abs_deg', 'roll_mekf_abs_deg', 'physical_roll_rate_dps'))
        roll, pitch, rate = imu.T
        before = pitch[(time >= -.35) & (time < 0.)]
        pitch_zero = np.median(before) if len(before) else np.interp(0., time, pitch)
        if not need_feet:
            return time, roll, pitch_zero-pitch, rate, np.empty(0), np.empty((0,2))
        ft, feet = sensor_series(frames, 'frame_us', ('left_deg', 'right_deg'), CAMERA_FLAGS)
        zeros = [audit.get('initial_left_rad'), audit.get('initial_right_rad')]
        zeros = [v if v is not None else np.interp(0., ft, leg) for v, leg in zip(zeros, feet.T)]
        return time, roll, pitch_zero-pitch, rate, ft, feet-zeros

    body = [row for row in samples
            if row['state_id'] == '3' and row['t_test_ms'] and row['roll_mekf_abs_deg']
            and row['roller_applied_current_mA'] != '']
    if not body:
        raise ValueError(f'No measurement-phase IMU rows in {decoded}')
    fields = ('t_test_ms', 'pitch_mekf_abs_deg', 'roll_mekf_abs_deg', 'physical_roll_rate_dps')
    matrix = np.array([[float(row[name]) for name in fields] for row in body])
    time, idx = np.unique(matrix[:, 0]*.001, return_index=True)
    # CAD +pitch is forward. The IMU sagittal channel increases backward on the walker.
    roll, pitch, rate = matrix[idx, 1:].T * gait.RAD
    if not need_feet:
        return time, roll, pitch[0]-pitch, rate, np.empty(0), np.empty((0,2))
    flags = ('timestamp_valid', 'zero_ready', 'left_valid', 'right_valid',
             'left_control_range_ok', 'right_control_range_ok')
    feet = np.array([[float(row[k]) for k in ('measurement_time_us', 'left_deg', 'right_deg')]
                     for row in frames
                     if row['state_id'] == '3' and all(row[k] == 'True' for k in flags)])
    if not len(feet):
        raise ValueError(f'No valid paired foot angles in {decoded}')
    foot_time, fi = np.unique(feet[:, 0]*1.e-6, return_index=True)
    return time, roll, pitch[0]-pitch, rate, foot_time, (feet[fi, 1:]-feet[fi[0], 1:])*gait.RAD


def set_stance_speed(model, data, pads, foot_bodies, hinges, fore_speed):
    """Set hip speed and solve the other initial rates for a stationary sole point."""
    slides = [model.joint(k).dofadr[0] for k in ('lateral', 'sagittal', 'vertical')]
    mj.mj_forward(model, data)
    lowest = pads[np.argmin(data.geom_xpos[pads, 2]-model.geom_size[pads, 0])]
    data.qpos[slides[2]] -= data.geom_xpos[lowest, 2]-model.geom_size[lowest, 0]
    mj.mj_forward(model, data)
    point = data.geom_xpos[lowest].copy()
    point[2] -= model.geom_size[lowest, 0]
    side = foot_bodies.index(model.geom_bodyid[lowest])
    jac = np.zeros((3, model.nv))
    mj.mj_jac(model, data, jac, None, point, foot_bodies[side])
    data.qvel[slides[1]] = -.001*fore_speed
    unknown = [slides[0], slides[2], hinges[side]]
    data.qvel[unknown] = 0.
    data.qvel[unknown] = np.linalg.solve(jac[:, unknown], -jac@data.qvel)
    mj.mj_forward(model, data)
    mj.mj_subtreeVel(model, data)
    com_speed = -1000.*data.subtree_linvel[model.body('hip').id, 1]
    return side, float(com_speed), float(1000.*np.linalg.norm(jac@data.qvel))


@lru_cache(maxsize=1)
def geometry(cad):
    return sim.gait.plant.read_cad(cad)[:2]


def fork(job):
    decoded, at, fore_speed, rear_com, arm, clearance, cad = job
    time, roll, pitch, rate, ft, feet = recorded_motion(decoded)
    if at < max(time[0]+.012, ft[0]+.025) or at+.350 > time[-1] or at+.025 > ft[-1]:
        raise ValueError(f'Missing recorded motion at {at:.3f} s in {decoded}')
    machine = gait.trials.NOMINAL
    model = sim.gait.plant.build(*geometry(cad), machine.dt, 11, machine.mu, machine.pitch_deg,
                                 .00015, 1., 120., True, machine.left_loss, machine.right_loss,
                                 machine.right_heel_relief_mm, free_pitch=True, sagittal_com_mm=rear_com,
                                 rear_clearance_deg=clearance)
    data = mj.MjData(model)
    roll_joint, pitch_joint = [model.joint(s).dofadr[0] for s in ('roll', 'body_pitch')]
    hinges = [model.joint(s+'_foot').dofadr[0] for s in sim.gait.FEET]
    bodies = [model.body(s).id for s in sim.gait.FEET]
    pads = np.flatnonzero(np.isin(model.geom_bodyid, bodies))
    rel_pitch = np.interp(at, time, pitch)
    roll_offset = machine.geometry_offset_deg*gait.RAD
    data.qpos[roll_joint] = np.interp(at, time, roll)+roll_offset
    data.qpos[pitch_joint] = rel_pitch
    data.qvel[roll_joint] = np.interp(at, time, rate)
    data.qvel[pitch_joint] = np.diff(np.interp([at-.012, at+.012], time, pitch))[0]/.024
    for j, hinge in enumerate(hinges):
        data.qpos[hinge] = np.interp(at, ft, feet[:, j])
        data.qvel[hinge] = np.diff(np.interp([at-.025, at+.025], ft, feet[:, j]))[0]/.050
    side, com_speed, slip = set_stance_speed(model, data, pads, bodies, hinges, fore_speed)
    loads = [.5*sim.gait.WEIGHT]*2
    geom_side = {idx: bodies.index(model.geom_bodyid[idx]) for idx in pads}
    force = np.zeros(6)
    angles = []
    for tick in range(70):
        t = at+tick*sim.SAMPLE
        # Identical, externally imposed lateral motion for all velocities of this pose.
        target = np.interp(t, time, roll)+roll_offset
        data.qfrc_applied[roll_joint] = 60.*(target-data.qpos[roll_joint]) + .17*(
            np.interp(t, time, rate)-data.qvel[roll_joint])
        base = (machine.left_loss, sim.right_joint_resistance(data.qpos[hinges[1]],
                                                              machine.right_resistance_width_deg))
        for j, hinge in enumerate(hinges):
            model.dof_frictionloss[hinge] = base[j]+.001*arm*loads[j]
        mj.mj_step(model, data, nstep=round(sim.SAMPLE/machine.dt))
        loads = [0., 0.]
        for i in range(data.ncon):
            contact = data.contact[i]
            pad = contact.geom2 if contact.geom1 == 0 else contact.geom1
            if pad in geom_side:
                mj.mj_contactForce(model, data, i, force)
                loads[geom_side[pad]] += force[0]
        angles.append(float(data.qpos[pitch_joint]/gait.RAD))
        if abs(angles[-1]) >= 30.:
            break
    return dict(run=decoded.parent.name, time_s=at, rear_com_mm=rear_com, arm_mm=arm,
                rear_clearance_deg=clearance, hip_speed_mm_s=fore_speed, com_speed_mm_s=com_speed,
                initial_contact_speed_mm_s=slip, stance=sim.gait.FEET[side], initial_deg=rel_pitch/gait.RAD,
                final_deg=angles[-1], backward_20=min(angles)<=-20., forward_20=max(angles)>=20.)


def walking_cases(seed, count, changing, *, november_contact=False, unrestricted_return=False):
    rng = np.random.default_rng(seed+3)
    com = 10.*((rng.permutation(count)+rng.random(count))/count)
    arm = 1.5+7.5*((rng.permutation(count)+rng.random(count))/count)
    rng = np.random.default_rng(seed+83)
    rear = .25+1.25*(rng.permutation(count)+rng.random(count))/count
    for i, case in enumerate(gait.cases(seed, count, switch=changing)):
        machine = replace(case.machine, free_pitch=True, roll_contact=True, wheel_model=sim.FIELD_WHEEL_MODEL,
                          voltage=case.machine.voltage+.53, sagittal_com_mm=com[i], bearing_arm_mm=arm[i],
                          rear_clearance_deg=rear[i], camera_phase_ticks=i%5,
                          contact_height_band_m=(.00075, .0015, .003)[i%3] if changing else .0015)
        changes = case.changes
        if changing:
            changes = tuple(replace(c, friction=.2+2.*(c.friction-.2), drive_scale=1.+2.*(c.drive_scale-1.),
                                    restoring_scale=1.+2.*(c.restoring_scale-1.)) for c in changes)
        if november_contact:
            # Carry identical relative perturbations into the comparison centred on mu=.15.
            machine = replace(machine, mu=.75*machine.mu)
            changes = tuple(replace(c, friction=.75*c.friction) for c in changes)
        if unrestricted_return:
            machine = replace(machine, rear_clearance_deg=None)
        yield replace(case, machine=machine, changes=changes)


def before_sagittal_stop(trace):
    angle = np.rad2deg(trace[:, 18]-trace[0, 18])
    outward = np.sign(angle)*np.rad2deg(trace[:, 19])
    approaching = (abs(angle)>=6.) & (outward>=20.) & (20.-abs(angle)<=.350*outward)
    for a, b in sim.gait.true_runs(approaching):
        qualified = ((trace[a:b, 0]-trace[a, 0] >= .040) & (abs(angle[a:b])-abs(angle[a]) >= 1.))
        hits = np.flatnonzero(qualified)
        if len(hits):
            return trace[:a+hits[0]+1]
    return trace


class TimeRamp(gait.Sensors):
    def command(self, machine, tick, *data):
        limit = min(800., 300.+125.*tick*sim.SAMPLE)
        return max(-limit, min(limit, super().command(machine, tick, *data)))


class Unpowered:
    def command(self, *_args):
        return 0.


def walk(job, *, november_contact=False, native_library=None):
    case, method, cad, save = job
    native = None
    if native_library is not None and method in ('firmware_event','deployed'):
        from firmware_closed_loop import NativePolicy
        native = NativePolicy(native_library,method=='firmware_event',case)
        control = gait.Sensors(case,gait.TRANSFER_V2)
        control.control = native
        control.observe_attitude = native.observe_attitude
    elif method in ('firmware_event', 'event'):
        control = event.OnboardSensors(case, event.FIRMWARE if method=='firmware_event' else event.Settings())
    elif method == 'idle':
        control = Unpowered()
    else:
        adapter = TimeRamp if method == 'time_ramp' else gait.Sensors
        control = adapter(case, gait.TRANSFER_V2)
    configure = None
    if november_contact:
        # Imported here because contact replay also uses recorded_motion from this module.
        from contact_replay import november_contact_hypothesis
        configure = partial(november_contact_hypothesis, sliding_friction=case.changes[0].friction)
    try:
        raw = sim.run(case.machine, sim.SELECTED, 30., cad, controller=control, changes=case.changes,
                      replay_constraints=configure)
    finally:
        if native is not None:
            native.close()
    trace = before_sagittal_stop(raw)
    if save:
        np.savez_compressed(save, trace=trace, columns=np.array(sim.FREE_PITCH_COLUMNS))
    result = gait.score(trace, 30.)
    pitch_excursion = (trace[:, 18]-trace[0, 18])/gait.RAD
    if result['complete']:
        stop = 'complete'
    elif len(trace) < len(raw) or abs(trace[-1,18]) >= 30.*gait.RAD:
        stop = 'backward_approach' if pitch_excursion[-1]<0. else 'forward_approach'
    else:
        stop = 'lateral_stop'
    return dict(case=case.name, method=method, duration_s=float(trace[-1, 0]),
                stop=stop, initial_direction=case.machine.sign, rear_clearance_deg=case.machine.rear_clearance_deg,
                forward_stop_deg=case.machine.forward_stop_deg,
                rocker_transition_deg=case.machine.rocker_transition_deg,
                november_contact=november_contact, native_firmware=native is not None,
                sliding_friction=[change.friction for change in case.changes],
                final_lateral_left_mm=float(trace[-1,5]), final_heading_right_deg=float(trace[-1,3]/gait.RAD),
                pitch_extrema_deg=[float(pitch_excursion.min()), float(pitch_excursion.max())],
                small_and_aligned=bool(result['continued_small_initial'] and result['yaw_deg']<=15.
                                       and result['lateral_mm']<=max(15., .20*result['forward_mm'])),
                first_current_ma=next((float(v) for v in trace[:, 13] if abs(v)>1.), 0.), **result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cad', type=Path, default=sim.gait.plant.SOURCE)
    parser.add_argument('--workers', type=int, default=3)
    parser.add_argument('--output', type=Path, required=True)
    commands = parser.add_subparsers(dest='experiment', required=True)
    forks = commands.add_parser('forks', help='change velocity at an observed pose')
    forks.add_argument('decoded', type=Path, help='RWLOG directory after convert_rwlog_to_csv')
    forks.add_argument('--at', nargs='+', required=True, type=float, help='seconds since measurement start')
    forks.add_argument('--speeds', nargs='+', type=float, default=[-40., 0., 8., 20., 40., 80., 160., 320.])
    forks.add_argument('--rear-clearance-deg', type=float)
    walking = commands.add_parser('walk', help='paired, closed-loop 30 s trials from rest')
    walking.add_argument('--seed', required=True, type=int)
    walking.add_argument('--count', type=int, default=24)
    walking.add_argument('--changing', action='store_true')
    walking.add_argument('--november-contact', action='store_true', help='use the contact model checked on November floor tracks')
    walking.add_argument('--unrestricted-return', action='store_true', help='also free the backward leg return at the bearing housing')
    walking.add_argument('--forward-stop-deg', type=float, help='install a mechanical forward stop on both model legs')
    walking.add_argument('--rocker-transition-deg', type=float, help='use the single-sole restoring slope beyond this body angle')
    walking.add_argument('--native', action='store_true', help='host-compile the C++ policy and feed its integer mA back into the plant')
    walking.add_argument('--methods', nargs='+', choices=['firmware_event', 'event', 'deployed', 'time_ramp', 'idle'],
                         default=None)
    walking.add_argument('--save-case', help='save the event trace for this case next to the result')
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.experiment == 'forks':
        jobs = [(args.decoded, t, v, com, arm, args.rear_clearance_deg, args.cad)
                for t in args.at for com, arm in ((5., 3.), (7., 2.), (9., 6.)) for v in args.speeds]
        worker = fork
    else:
        if args.methods is None:
            args.methods = ['firmware_event','deployed','idle'] if args.native else ['event','deployed','time_ramp']
        if args.native and not set(args.methods)<= {'firmware_event','deployed','idle'}:
            parser.error('--native accepts the firmware_event, deployed and idle methods')
        save_method = next((m for m in args.methods if m in ('firmware_event', 'event')), None)
        cases = walking_cases(args.seed, args.count, args.changing, november_contact=args.november_contact,
                              unrestricted_return=args.unrestricted_return)
        overrides = {}
        if args.forward_stop_deg is not None:
            if not np.isfinite(args.forward_stop_deg) or args.forward_stop_deg <= 0.:
                parser.error('--forward-stop-deg must be a positive finite angle')
            overrides['forward_stop_deg'] = args.forward_stop_deg
        if args.rocker_transition_deg is not None:
            if not 0. < args.rocker_transition_deg <= np.degrees(sim.ARC_END_RAD):
                parser.error('--rocker-transition-deg must lie in the positive sole arc')
            overrides['rocker_transition_deg'] = args.rocker_transition_deg
        if overrides:
            cases = [replace(c, machine=replace(c.machine, **overrides)) for c in cases]
        jobs = [(c, m, args.cad, args.output.with_suffix('.npz') if m==save_method and c.name==args.save_case else None)
                for c in cases for m in args.methods]
        worker = partial(walk, november_contact=args.november_contact)
    with ExitStack() as resources:
        if args.experiment=='walk' and args.native:
            from firmware_closed_loop import build_library
            temporary = resources.enter_context(TemporaryDirectory())
            worker = partial(worker, native_library=build_library(temporary,compare_step3='deployed' in args.methods))
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            records = list(pool.map(worker, jobs))
    args.output.write_text(json.dumps(records, indent=2, allow_nan=False), encoding='utf-8')
    if args.experiment == 'forks':
        print('hip mm/s, conditions, backward >20 deg, forward >20 deg')
        for speed in args.speeds:
            rows = [r for r in records if r['hip_speed_mm_s'] == speed]
            print(speed, len(rows), sum(r['backward_20'] for r in rows), sum(r['forward_20'] for r in rows))
    else:
        print('policy, conditions, upright, small steps along initial heading, small steps allowing turns')
        for method in args.methods:
            rows = [r for r in records if r['method'] == method]
            print(method, len(rows), *(sum(r[k] for r in rows) for k in
                                      ('complete', 'continued_small_initial', 'continued_small_body')))
