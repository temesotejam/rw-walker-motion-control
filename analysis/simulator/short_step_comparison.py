"""Compare the installed December 9 controller with the working tree on paired 5-degree plants."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import partial
import json
from pathlib import Path
import subprocess
import tempfile

import numpy as np

import contact_replay
import fore_aft_trials
import firmware_closed_loop
import robust_step_energy as gait


ROOT = Path(__file__).resolve().parents[2]
INSTALLED = 'f53e9f8197d4208d15007b93ee5440a755ba4c71'
SIM = fore_aft_trials.sim


def paired_cases(seed, count, field, signs):
    # Independent samples in each contact family. Both controllers receive exactly the same disturbance.
    families = ('patch2', 'patch6') if field else ('coupled', 'free')
    for terrain, terrain_seed in zip(families, seed):
        for case in fore_aft_trials.walking_cases(terrain_seed, count, True, november_contact=terrain != 'free',
                                                  unrestricted_return=terrain == 'free'):
            machine = case.machine
            if field:
                # Centre this suite on the older 10-degree replay; the later 5-degree trial was held out.
                machine = replace(machine, sagittal_com_mm=8. + .30 * (machine.sagittal_com_mm - 5.),
                                  bearing_arm_mm=4. + .46 * (machine.bearing_arm_mm - 5.25))
            for knee in (2., 4., 6.):
                for lean in (-1.96, 3.71):
                    for sign in signs:
                        trial = replace(machine, start_roll_deg=lean, rocker_transition_deg=knee,
                                        forward_stop_deg=5., sign=sign)
                        yield terrain, replace(case, machine=trial)


def simulate(job, steering_probe=False):
    version, library, terrain, case, cad = job
    native = firmware_closed_loop.NativePolicy(library, True, case)
    sensors = gait.Sensors(case, gait.TRANSFER_V2)
    sensors.control = native
    sensors.observe_attitude = native.observe_attitude
    setup = None
    if terrain == 'coupled':
        setup = partial(contact_replay.november_contact_hypothesis, sliding_friction=case.changes[0].friction)
    elif terrain.startswith('patch'):
        def setup(model, _data, at):
            if at == 0.:
                contact_replay.configure_contact(model, ('right',), float(terrain[5:]))
    try:
        raw = SIM.run(case.machine, SIM.SELECTED, 30., cad, controller=sensors,
                      changes=case.changes, replay_constraints=setup)
    finally:
        native.close()
    trace = fore_aft_trials.before_sagittal_stop(raw)
    score = gait.score(trace, 30.)
    if score['complete']:
        stop = 'complete'
    elif len(trace) == len(raw) and abs(trace[-1, 18]) < 30.*SIM.gait.RAD:
        stop = 'lateral'
    else:
        stop = 'backward' if trace[-1, 18] < trace[0, 18] else 'forward'
    pairs = [min(s['small_body_pairs'][i] for s in score['support'].values()) for i in range(3)]
    straight = (score['continued_small_initial'] and score['yaw_deg'] <= 15. and
                score['lateral_mm'] <= max(15., .2 * score['forward_mm']))
    probe = {}
    if steering_probe:
        # Ground-referenced yaw is evaluation only. Average over the preceding
        # second to reduce the roll-synchronous yaw ripple. Never fill a stopped run.
        probe['course_deg'] = {
            str(t): float(np.rad2deg(np.mean(trace[(trace[:, 0] > t-1.) & (trace[:, 0] <= t), 3])))
            for t in (8, 10, 13, 15, 20, 30) if trace[-1, 0] >= t-1e-6
        }
    return dict(version=version, terrain=terrain, case=case.name, knee_deg=case.machine.rocker_transition_deg,
                lean_deg=case.machine.start_roll_deg, sign=case.machine.sign, stop=stop,
                duration_s=float(trace[-1, 0]), walk=bool(score['continued_small_body']), straight=bool(straight),
                pairs=pairs, travel_mm=float(sum(score['body_forward_thirds_mm'])), max_yaw_deg=score['yaw_deg'],
                body_forward_thirds_mm=score['body_forward_thirds_mm'],
                longest_support_gap_s=max(s['gap_s'] for s in score['support'].values()),
                placement_median_mm_80ms=score['support']['80']['width_mm'], **probe)


def course_work_header(source):
    """PC alternative: apply the linear part of the peak energy shift on the receiving side."""
    orbit = '        const double angle=s.angle_rad-centre, speed=s.rate_rad_s;'
    torque = '        const double work_direction='
    if source.count(orbit) != 1 or source.count(torque) != 1:
        raise ValueError('Cannot identify the energy controller in this firmware revision')
    return source.replace(orbit, '''        const double unsteered_centre=-3.*kRad*ramp;
        const double course_shift=centre-unsteered_centre;
        const double angle=s.angle_rad-unsteered_centre, speed=s.rate_rad_s;''').replace(torque, '''        // Linear term in 0.5*K*(amplitude + side*course_shift)^2, in mJ.
        if (side_*s.angle_rad>0. && side_*speed>0.) {
            d.work_mj+=1000.*kOrbitStiffness*amplitude*course_shift*side_;
        }
'''+torque)


def foot_catch_header(source):
    """PC experiment on top of course work. Final current and wheel speed limits still apply."""
    source = course_work_header(source)
    limited_work = 'work_direction*bound(.001*d.work_mj/kWorkAngle,-kMaxTorqueNm,kMaxTorqueNm)'
    recovery = '        recoverFromStandstill(s,kinetic,d);'
    if source.count(limited_work) != 1 or source.count(recovery) != 1:
        raise ValueError('Cannot identify the work and current stages in this firmware revision')
    source = source.replace(limited_work, '''work_direction*((ramp==1. && speed*s.angle_rad<0. && d.work_mj>0.)
                             ? .001*d.work_mj/kWorkAngle
                             : bound(.001*d.work_mj/kWorkAngle,-kMaxTorqueNm,kMaxTorqueNm))''')
    return source.replace(recovery, '''        if (ramp==1. && side_*s.angle_rad>0. && side_*speed>0. &&
            now_us-uint32_t(capture_)<=75000u) {
            // Reduce outgoing assistance as the observed swing reaches its target.
            const double remaining=bound((kFootGoal-excursion_mm_)/kFootGoal,-1.,1.);
            d.raw_ma=side_*std::fmin(side_*d.raw_ma,kMaxMa*remaining);
        }
''' + recovery)


def kinetic_return_header(source):
    """Give more of the requested work at the start of a low-energy return."""
    source = course_work_header(source)
    torque = '        const double torque=gravitySlope(s.angle_rad)'
    limited_work = 'work_direction*bound(.001*d.work_mj/kWorkAngle,-kMaxTorqueNm,kMaxTorqueNm)'
    if source.count(torque) != 1 or source.count(limited_work) != 1:
        raise ValueError('Cannot identify the work feedback in this firmware revision')
    feedback = '''        const double desired_nm=.001*d.work_mj/kWorkAngle;
        const double bounded_nm=bound(desired_nm,-kMaxTorqueNm,kMaxTorqueNm);
        double work_nm=bounded_nm;
        if (ramp==1. && speed*s.angle_rad<0. && desired_nm>bounded_nm) {
            constexpr double return_rate=55.*kRad;
            constexpr double return_energy_mj=500.*kInertia*return_rate*return_rate;
            const double weight=bound(1.-kinetic/return_energy_mj,0.,1.);
            work_nm+=weight*(desired_nm-bounded_nm);
        }
'''
    return source.replace(torque, feedback + torque).replace(limited_work, 'work_direction*work_nm')


def build(directory, version):
    directory.mkdir()
    experiment = {'course_work': course_work_header, 'foot_catch': foot_catch_header,
                  'kinetic_return': kinetic_return_header}.get(version)
    if version == 'installed':
        for filename in ('step_energy_policy.h', 'whole_body_motion.h'):
            source = subprocess.check_output(['git', '-c', f'safe.directory={ROOT.as_posix()}', '-C', str(ROOT),
                                              'show', f'{INSTALLED}:src/walking/{filename}'])
            (directory / filename).write_bytes(source)
    elif experiment:
        name = 'step_energy_policy.h'
        source = (ROOT / 'src' / 'walking' / name).read_text(encoding='utf8')
        (directory / name).write_text(experiment(source), encoding='utf8')
    return firmware_closed_loop.build_library(directory, compare_step3=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='JSON with every paired result and the aggregate counts')
    parser.add_argument('--seeds', type=int, nargs=2, default=(1243187, 1243367))
    parser.add_argument('--count', type=int, default=3, help='independent machines per contact family')
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--reverse', action='store_true', help='test the opposite launch sign as well')
    parser.add_argument('--cad', type=Path, default=SIM.gait.plant.SOURCE)
    comparison = parser.add_mutually_exclusive_group()
    comparison.add_argument('--course-work', action='store_true',
                        help='compare current firmware against steering by receiving-side swing work on PC')
    comparison.add_argument('--foot-catch', action='store_true',
                        help='compare course work with added return work and swing-dependent braking on PC')
    comparison.add_argument('--kinetic-return', action='store_true',
                        help='compare course work with low-energy return assistance on PC')
    args = parser.parse_args()
    if args.count < 1 or args.workers < 1:
        parser.error('count and workers must be positive')
    signs = (1, -1) if args.reverse else (1,)
    versions = ('installed', 'candidate')
    if args.course_work:
        versions = ('current', 'course_work')
    elif args.foot_catch:
        versions = ('course_work', 'foot_catch')
    elif args.kinetic_return:
        versions = ('course_work', 'kinetic_return')
    with tempfile.TemporaryDirectory() as tmpdir:
        libs = {name: build(Path(tmpdir) / name, name) for name in versions}
        jobs = [(v, lib, terrain, case, args.cad) for field in (True, False)
                for terrain, case in paired_cases(args.seeds, args.count, field, signs) for v, lib in libs.items()]
        with ProcessPoolExecutor(args.workers) as pool:
            rows = list(pool.map(simulate, jobs))
    groups = {}
    for group, terrains in (('field', ('patch2', 'patch6')), ('wide', ('coupled', 'free'))):
        groups[group] = {}
        for version in libs:
            subset = [r for r in rows if r['version'] == version and r['terrain'] in terrains]
            groups[group][version] = dict(n=len(subset), walking=sum(r['walk'] for r in subset),
                    straight=sum(r['straight'] for r in subset), stop=dict(Counter(r['stop'] for r in subset)),
                    median_pairs=float(np.median([sum(r['pairs']) for r in subset])),
                    median_travel_mm=round(float(np.median([r['travel_mm'] for r in subset])), 1))
    reference = dict(baseline='working_tree') if args.course_work else dict(installed_commit=INSTALLED)
    if args.foot_catch or args.kinetic_return:
        reference = dict(baseline='course_work')
    args.output.write_text(json.dumps(dict(**reference, seeds=args.seeds, count=args.count,
                              result=groups, trials=rows), indent=2, allow_nan=False), encoding='utf8')
    print(json.dumps(groups, indent=2))


if __name__ == '__main__':
    main()
