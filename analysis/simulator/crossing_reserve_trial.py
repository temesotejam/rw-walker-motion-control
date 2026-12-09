"""Paired offline tests of a pre-crossing energy reserve on the five-degree walker."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import short_step_comparison as sim


def policy(source, variant):
    if variant == 'installed':
        return source
    start = source.index('        // A-B-control crossover')
    end = source.index('        d.rpm_room=', start)
    source = source[:start] + source[end:]
    if variant == 'normal':
        return source
    if variant == 'wheel':
        # During the preceding stroke there can be a positive roll-work request
        # in the same direction that unwinds excess rotor momentum. Bound the
        # extra torque by BOTH that work and the excess wheel momentum / time.
        key = '        recoverFromStandstill'
        rule = '''
        const double unwind_rpm=-side_*s.encoder_rpm-(kLimitRpm-kTaperRpm);
        if (s.tick-launch_tick_>=600u && unwind_rpm>0. && side_*s.angle_rad>=0. &&
            side_*speed>.13 && side_*speed<50.*kRad && side_*d.raw_ma>0. &&
            now_us-uint32_t(capture_)<=75000u && d.work_mj>0.) {
            const double momentum_torque=.000028*(2.*kPi/60.)*unwind_rpm/.20;
            const double work_torque=.001*std::fmin(.50,d.work_mj)/kWorkAngle;
            d.raw_ma+=side_*std::fmin(momentum_torque,work_torque)*kMaxMa/kMaxTorqueNm;
        }
'''
        return source.replace(key, rule + key)
    # The predicted kinetic energy at zero includes the remaining descent in the
    # shaped roll potential. Its centre can differ from mechanical zero.
    reserve = '''
        double crossing_shortfall_mj=0.;
        const double phase=side_*s.angle_rad;
        if (s.tick-launch_tick_>=600u && phase>=-6.*kRad && phase<0. &&
            side_*speed>.13 && now_us-uint32_t(capture_)<=75000u) {
            const double at_zero_mj=d.energy_mj-500.*kOrbitStiffness*centre*centre;
            const double goal_mj=500.*kInertia*(50.*kRad)*(50.*kRad);
            crossing_shortfall_mj=bound(goal_mj-at_zero_mj,0.,.50);
        }
'''
    key = '        const double work_direction='
    if variant == 'work':
        reserve += '        d.work_mj+=crossing_shortfall_mj;\n'
    elif variant in ('torque', 'history'):
        if variant == 'history':
            key_state = '    unsigned peaks_seen_=0;'
            source = source.replace(key_state, '''
    double previous_roll_=0., crossing_need_[2]{};
    uint32_t crossed_at_[2]{};
''' + key_state)
            reserve += '''
        if (started_ && s.tick-last_tick_<=2u && side_*previous_roll_<0. &&
            phase>=0. && side_*speed>.13) {
            crossing_need_[foot]=bound(500.*kInertia*((50.*kRad)*(50.*kRad)-speed*speed),0.,.50);
            crossed_at_[foot]=s.tick;
        }
        previous_roll_=s.angle_rad;
        crossing_shortfall_mj=crossed_at_[foot] && s.tick-crossed_at_[foot]<=300u
            ? std::fmin(crossing_shortfall_mj,crossing_need_[foot]) : 0.;
'''
        # Put the same limited work on top of NET assisting torque. A zero or
        # braking command, standstill recovery and motor limits retain priority.
        key2 = '        recoverFromStandstill'
        source = source.replace(key2, '''
        if (side_*d.raw_ma>0.) {
            d.raw_ma+=side_*crossing_shortfall_mj*.001*kMaxMa/(kWorkAngle*kMaxTorqueNm);
        }
''' + key2)
    else:
        raise ValueError(variant)
    return source.replace(key, reserve + key)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--seeds', nargs=2, type=int, required=True)
    parser.add_argument('--workers', type=int, default=5)
    parser.add_argument('--variants', nargs='+', default=['installed', 'normal', 'work', 'torque'])
    parser.add_argument('--reverse', action='store_true')
    args = parser.parse_args()
    source = (sim.ROOT/'src/walking/step_energy_policy.h').read_text(encoding='utf8')
    jobs = []
    for variant in args.variants:
        folder = args.directory/variant
        folder.mkdir(parents=True, exist_ok=True)
        (folder/'step_energy_policy.h').write_text(policy(source, variant), encoding='utf8')
        library = sim.firmware_closed_loop.build_library(folder, compare_step3=False)
        for field in (True, False):
            for terrain, case in sim.paired_cases(args.seeds, 1, field, (-1, 1) if args.reverse else (1,)):
                jobs.append((variant, library, terrain, case, sim.SIM.gait.plant.SOURCE))
    with ProcessPoolExecutor(args.workers) as pool:
        results = list(pool.map(sim.simulate, jobs, chunksize=2))
    (args.directory/'results.json').write_text(json.dumps(results, allow_nan=False), encoding='utf8')
    for variant in args.variants:
        group = [r for r in results if r['version'] == variant]
        print(variant, len(group), sum(r['walk'] for r in group), sum(r['straight'] for r in group),
              sum(r['stop'] != 'complete' for r in group), flush=True)


if __name__ == '__main__':
    main()
