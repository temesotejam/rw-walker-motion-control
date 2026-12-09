"""Paired offline tests of a pre-crossing energy reserve on the five-degree walker."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import json
from pathlib import Path

import short_step_comparison as sim


def policy(source, variant):
    if variant == 'installed':
        return source
    if variant == 'release-window':
        # During outward roll, use the current swing rather than waiting for its
        # peak to close. Keep the same work gain and limits as the preceding swing.
        source = policy(source, 'release-centre')
        anchor = '        d.correction_mj=ramp*bound(transfer+.5*roll_gap,-.8,1.5);'
        if source.count(anchor) != 1:
            raise ValueError('Cannot locate the per-swing work correction')
        return source.replace(anchor, '''
        const bool observing_release=unload_side_==side_ && frame_count_>=3 &&
            now_us-uint32_t(capture_)<=75000u && side_*speed>.13 && side_*s.angle_rad>2.*kRad;
        const double current_lead=kSoleArmMm*std::fmax(0.,span_max_);
        const double remaining=kFootGoal-current_lead;
        const double live_work=std::copysign(.15*std::fmax(0.,std::abs(remaining)-.6),remaining);
        const double foot_work=observing_release ? bound(live_work,-.5,.5) : transfer;
        d.correction_mj=ramp*bound(foot_work+.5*roll_gap,-.8,1.5);''')
    if variant in ('mean-lean','momentum-centre'):
        source=policy(source,'release-centre')
        source=source.replace('    unsigned peaks_seen_=0;', '    double learned_centre_=0.;\n    unsigned peaks_seen_=0;')
        correction='''
        if (started_ && s.tick-launch_tick_>=600u && s.tick-last_tick_<=2u && !return_side_) {
            const double gain=.25*(s.tick-last_tick_)*kDt/(2.*kHalfCyclePeriod);
            learned_centre_=bound(learned_centre_+gain*(bias-s.angle_rad),-4.*kRad,4.*kRad);
        }
        const double centre=ramp*learned_centre_;
'''
        if variant=='momentum-centre':
            # Rotor angular momentum / half-period is the torque needed to
            # restore wheel authority. Divide by roll stiffness for the equivalent
            # centre displacement. A nonzero physical equilibrium is permitted.
            correction=correction.replace('bias-s.angle_rad',
                'bias-.000028*(2.*kPi/60.)*s.encoder_rpm/(kHalfCyclePeriod*kOrbitStiffness)')
        return source.replace('        const double centre=ramp*(-3.*kRad+bias);',correction)
    if variant in ('learn-centre','learn-release','symmetric-release'):
        source=policy(source,'fixed-centre')
        source=source.replace('    unsigned peaks_seen_=0;', '''
    double learned_centre_=0.;
    unsigned observed_sides_=0;
    unsigned peaks_seen_=0;''')
        centre=('ramp*learned_centre_' if variant=='symmetric-release'
                else 'ramp*(-3.*kRad+learned_centre_)')
        source=source.replace('const double centre=-3.*kRad*ramp;',f'const double centre={centre};')
        mark='            if (side_*angle>2.*kRad) {'
        update='''
            if (reversed && departed_ && !return_side_ && s.tick-launch_tick_>=600u) {
                observed_sides_|=1u<<foot;
                if (observed_sides_==3u) {
                    if (s.tick-peak_tick_[1-foot]<=300u) {
                        const double midpoint=.5*(last_peak_[0]-last_peak_[1]);
                        learned_centre_=bound(learned_centre_-.25*midpoint,-4.*kRad,4.*kRad);
                    }
                    observed_sides_=0;
                }
            } else observed_sides_=0;
'''
        if variant in ('learn-release','symmetric-release'):
            # A full alternating pair updates once, using only earlier exposed frames.
            update=update.replace('learned_centre_-.25*midpoint','learned_centre_+.25*(desired-midpoint)')
            pivot='                        learned_centre_=bound('
            update=update.replace(pivot,'''
                        const double gap=span_mm_[1]-span_mm_[0];
                        const bool fresh=span_us_[0]>=0 && span_us_[1]>=0 &&
                            now_us-uint32_t(span_us_[0])<=1500000 && now_us-uint32_t(span_us_[1])<=1500000 &&
                            now_us-uint32_t(capture_)<=75000;
                        const double mismatch=std::copysign(std::fmax(0.,std::abs(gap)-1.2),gap);
                        const double desired=fresh ? bound(.001*.15*mismatch/(2.*kOrbitStiffness*8.*kRad),
                                                           -3.*kRad,3.*kRad) : 0.;
'''+pivot)
        return source.replace(mark,update+mark)
    if variant in ('fixed-centre', 'release-centre', 'mirror-centre'):
        source = policy(source,'lead-and-roll')
        begin = source.index('        const double course=')
        end = source.index('        const double angle=',begin)
        if variant=='fixed-centre':
            centre='        const double centre=-3.*kRad*ramp;\n'
        else:
            # For U=k*(angle-centre)^2/2, shifting the centre by c changes the
            # energy difference at +/-A by 2*k*A*c (magnitudes, in joules).
            centre='''
        const double gap=span_mm_[1]-span_mm_[0];
        const double trusted_gap=std::copysign(std::fmax(0.,std::abs(gap)-1.2),gap);
        const bool paired=span_us_[0]>=0 && span_us_[1]>=0 &&
            now_us-uint32_t(span_us_[0])<=1500000 && now_us-uint32_t(span_us_[1])<=1500000 &&
            now_us-uint32_t(capture_)<=75000;
        const double bias=paired ? bound(.001*.15*trusted_gap/(2.*kOrbitStiffness*8.*kRad),
                                          -3.*kRad,3.*kRad) : 0.;
        const double centre=ramp*(-3.*kRad+bias);
'''
            if variant=='mirror-centre':
                centre=centre.replace('kRad+bias','kRad-bias')
        return source[:begin]+centre+source[end:]
    if variant in ('paired-work','paired-feedback','single-lead','lead-and-roll'):
        one_foot_term = variant in ('single-lead','lead-and-roll')
        # Positive lead is swing foot minus opposite foot in the same exposure.
        # Keep the timing probe identical in this comparison.
        source = source.replace('kSoleArmMm*(span_max_-span_min_)',
                                'kSoleArmMm*std::fmax(0.,span_max_)')
        source = source.replace('const double value=feet_[side>0 ? 0 : 1];',
                                'const double value=side*(feet_[0]-feet_[1]);')
        begin = source.index('        const double deficit=recent_spans')
        end = source.index('        // Shape the roll potential',begin)
        amplitude = '        const double amplitude=(4.+8.*ramp)*kRad;\n'
        if one_foot_term:
            rule = '''
        const double lead_error=kFootGoal-span_mm_[foot];
        const double trusted_error=std::copysign(std::fmax(0.,std::abs(lead_error)-.6),lead_error);
        const double transfer=recent_spans && now_us-uint32_t(capture_)<=75000u
            ? bound(.15*trusted_error,-.5,.5) : 0.;
'''
        else:
            rule = '''
        const double lead_gap=std::abs(span_mm_[0]-span_mm_[1]);
        // Each lead can differ by 0.6 mm in the fixed-sole session. Allow twice
        // this when comparing two separate swings. Units are mJ per mm.
        const double share=recent_spans && now_us-uint32_t(capture_)<=75000u
            ? bound(.15*(lead_gap-1.2),0.,.5) : 0.;
        const double transfer=foot==stronger ? -share : share;
'''
        source = source[:begin] + rule + amplitude + source[end:]
        source = source.replace('(75.-(foot==stronger ? 22.*deficit : 0.))*kRad', '75.*kRad')
        if one_foot_term:
            source = source.replace('d.correction_mj=foot_work_[foot];','d.correction_mj=ramp*transfer;')
        else:
            source = source.replace('500.*kOrbitStiffness*amplitude*amplitude;',
                                    '500.*kOrbitStiffness*amplitude*amplitude+ramp*transfer;')
            source = source.replace('kinetic-500.*kInertia*crossing_speed*crossing_speed;',
                                    'kinetic-500.*kInertia*crossing_speed*crossing_speed-std::fmin(0.,transfer);')
        if variant == 'paired-feedback':
            source = source.replace('kSoleArmMm*(feet_[foot]-foot_min_)',
                                    'kSoleArmMm*(feet_[foot]-feet_[1-foot])')
        if variant == 'lead-and-roll':
            source=source.replace('    unsigned peaks_seen_=0;', '''
    double peak_rad_=0., last_peak_[2]{};
    uint32_t peak_tick_[2]{};
    unsigned peaks_seen_=0;''')
            source=source.replace('        if (reversed || wheel_spent) {','''
        peak_rad_=std::fmax(peak_rad_,side_*s.angle_rad);
        if (reversed || wheel_spent) {
            last_peak_[foot]=peak_rad_; peak_tick_[foot]=s.tick; peak_rad_=0.;''')
            source=source.replace('d.correction_mj=ramp*transfer;', '''
        const double roll_gap=peak_tick_[foot] && s.tick-peak_tick_[foot]<=300u
            ? 500.*kOrbitStiffness*((8.*kRad)*(8.*kRad)-last_peak_[foot]*last_peak_[foot]) : 0.;
        d.correction_mj=ramp*bound(transfer+.5*roll_gap,-.8,1.5);''')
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
    parser.add_argument('--right-gain',type=float,default=1.,
                        help='effective gain of simulated right angle changes from the aligned stance')
    parser.add_argument('--bias-matrix', action='store_true',
                        help='compare nominal and flipped COM / sole height offsets at the 4-degree rocker transition')
    args = parser.parse_args()
    source = (sim.ROOT/'src/walking/step_energy_policy.h').read_text(encoding='utf8')
    jobs = []
    for variant in args.variants:
        folder = args.directory/variant
        folder.mkdir(parents=True, exist_ok=True)
        header=policy(source,variant)
        if args.right_gain != 1.:
            if not 0.<args.right_gain<2.:
                parser.error('right-gain must be between zero and two')
            key='feet_[1]=s.right_rad-zero_[1];'
            if header.count(key)!=1:
                raise ValueError('Cannot locate the right foot observation')
            header=header.replace(key,f'feet_[1]={args.right_gain:.12g}*(s.right_rad-zero_[1]);')
        (folder/'step_energy_policy.h').write_text(header, encoding='utf8')
        library = sim.firmware_closed_loop.build_library(folder, compare_step3=False)
        for field in (True, False):
            for terrain, case in sim.paired_cases(args.seeds, 1, field, (-1, 1) if args.reverse else (1,)):
                if args.bias_matrix and case.machine.rocker_transition_deg!=4.:
                    continue
                settings=[(0.,0.)]
                if args.bias_matrix:
                    settings += [(2.,0.),(-2.,0.),(0.,1.),(0.,-1.),(2.,1.),(-2.,-1.),(2.,-1.),(-2.,1.)]
                for com,height in settings:
                    machine=replace(case.machine,lateral_com_mm=com,sole_height_difference_mm=height)
                    jobs.append((variant, library, terrain, replace(case,machine=machine), sim.SIM.gait.plant.SOURCE))
    with ProcessPoolExecutor(args.workers) as pool:
        results = list(pool.map(sim.simulate, jobs, chunksize=2))
    for row,job in zip(results,jobs):
        row['lateral_com_mm']=job[3].machine.lateral_com_mm
        row['sole_height_difference_mm']=job[3].machine.sole_height_difference_mm
    (args.directory/'results.json').write_text(json.dumps(results, allow_nan=False), encoding='utf8')
    for variant in args.variants:
        group = [r for r in results if r['version'] == variant]
        print(variant, len(group), sum(r['walk'] for r in group), sum(r['straight'] for r in group),
              sum(r['stop'] != 'complete' for r in group), flush=True)


if __name__ == '__main__':
    main()
