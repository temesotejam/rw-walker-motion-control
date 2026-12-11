"""Compare steering from a common ten-second trajectory or from startup."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import ctypes
from dataclasses import replace
import json
from pathlib import Path

import short_step_comparison as sim

ADAPTIVE = ('identify-only', 'identified-work', 'reverse-probe', 'observed-work', 'cycle-centre', 'cycle-centre-work')
BASE_MODES = ('installed', 'hold', 'plus', 'minus', 'gyro-plus', 'gyro-minus', 'gyro-centre', 'gyro-walking-centre')
MODES = BASE_MODES + ADAPTIVE + ('capped-course',)


def add_audit(source):
    key = 'class Policy {'
    return source.replace(key, '''struct SteeringAudit { int blocks=0, completed=0, sign=0, updates=0; };
static SteeringAudit audit;
extern "C" void steering_audit(int* out) {
    out[0]=audit.blocks; out[1]=audit.completed; out[2]=audit.sign; out[3]=audit.updates;
}
'''+key)


def observed_work_policy(source, mode):
    # Use the same signed wheel work proxy as walk_run_diagnostics.lobes.
    # No probes. Fit changes between adjacent complete pairs to reduce the
    # influence of a constant mechanical turning bias.
    source = policy(source, 'hold')
    key = '    double held_course_=0., cycle_yaw_=0.;'
    source = source.replace(key, '''    int lean_sign_=0, pairs_=0;
    uint32_t cross_tick_=0, pair_tick_=0;
    double max_lean_=0., rotation_=0., roll_rate_=0., pair_yaw_=0.;
    double work_=0., previous_work_=0., previous_turn_=0., covariance_=0., spread_=0., trim_=0.;
'''+key)
    key = '        if (probe) d.correction_mj+=side_*(0.);'
    if source.count(key)!=1:
        raise ValueError('Cannot locate steering work in the comparison policy')
    source = source.replace(key, '''
        const double rotor=s.encoder_rpm*(2.*kPi/60.)-speed;
        const int lean=s.angle_rad>=0. ? 1 : -1;
        const bool valid=started_ && s.tick-last_tick_<=2u && !return_side_ &&
                         now_us-uint32_t(capture_)<=250000u;
        if (!started_) audit={};
        if (!valid || (cross_tick_ && s.tick-cross_tick_>160u)) {
            pairs_=0; pair_tick_=0; cross_tick_=0; lean_sign_=0;
            trim_=covariance_=spread_=work_=max_lean_=0.;
        }
        if (valid && lean_sign_) {
            const double stroke=.028*.5*(speed+roll_rate_)*(rotor-rotation_);  // mJ
            work_+=lean_sign_*stroke;
        }
        if (valid && lean!=lean_sign_) {
            const unsigned ticks=s.tick-cross_tick_;
            const bool complete=cross_tick_ && ticks>=24u && ticks<=160u && max_lean_>=1.5*kRad;
            if (!complete) {
                pair_tick_=0; pairs_=0; trim_=covariance_=spread_=0.;
            }
            if (lean>0) {
                if (complete && pair_tick_) {
                    const double turn=(s.yaw_right_rad-pair_yaw_)/(kRad*kDt*(s.tick-pair_tick_));
                    if (pairs_) {
                        const double dw=work_-previous_work_;
                        covariance_=.65*covariance_+dw*(turn-previous_turn_);
                        spread_=.65*spread_+dw*dw;
                    }
                    ++pairs_;
                    if (probe) {
                        ++audit.completed;
                        // 3 (deg/s)/mJ sets the slope scale; 1 mJ² regularizes weak excitation.
                        const double gain=bound(covariance_/(3.*(1.+spread_)),-1.,1.);
                        trim_=pairs_>=3 ? bound(-.04*gain*turn,-.30,.30) : 0.;
                        if (std::abs(trim_)>.01) { ++audit.updates; audit.sign=gain>0. ? 1 : -1; }
                    }
                    previous_work_=work_; previous_turn_=turn;
                }
                pair_tick_=s.tick; pair_yaw_=s.yaw_right_rad; work_=0.;
            }
            cross_tick_=s.tick; max_lean_=0.;
        }
        if (valid) { lean_sign_=lean; max_lean_=std::fmax(max_lean_,std::abs(s.angle_rad)); }
        roll_rate_=speed; rotation_=rotor;
        if (probe && valid) d.correction_mj+=lean*trim_;
''')
    if mode.startswith('cycle-centre'):
        key = '    int lean_sign_=0, pairs_=0;'
        source = source.replace(key, '    double centre_trim_=0.;\n'+key)
        key = '                        ++audit.completed;'
        # One signed gyro increment per completed pair. Hold the trim at zero
        # yaw rate so a persistent machine bias does not require steady turning.
        source = source.replace(key, key+'''
                        centre_trim_=bound(centre_trim_+.14*(s.yaw_right_rad-pair_yaw_),-4.*kRad,4.*kRad);''')
        source = source.replace('.14*held_course_', '(.14*held_course_+centre_trim_)')
        if mode=='cycle-centre':
            source = source.replace('if (probe && valid) d.correction_mj+=lean*trim_;','')
    return add_audit(source)


def identified_policy(source, mode):
    source = policy(source, 'hold')
    # Count only matched, fresh right-left-right reversals. At the end of a
    # cycle the heading change belongs to the work request *before* this peak.
    state = '''    unsigned count_=0, other_turns_=0;
    uint32_t primary_tick_=0;
    double primary_yaw_=0., work_bias_=0., response_[4]{};
    int steering_sign_=0;
    int observed_side_=0;
    bool saw_outward_=false, reported_peak_=false, tested_=false;'''
    key = '    double held_course_=0., cycle_yaw_=0.;'
    source = source.replace(key, state+'\n'+key)
    key = '        if (reversed || wheel_spent) {'
    rule = '''
        // Same IMU phase convention as ExperimentRunner::observeStepEnergyTurn.
        const int lean_side=s.angle_rad>=0. ? 1 : -1;
        if (observed_side_!=lean_side) {
            observed_side_=lean_side; saw_outward_=reported_peak_=false;
        }
        if (lean_side*s.angle_rad>=1.5*kRad && lean_side*speed>0.) saw_outward_=true;
        const bool peak=saw_outward_ && !reported_peak_ && lean_side*speed<0.;
        if (peak) reported_peak_=true;
        const bool available=probe && now_us-uint32_t(capture_)<=250000u && !return_side_;
        if (!started_) audit={};
        if (!available || (primary_tick_ && s.tick-primary_tick_>300u)) {
            work_bias_=0.; count_=other_turns_=primary_tick_=0;
        }
        if (available && peak) {
            if (lean_side<0) {
                ++other_turns_;
            } else {
                const unsigned ticks=s.tick-primary_tick_;
                const bool full=primary_tick_ && other_turns_==1 && ticks>=40u && ticks<=300u;
                const double turn=full ? (s.yaw_right_rad-primary_yaw_)/(kRad*ticks*kDt) : 0.;
                if (!full) { count_=0; work_bias_=0.; }
                if (full && count_>0) {
                    response_[count_-1]=turn;
                    if (count_==4) {
                        const double first=ORDER*(response_[0]-response_[1]);
                        const double last=ORDER*(response_[3]-response_[2]);
                        if (first>1. && last>1.) steering_sign_=1;
                        if (first< -1. && last< -1.) steering_sign_=-1;
                        tested_=true; count_=0; work_bias_=0.;
                        audit.completed++; audit.sign=steering_sign_;
                    }
                }
                if (full && !tested_ && (count_ || std::abs(turn)>=2.)) {
                    const int direction=(count_==0 || count_==3) ? ORDER : -ORDER;
                    work_bias_=.30*direction;
                    if (!count_) ++audit.blocks;
                    ++count_;
                } else if (full && tested_ && APPLY && steering_sign_) {
                    work_bias_=bound(-.04*steering_sign_*turn,-.30,.30);
                    ++audit.updates;
                }
                primary_tick_=s.tick; primary_yaw_=s.yaw_right_rad; other_turns_=0;
            }
        }
'''
    rule = rule.replace('ORDER', '(-1)' if mode == 'reverse-probe' else '1')
    source = source.replace(key, rule.replace('APPLY', 'false' if mode == 'identify-only' else 'true')+key)
    work = 'if (probe) d.correction_mj+=side_*(0.);'
    if source.count(work)!=1:
        raise ValueError('Cannot locate steering work in the comparison policy')
    source = source.replace(work,
                            'if (available) d.correction_mj+=side_*work_bias_;')
    return add_audit(source)


def simulate(job):
    if job[0] not in ADAPTIVE:
        return sim.simulate(job, steering_probe=True)
    lib = ctypes.CDLL(str(job[1]))
    result = sim.simulate(job, steering_probe=True)
    counters = (ctypes.c_int*4)()
    lib.steering_audit.argtypes = [ctypes.POINTER(ctypes.c_int)]
    lib.steering_audit.restype = None
    lib.steering_audit(counters)
    result['observer'] = dict(zip(('blocks', 'completed', 'sign', 'updates'), counters))
    return result

def policy(source, mode):
    if mode in ('observed-work', 'cycle-centre', 'cycle-centre-work'):
        return observed_work_policy(source, mode)
    if mode in ADAPTIVE:
        return identified_policy(source, mode)
    if mode == 'installed':
        return source
    unlimited = '        const double centre=ramp*(-3.*kRad+.14*course);'
    capped = '        const double centre=ramp*(-3.*kRad+bound(.14*course,-4.*kRad,4.*kRad));'
    centre = unlimited if unlimited in source else capped
    if mode == 'capped-course':
        if source.count(centre) != 1:
            raise ValueError('Cannot identify the reference steering law')
        return source.replace(centre, capped)
    changes = {
        '    unsigned peaks_seen_=0;': '''    double held_course_=0., cycle_yaw_=0.;
    uint32_t yaw_sample_tick_[2]{}, cycle_tick_=0;
    unsigned peaks_seen_=0;''',
        centre: '''
        const bool probe=s.tick-launch_tick_>=2000u;
        if (!probe) held_course_=course;
''' + centre.replace('course', 'held_course_'),
        '                heading_at_peak_[foot]=s.yaw_right_rad;': '''
                const uint32_t age=s.tick-yaw_sample_tick_[foot];
                if (reversed && departed_ && yaw_sample_tick_[foot] && age>=40u && age<=300u) {
                    cycle_yaw_=s.yaw_right_rad-heading_at_peak_[foot];
                    cycle_tick_=s.tick;
                }
                yaw_sample_tick_[foot]=(reversed && departed_) ? s.tick : 0;
                heading_at_peak_[foot]=s.yaw_right_rad;''',
    }
    if mode in ('gyro-centre', 'gyro-walking-centre'):
        # A bounded angular offset shifts the roll energy potential. Update once
        # per complete oscillation and retain most of the previous trim to
        # counter a persistent mechanical bias without integrating global yaw.
        state = '    unsigned peaks_seen_=0;'
        changes[state] = '    double steering_trim_=0.;\n' + changes[state]
        changes[centre] = changes[centre].replace('.14*held_course_', '.14*held_course_+steering_trim_')
        peak = '                heading_at_peak_[foot]=s.yaw_right_rad;'
        changes[peak] = changes[peak].replace('cycle_tick_=s.tick;', '''cycle_tick_=s.tick;
                    if (probe && foot==0)
                        steering_trim_=bound(.85*steering_trim_+.14*cycle_yaw_,-4.*kRad,4.*kRad);''')
        if mode == 'gyro-walking-centre':
            changes[peak] = changes[peak].replace('if (probe && foot==0)', '''const bool alternating=!return_side_ &&
                        span_us_[0]>=0 && span_us_[1]>=0 && now_us-uint32_t(capture_)<=75000u &&
                        now_us-uint32_t(span_us_[0])<=1500000u && now_us-uint32_t(span_us_[1])<=1500000u &&
                        std::fmin(span_mm_[0],span_mm_[1])>1.;
                    if (!alternating) steering_trim_=0.;
                    if (probe && foot==0 && alternating)''')
    # Positive work bias favours the half-cycle rolling towards the right.
    bias = {'hold': '0.', 'plus': '.4', 'minus': '-.4',
            'gyro-plus': 'turn_work', 'gyro-minus': '-turn_work',
            'gyro-centre': '0.', 'gyro-walking-centre': '0.'}[mode]
    key = '        d.work_mj=d.target_mj-d.energy_mj+d.loss_mj+d.correction_mj;'
    changes[key] = ('''        const double turn_work=cycle_tick_ && s.tick-cycle_tick_<=300u
            ? bound(.04*cycle_yaw_/kRad,-.4,.4) : 0.;
        if (probe) d.correction_mj+=side_*(''' + bias + ');\n' + key)
    for old, new in changes.items():
        if source.count(old) != 1:
            raise ValueError(f'Unexpected policy source around {old.strip()}')
        source = source.replace(old, new)
    return source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--workers', type=int, default=5)
    parser.add_argument('--modes', nargs='+', choices=MODES, default=BASE_MODES)
    parser.add_argument('--held-out', action='store_true',
                        help='use new contact samples, opposite initial lean and opposed mass/sole offsets')
    parser.add_argument('--from-start', action='store_true', help='enable steering from startup for a full-run comparison')
    parser.add_argument('--swap-friction', action='store_true', help='exchange passive hinge friction laws in the plant')
    args = parser.parse_args()
    src = (sim.ROOT/'src/walking/step_energy_policy.h').read_text(encoding='utf8')
    jobs = []
    for mode in args.modes:
        folder = args.directory/mode
        folder.mkdir(parents=True, exist_ok=True)
        header = policy(src, mode)
        if args.from_start and mode not in ('installed','capped-course'):
            key = 'const bool probe=s.tick-launch_tick_>=2000u;'
            if header.count(key)!=1:
                raise ValueError('Cannot locate the steering onset')
            header = header.replace(key, 'const bool probe=true;')
        (folder/'step_energy_policy.h').write_text(header, encoding='utf8')
        library = sim.firmware_closed_loop.build_library(folder, compare_step3=False)
        for field in (True, False):
            seeds = (1928039, 1999337) if args.held_out else (1568747, 1652719)
            for terrain, case in sim.paired_cases(seeds, 1, field, (-1, 1)):
                if case.machine.rocker_transition_deg != 4. or (case.machine.start_roll_deg > 0) != args.held_out:
                    continue
                for com, height in ((0., 0.), (-2., -1.), (2., 1.)):
                    if args.held_out:
                        height = -height
                    machine = replace(case.machine, lateral_com_mm=com, sole_height_difference_mm=height,
                                      swap_hinge_friction=args.swap_friction)
                    jobs.append((mode, library, terrain, replace(case, machine=machine), sim.SIM.gait.plant.SOURCE))
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(simulate, jobs))
    for row, job in zip(rows, jobs):
        row['com_mm'] = job[3].machine.lateral_com_mm
        row['sole_difference_mm'] = job[3].machine.sole_height_difference_mm
        row['swapped_hinge_friction'] = job[3].machine.swap_hinge_friction
    (args.directory/'results.json').write_text(json.dumps(rows, allow_nan=False), encoding='utf8')


if __name__ == '__main__':
    main()
