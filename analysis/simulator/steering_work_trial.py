"""Test signed steering authority from identical 10-second walking histories."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import partial
import json
from pathlib import Path

import short_step_comparison as sim

MODES = ('installed', 'hold', 'plus', 'minus', 'gyro-plus', 'gyro-minus', 'gyro-centre', 'gyro-walking-centre')

def policy(source, mode):
    if mode == 'installed':
        return source
    changes = {
        '    unsigned peaks_seen_=0;': '''    double held_course_=0., cycle_yaw_=0.;
    uint32_t yaw_sample_tick_[2]{}, cycle_tick_=0;
    unsigned peaks_seen_=0;''',
        '        const double centre=ramp*(-3.*kRad+bound(.14*course,-4.*kRad,4.*kRad));': '''
        const bool probe=s.tick-launch_tick_>=2000u;
        if (!probe) held_course_=course;
        const double centre=ramp*(-3.*kRad+bound(.14*held_course_,-4.*kRad,4.*kRad));''',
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
        centre = '        const double centre=ramp*(-3.*kRad+bound(.14*course,-4.*kRad,4.*kRad));'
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
    parser.add_argument('--modes', nargs='+', choices=MODES, default=MODES)
    args = parser.parse_args()
    src = (sim.ROOT/'src/walking/step_energy_policy.h').read_text(encoding='utf8')
    jobs = []
    for mode in args.modes:
        folder = args.directory/mode
        folder.mkdir(parents=True, exist_ok=True)
        (folder/'step_energy_policy.h').write_text(policy(src, mode), encoding='utf8')
        library = sim.firmware_closed_loop.build_library(folder, compare_step3=False)
        for field in (True, False):
            for terrain, case in sim.paired_cases((1568747, 1652719), 1, field, (-1, 1)):
                if case.machine.rocker_transition_deg != 4. or case.machine.start_roll_deg > 0:
                    continue
                for com, height in ((0., 0.), (-2., -1.), (2., 1.)):
                    machine = replace(case.machine, lateral_com_mm=com, sole_height_difference_mm=height)
                    jobs.append((mode, library, terrain, replace(case, machine=machine), sim.SIM.gait.plant.SOURCE))
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(partial(sim.simulate, steering_probe=True), jobs))
    for row, job in zip(rows, jobs):
        row['com_mm'] = job[3].machine.lateral_com_mm
        row['sole_difference_mm'] = job[3].machine.sole_height_difference_mm
    (args.directory/'results.json').write_text(json.dumps(rows, allow_nan=False), encoding='utf8')


if __name__ == '__main__':
    main()
