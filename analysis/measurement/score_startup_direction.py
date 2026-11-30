"""Score normal and reversed 8-degree starts from RWLOGs or decoded directories.

Positive heading is robot-left. Cycle 1 starts at the first confirmed peak.
A cycle ends when the body returns to that side after its
opposite peak. Windows are rebuilt from camera capture times and gyro heading
for both directions because the on-device gait_turn table starts on a + peak.
"""
import argparse
import csv
from contextlib import redirect_stdout
import io
import json
import math
from pathlib import Path
from statistics import median
import sys
import tempfile

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from convert_rwlog_to_csv import convert


def signed_samples(samples, kick):
    start = kick.get('pulse_start_ms', 0)
    end = start + kick['pulse_width_ms']
    commands, readback = set(), {}
    heading = {}
    for row in samples:
        if row['state_id'] != '3':
            continue
        t = int(row['t_test_ms'])
        if row.get('gyro_heading_valid') == '1' and row['gyro_heading_deg']:
            heading[t] = float(row['gyro_heading_deg'])
        if start <= t < end and row['pulse_active'] == '1':
            cmd = row.get('roller_applied_current_mA') or row['motor_cmd_mA']
            if int(cmd):
                commands.add(int(cmd))
            if 2 * (t - start) >= end - start and row.get('roller_current_valid') == '1':
                key = row.get('roller_current_sample_time_us') or t
                if row['roller_actual_current_mA']:
                    readback[key] = float(row['roller_actual_current_mA'])
    return sorted(commands), median(readback.values()) if readback else None, heading


def foot_samples(metadata):
    flags = ('timestamp_valid', 'frame_valid', 'zero_ready', 'right_valid', 'left_valid',
             'right_control_range_ok', 'left_control_range_ok')
    frames = [f for f in metadata.get('foot_frames', []) if all(f.get(k) for k in flags)
              and all(f.get(k) is not None and math.isfinite(f[k]) for k in ('left_deg', 'right_deg'))]
    origin = next((f['frame_us'] - f['measurement_time_us'] for f in frames
                   if f['state_id'] == 3 and f['measurement_time_us'] >= 0), None)
    if origin is None:
        return np.empty((0, 3))
    samples = {}
    for f in frames:
        ms = ((f['frame_us'] - origin + 2**31) % 2**32 - 2**31) / 1000
        if (-150 <= ms < 0) or (ms >= 0 and f['state_id'] == 3):
            samples[ms] = (ms, f['left_deg'], f['right_deg'])
    return np.asarray([samples[k] for k in sorted(samples)], dtype=float).reshape(-1, 3)


def first_foot(frames, end):
    standing = frames[frames[:, 0] < 0]
    moving = frames[(frames[:, 0] >= 0) & (frames[:, 0] <= end)]
    if len(standing) < 2 or len(moving) < 2:
        return None
    hits = {}
    for i, side in enumerate(('left', 'right'), start=1):
        above = moving[:, i] >= np.median(standing[:, i]) + 1.
        found = np.flatnonzero(above[1:] & above[:-1] & (np.diff(moving[:, 0]) <= 60))
        if len(found):
            hits[side] = moving[found[0], 0]
    if not hits:
        return None
    earliest = min(hits.values())
    return dict(foot='+'.join(k for k in hits if hits[k] == earliest), first_frame_ms=earliest)


def measure_cycle(frames, heading, times):
    start, mid, end = times
    windows = ((start, mid), (mid, end))
    spans = []
    for a, b in windows:
        half = frames[(frames[:, 0] >= a) & (frames[:, 0] < b)]
        gaps = np.diff(np.r_[a, half[:, 0], b])
        if len(half) >= 5 and len(half) * 50 >= b - a and gaps.max() <= 125:
            spans.append(half[:, 1:])
    result = dict(start_ms=start, mid_ms=mid, end_ms=end, left_swing_deg=None,
                  right_swing_deg=None, right_minus_left_deg=None, left_yaw_deg=None)
    if len(spans) == 2:
        feet = np.sort(np.concatenate(spans), axis=0)
        left, right = feet[-2] - feet[1]
        result.update(left_swing_deg=left, right_swing_deg=right, right_minus_left_deg=right - left)
    if heading:
        t, y = np.asarray(sorted(heading.items())).T
        if t[0] <= start and t[-1] >= end:
            lo = int(np.searchsorted(t, start, side='right')) - 1
            hi = int(np.searchsorted(t, end))
            if np.diff(t[lo:hi + 1]).max() <= 50:
                result['left_yaw_deg'] = float(np.interp(end, t, y) - np.interp(start, t, y))
    return result


def score(header, metadata, samples):
    build = metadata.get('diagnostic_build_id')
    selected = metadata.get('energy_control_autonomous_start_direction')
    events = metadata.get('energy_control_autonomous_zero_cross_events', [])
    kicks = [event for event in events
             if event['event_kind'] == 'strong_start_kick' and event['output_executed']]
    report = dict(
        run=header['run_start_us'], build=build, selected=selected, condition=selected or 'unknown',
        terminal=metadata.get('terminal_state', {}).get('state'), kick_commands_mA=[],
        kick_readback_mA=None, first_peak=None, first_peak_matches_kick=None, first_return_zero_ms=None,
        first_forward_foot=None, cycles=[], yaw_1_to_6_deg=None, yaw_3_to_6_deg=None,
        mean_right_minus_left_3_to_6_deg=None,
    )
    if metadata.get('energy_control_autonomous_target_peak_deg') != 8:
        return dict(report, status='not_8deg_trial')
    if not kicks:
        return dict(report, status='no_executed_kick')
    if len(kicks) != 1:
        return dict(report, status='ambiguous_kick')
    kick = kicks[0]
    if kick['pulse_width_ms'] != 100 or abs(kick['command_current_mA']) != 300:
        return dict(report, status='different_kick')
    commands, readback, gyro = signed_samples(samples, kick)
    report.update(kick_commands_mA=commands, kick_readback_mA=readback)
    if len(commands) != 1 or abs(commands[0]) != 300:
        return dict(report, status='applied_kick_unverified')
    command = commands[0]
    kick_sign = 1 if command > 0 else -1
    actual = 'normal' if kick_sign == 1 else 'reverse'
    report.update(applied_direction=actual, condition=selected or actual)
    planned_command = metadata.get('energy_control_autonomous_start_kick_motor_cmd_mA', command)
    selection_mismatch = selected is not None and (selected != actual or kick['command_current_mA'] != command)
    if (selection_mismatch or planned_command != command
            or kick['q_command_direction'] != -kick_sign or kick['physical_next_peak_side'] != kick_sign
            or (readback is not None and readback * kick_sign < 0)):
        return dict(report, status='kick_direction_mismatch')
    restart = metadata.get('walking_restart', {})
    attempts = [dict(zip(restart['columns'], row)) for row in restart.get('rows', [])]
    restarts = (attempt['start_ms'] for attempt in attempts if attempt['queued'] and attempt['elapsed_ms'] > 0)
    cutoff = min(restarts, default=math.inf)
    frames = foot_samples(metadata)
    # Same first-second window even for a launch without a confirmed first peak.
    report['first_forward_foot'] = first_foot(frames, min(1000, cutoff - 0.001))
    peaks = metadata.get('energy_control_autonomous_peak_events', [])
    if not peaks:
        return dict(report, status='first_peak_missing')
    first = peaks[0]
    fields = ('peak_time_ms', 'physical_peak_side', 'detector_peak_angle_deg')
    report['first_peak'] = {field: first.get(field) for field in fields}
    if first['peak_time_ms'] >= cutoff:
        return dict(report, status='restart_before_first_peak')
    first_side = first['physical_peak_side']
    if not first.get('first_peak') or first_side not in (-1, 1):
        return dict(report, status='first_peak_unverified')
    report['first_peak_matches_kick'] = first_side == kick_sign
    crossing = next((event for event in events if event['event_kind'] == 'energy_control_zero_cross'), None)
    if (not crossing or crossing['previous_peak_time_ms'] != first['peak_time_ms']
            or crossing['physical_next_peak_side'] != -first_side
            or crossing['zero_cross_time_ms'] <= first['peak_time_ms']):
        return dict(report, status='first_return_zero_missing')
    if crossing['zero_cross_time_ms'] >= cutoff:
        return dict(report, status='restart_before_first_return')
    report['first_return_zero_ms'] = crossing['zero_cross_time_ms']
    peak_times = []
    status = 'fewer_than_six_cycles'
    for index, peak in enumerate(peaks[:13]):
        peak_ms = peak.get('peak_telemetry_capture_time_ms') or peak['peak_time_ms']
        if peak_ms >= cutoff:
            status = 'restart_before_six_cycles'
            break
        expected_side = first_side if index % 2 == 0 else -first_side
        if (peak['physical_peak_side'] != expected_side
                or (peak_times and not 150 <= peak_ms - peak_times[-1] <= 850)):
            status = 'nonalternating_or_interrupted'
            break
        peak_times.append(peak_ms)
        if index > 0 and index % 2 == 0:
            report['cycles'].append(measure_cycle(frames, gyro, peak_times[-3:]))

    cycles = report['cycles']
    if len(cycles) == 6:
        yaw = [cycle['left_yaw_deg'] for cycle in cycles]
        foot_difference = [cycle['right_minus_left_deg'] for cycle in cycles[2:]]
        if None not in yaw:
            report['yaw_1_to_6_deg'] = float(sum(yaw))
        if None not in yaw[2:]:
            report['yaw_3_to_6_deg'] = float(sum(yaw[2:]))
        if None not in foot_difference:
            report['mean_right_minus_left_3_to_6_deg'] = float(np.mean(foot_difference))
        complete = report['yaw_1_to_6_deg'] is not None and report['mean_right_minus_left_3_to_6_deg'] is not None
        status = 'six_cycles' if complete else 'six_cycles_with_missing_data'
    return dict(report, status=status)


def read_decoded(path):
    header = json.loads((path / 'header.json').read_bytes())
    metadata = json.loads((path / 'metadata.json').read_bytes())
    with (path / 'timeseries.csv').open(newline='', encoding='utf-8-sig') as stream:
        return score(header, metadata, csv.DictReader(stream))


def read_trial(path):
    if path.is_dir():
        return read_decoded(path)
    with tempfile.TemporaryDirectory() as tmp:
        with redirect_stdout(io.StringIO()):
            convert(path, Path(tmp))
        return read_decoded(Path(tmp))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+', help='RWLOG files or decoded folders')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    reports = [read_trial(path) for path in args.runs]
    run_keys = {(report['build'], report['run']) for report in reports}
    if len(run_keys) != len(reports):
        parser.error('Duplicate run identifier within a firmware build')
    groups = {}
    for report in reports:
        conditions = groups.setdefault(str(report['build']), {})
        conditions.setdefault(report['condition'], []).append(report)
    totals = {}
    for build, conditions in groups.items():
        totals[build] = {}
        for name, trials in conditions.items():
            scored = [trial for trial in trials if trial['yaw_3_to_6_deg'] is not None
                      and trial['mean_right_minus_left_3_to_6_deg'] is not None]
            yaw = [trial['yaw_3_to_6_deg'] for trial in scored]
            foot_difference = [trial['mean_right_minus_left_3_to_6_deg'] for trial in scored]
            totals[build][name] = dict(
                attempts=len(trials),
                first_peak_matches_kick=sum(trial['first_peak_matches_kick'] is True for trial in trials),
                first_return_zero=sum(trial['first_return_zero_ms'] is not None for trial in trials),
                reached_six=sum(len(trial['cycles']) == 6 for trial in trials),
                scored_3_to_6=len(scored),
                median_yaw_3_to_6_deg=median(yaw) if scored else None,
                median_mean_right_minus_left_3_to_6_deg=median(foot_difference) if scored else None,
            )
    result = json.dumps(dict(by_build_and_condition=totals, trials=reports), indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(result + '\n', encoding='utf8')
    else:
        print(result)


if __name__ == '__main__':
    main()
