"""Locate model mismatches in one walk, using the applied command and independent measurements.

    python analysis/simulator/walk_run_diagnostics.py recording.rwlog --out-dir analysis/local/field-check

The MuJoCo simulator environment is required. Pass --cad for a different location of the
existing assembly. The encoder and roll checks are retrospective 100 ms balance tests,
conditioned on measured upstream signals. Foot angles are compared at camera frame time.
"""
import argparse
from contextlib import redirect_stdout
import csv
import io
import json
from pathlib import Path
import re
import sys
import tempfile

import numpy as np

import pitch_machine_run as plant
from foot_release_phase import CAMERA_FLAGS, relative_ms
from load_transfer_replay import PassiveFeet

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from convert_rwlog_to_csv import convert, periodic_foot_rows

DT = plant.SAMPLE
RAD = plant.gait.RAD
RPM = plant.gait.RPM_TO_RAD_S
SIDES = ('left', 'right')


def q(values, percentile=50):
    numbers = np.asarray(values, dtype=float)
    numbers = numbers[np.isfinite(numbers)]
    return round(float(np.percentile(numbers, percentile)), 5) if len(numbers) else None


def series(records, width):
    data = sorted(records.items())
    return (np.array([t for t, _ in data]),
            np.array([v for _, v in data], dtype=float).reshape(-1, width))


def periodic_camera_clock(meta, run_id):
    """Summarize only valid estimates with known image provenance on each side."""
    rows = list(periodic_foot_rows(meta, run_id))
    sides = {}
    for side in SIDES:
        valid = [r for r in rows if r[f'{side}_est_deg'] is not None]
        certain = [r for r in valid if r[f'{side}_receipt_status']=='observed']
        exceptions = [[r['slot_us'],r[f'{side}_receipt_status']] for r in valid if r[f'{side}_receipt_status']!='observed']
        delays = {k:[] for k in ('capture_to_delivery','delivery_to_ready','ready_to_first_read','first_read_to_publish')}
        for r in certain:
            capture, delivery, ready, read, age = [r[f'{side}_{k}'] for k in ('frame_us','delivered_us','ready_us','control_observed_us','age_us')]
            spans = ((capture,delivery),(delivery,ready),(ready,read),(read,capture+age))
            for values, (first, last) in zip(delays.values(), spans):
                if first is not None and last is not None:
                    values.append((last-first)*.001)
        sides[side] = dict(valid_estimates=len(valid), traced=len(certain),
                           invalid_estimate_slot_us=[r['slot_us'] for r in rows if r[f'{side}_est_deg'] is None],
                           receipt_exceptions=exceptions, last_traced_slot_us=certain[-1]['slot_us'] if certain else None,
                           delays_ms={k:dict(count=len(v),median=q(v),p95=q(v,95),max=q(v,100)) for k,v in delays.items()})
    return dict(stored_slots=len(rows), sides=sides)


def interpolate(t, values, grid, gap_s):
    """Only interpolate within two nearby good samples. Preserve exact samples and holes."""
    out = np.full((len(grid), values.shape[1]), np.nan)
    if not len(t):
        return out
    i = np.searchsorted(t, grid)
    lo, hi = np.maximum(0, i-1), np.minimum(i, len(t)-1)
    usable = ((grid >= t[lo]) & (grid <= t[hi]) & (t[hi]-t[lo] <= gap_s)) | (grid == t[hi])
    for col in range(values.shape[1]):
        out[usable, col] = np.interp(grid[usable], t, values[:, col])
    return out


def clock_and_rows(folder):
    header = json.loads((folder/'header.json').read_bytes())
    meta = json.loads((folder/'metadata.json').read_bytes())
    with (folder/'timeseries.csv').open(encoding='utf-8-sig', newline='') as stream:
        rows = [r for r in csv.DictReader(stream) if r['state_id'] == '3']
    if not rows:
        raise ValueError('No measurement-state samples in this recording')
    epochs = {(f['frame_us']-f['measurement_time_us']) % 2**32 for f in meta.get('foot_frames', [])
              if f['state_id'] == 3 and f.get('timestamp_valid') and f.get('measurement_time_us', -1) >= 0}
    if len(epochs) > 1:
        raise ValueError('Inconsistent camera-to-measurement clock origins')
    if epochs:
        return header, meta, rows, epochs.pop(), 'frame_us minus measurement_time_us'
    # Log row t_test_ms is rounded down; record the approximation when camera timestamps are lost.
    estimates = [float(r['log_time_s'])*1e6-int(r['t_test_ms'])*1000 for r in rows if r.get('log_time_s')]
    if not estimates or np.percentile(estimates, 90)-np.percentile(estimates, 10) > 3000:
        raise ValueError('Measurement origin is unavailable on both camera and log-row clocks')
    return header, meta, rows, (header['run_start_us']+round(np.median(estimates))) % 2**32, 'approximate from log rows (ms)'


def streams(rows, meta, epoch):
    def channel(stamp, fields, flag=None):
        values = {}
        for r in rows:
            if ((flag and r.get(flag) != '1') or not int(r.get(stamp) or 0)
                    or any(r.get(k) in ('', None) for k in fields)):
                continue
            t = relative_ms(int(r[stamp]), epoch)/1000.
            values.setdefault(t, tuple(float(r[k]) for k in fields))
        return series(values, len(fields))

    raw = {
        'encoder': channel('roller_speed_sample_time_us', ['roller_speed_rpm'], 'roller_speed_valid'),
        'readback': channel('roller_current_sample_time_us', ['roller_actual_current_mA'], 'roller_current_valid'),
        'imu': channel('body_rate_sample_time_us', ['pitch_mekf_detector_relative_deg', 'gy_dps', 'mekf_bias_y_dps', 'roll_mekf_abs_deg']),
    }
    imu = raw['imu'][1]
    gyro_scale = meta.get('mekf_gyro_y_scale')
    if len(imu):
        imu[:, 1] = (imu[:, 1]-imu[:, 2])*gyro_scale if gyro_scale is not None else np.nan
    headings, voltage, applied = {}, {}, {}
    for r in rows:
        t = int(r['t_test_ms'])/1000.
        if int(r.get('roller_applied_command_time_us') or 0) and r.get('roller_applied_current_mA') and r.get('roller_applied_command_sequence'):
            stamp = relative_ms(int(r['roller_applied_command_time_us']),epoch)/1000.
            # The state sampled on this row still names exactly this application.
            applied[stamp] = (float(r['roller_applied_current_mA']),int(r['roller_applied_command_sequence']),t)
        if r.get('gyro_heading_valid') == '1' and r.get('gyro_heading_deg'):
            headings[t] = (float(r['gyro_heading_deg']),)
        if r.get('roller_battery_mV') and float(r['roller_battery_mV']) > 0:
            voltage[t] = (float(r['roller_battery_mV'])/1000.,)
    raw['yaw'], raw['voltage'], raw['command'] = series(headings, 1), series(voltage, 1), series(applied, 3)
    raw['yaw'][1][:, 0] = np.rad2deg(np.unwrap(np.deg2rad(raw['yaw'][1][:, 0])))
    feet, by_foot, latency = {}, {s:{} for s in SIDES}, []
    for frame in meta.get('foot_frames', []):
        if frame.get('state_id') not in (3, 6) or not all(frame.get(k) for k in ('frame_valid','timestamp_valid','zero_ready')):
            continue
        t = relative_ms(frame['frame_us'], epoch)/1000.
        if frame.get('state_id') == 6 and not -.5 <= t < 0.:
            continue
        for side in SIDES:
            if frame.get(f'{side}_valid') and frame.get(f'{side}_control_range_ok') and frame.get(f'{side}_deg') is not None:
                by_foot[side][t] = (frame[f'{side}_deg'],)
        if not all(frame.get(k) for k in CAMERA_FLAGS) or not all(t in by_foot[s] for s in SIDES):
            continue
        feet[t] = (frame['left_deg'], frame['right_deg'])
        if frame['state_id'] == 3 and frame.get('control_observed_us'):
            age_ms = relative_ms(frame['control_observed_us'], frame['frame_us'])
            if age_ms >= 0.:
                latency.append(age_ms)
    raw['feet'] = series(feet, 2)
    for side in SIDES:
        raw[side+'_camera'] = series(by_foot[side],1)
    return raw, latency


def commands(raw, grid):
    t, values = raw['command']
    out = np.full(len(grid), np.nan)
    if len(t):
        idx = np.searchsorted(t, grid, side='right')-1
        valid = idx >= 0
        out[valid] = values[idx[valid], 0]
        for i in np.flatnonzero((np.diff(values[:, 1]).astype('int64') % 2**32) != 1):
            # A skipped sequence could be replaced in the queue or briefly applied. Preserve
            # the confirmed preceding plateau and exclude the boundary, allowing 5 ms row lag.
            last_confirmed = max(t[i], values[i, 2]-.005)
            out[(grid > last_confirmed) & (grid < t[i+1])] = np.nan
    return out


def balance_windows(grid, cmd, rpm, voltage, angle, rate, feet):
    """Predict encoder change from command, and body rate change from encoder impulse."""
    drive = plant.WheelHistory(correct_moderate=True)
    predicted_torque = np.full(len(grid), np.nan)
    limited_torque = np.full(len(grid), np.nan)
    passive = np.full(len(grid), np.nan)
    settle = 0
    for i, (u, n, v) in enumerate(zip(cmd, rpm, voltage)):
        if np.all(np.isfinite([u, n, v])):
            value = drive.step(u, n, v)
            if settle == 0:
                predicted_torque[i] = value
                limited_torque[i] = plant.gait.limit_wheel_torque(value,-n*RPM,plant.Machine.max_rpm*RPM,DT)
            settle = max(0, settle-1)
        else:
            drive = plant.WheelHistory(correct_moderate=True)
            settle = round(.5/DT)  # decay of five 100 ms motor-memory constants after a missing input
        if np.all(np.isfinite([angle[i], rate[i], *feet[i]])):
            passive[i] = plant.roll_acceleration(plant.WITH_FEET, angle[i]*RAD, rate[i]*RAD, feet[i]*RAD, 0.)
    windows = []
    width = round(.100/DT)
    inertia = plant.gait.WHEEL_INERTIA
    coupling = 1000.*plant.WITH_FEET[0]*inertia
    for i in range(0, len(grid)-width, width):
        j = i+width
        dn = rpm[j]-rpm[i]
        dv = (rate[j]-rate[i])*RAD
        pred_n = np.sum(predicted_torque[i:j])*DT/inertia/RPM + dv/RPM
        limited_n = np.sum(limited_torque[i:j])*DT/inertia/RPM + dv/RPM
        pred_v = (coupling*dn*RPM + np.sum(passive[i:j])*DT)/(1.+coupling)
        wheel_abs = rpm[i:j+1]*RPM - rate[i:j+1]*RAD
        work = inertia*1000.*np.sum(.5*(rate[i:j]+rate[i+1:j+1])*RAD*np.diff(wheel_abs))
        input_history = cmd[max(0,i-width):j]
        driven = True if np.any(np.abs(input_history)>0.) else (False if np.all(np.isfinite(input_history)) else None)
        windows.append(dict(start_s=round(grid[i],3), end_s=round(grid[j],3),
                            driven=driven,
                            measured_delta_rpm=q([dn]), predicted_delta_rpm=q([pred_n]), encoder_residual_rpm=q([dn-pred_n]),
                            encoder_residual_with_nominal_limit_rpm=q([dn-limited_n]),
                            measured_delta_rate_dps=q([dv/RAD]), predicted_delta_rate_dps=q([pred_v/RAD]),
                            roll_residual_dps=q([(dv-pred_v)/RAD]), wheel_work_estimate_mj=q([work])))
    return windows


def passive_replay(cad, angle, rate):
    model_foot = np.full((len(angle),2), np.nan)
    if not cad.is_file():
        return model_foot, 'CAD file unavailable; other stages still scored'
    source = np.flatnonzero(np.isfinite(angle) & np.isfinite(rate))
    if not len(source):
        return model_foot, 'no valid IMU input'
    start = source[0]
    model = PassiveFeet(plant.gait.plant.read_cad(cad)[:2], angle[start])
    for i in range(start,source[-1]+1):
        if not np.isfinite(angle[i]) or not np.isfinite(rate[i]):
            return model_foot, 'stopped at first unsupported IMU interval'
        model_foot[i] = model.state.qpos[model.hinges]/RAD
        model.advance(angle[i], rate[i])
    if any(w.number for w in model.state.warning):
        raise RuntimeError('MuJoCo warning during measured-roll replay')
    return model_foot, 'measured roll, nominal flat-floor contact and fixed fore-aft pitch'


def lobes(grid, angle, rate, feet, model_foot, raw, yaw, cmd, rpm):
    changes = np.flatnonzero(np.isfinite(angle[:-1]) & np.isfinite(angle[1:]) & ((angle[:-1]>0.) != (angle[1:]>0.)))+1
    result = []
    for i, j in zip(changes, changes[1:]):
        sign = 1 if angle[i]>0. else -1
        side = 0 if sign==1 else 1
        body = angle[i:j+1]*sign
        if not np.all(np.isfinite(body)) or max(body)<1.5 or grid[j]-grid[i]<.10:
            continue
        t, captured = raw[SIDES[side]+'_camera']
        roi = (t>=grid[i]) & (t<grid[j])
        observations = captured[roi,0]
        model_at_frames = interpolate(grid, model_foot, t[roi], DT*1.01)[:,side]
        rise = pred_rise = None
        if len(observations)>=4 and np.all(np.isfinite(feet[i:j+1,side])):
            rise = q([np.partition(observations,-2)[-2]-feet[i,side]])
            if np.all(np.isfinite(model_at_frames)) and np.isfinite(model_foot[i,side]):
                pred_rise = q([np.partition(model_at_frames,-2)[-2]-model_foot[i,side]])
        relative_rotation = (rpm[i:j+1]*RPM-rate[i:j+1]*RAD)
        work = plant.gait.WHEEL_INERTIA*1000.*np.sum(.5*(rate[i:j]+rate[i+1:j+1])*RAD*np.diff(relative_rotation))
        ct, current = raw['readback']
        readbacks = current[(ct>=grid[i]) & (ct<grid[j]),0]
        result.append(dict(start_s=round(grid[i],3), end_s=round(grid[j],3), expected_swing=SIDES[side],
                           peak_lean_deg=q(body,100), above_4deg_s=round(DT*np.count_nonzero(body[:-1]>=4.),4),
                           applied_signed_charge_mAs=q([np.sum(cmd[i:j])*DT]), fresh_current_count=len(readbacks),
                           median_abs_readback_ma=q(abs(readbacks)), encoder_delta_rpm=q([rpm[j]-rpm[i]]),
                           wheel_work_estimate_mj=q([work]), entry_body_rate_dps=q([rate[i]]), exit_body_rate_dps=q([rate[j]]),
                           foot_frames=len(observations), rise_deg=rise, model_rise_deg=pred_rise,
                           rise_residual_deg=round(rise-pred_rise,5) if rise is not None and pred_rise is not None else None,
                           return_deg=q([feet[j,side]-feet[i,side]]), yaw_left_deg=q([yaw[j]-yaw[i]])))
    return result


def diagnose(folder, cad, integrity, floor_track=None, floor_anchors=None):
    header, meta, rows, epoch, origin = clock_and_rows(folder)
    raw, latency = streams(rows, meta, epoch)
    duration = max(int(r['t_test_ms']) for r in rows)/1000.
    grid = np.arange(int(np.floor(duration/DT))+1)*DT
    imu = interpolate(*raw['imu'], grid,.025)
    angle, rate, fore = imu[:,0], imu[:,1], imu[:,3]
    rpm = interpolate(*raw['encoder'], grid,.035)[:,0]
    feet = np.column_stack([interpolate(*raw[s+'_camera'],grid,.075)[:,0] for s in SIDES])
    yaw = interpolate(*raw['yaw'], grid,.030)[:,0]
    cmd = commands(raw, grid)
    voltage = interpolate(*raw['voltage'], grid,.040)[:,0]
    windows = balance_windows(grid, cmd, rpm, voltage, angle, rate, feet)
    model_foot, status = passive_replay(cad, angle, rate)
    halves = lobes(grid, angle, rate, feet, model_foot, raw, yaw, cmd, rpm)
    summary = {}
    for name, lo, hi in [('all',0,duration),('startup',0,min(6.,duration)),('middle',6,min(14.,duration)),
                         ('later',14.,duration),('last5',max(0.,duration-5.),duration)]:
        if hi<=lo:
            continue
        ids = (grid>=lo) & (grid<=hi)
        available = [w for w in windows if lo<=w['start_s'] and w['end_s']<=hi+.001]
        selected = [w for w in available if w['driven']]
        good = ids & np.isfinite(cmd)
        good_encoder = ids & np.isfinite(rpm)
        good_roll = np.isfinite(angle[ids])
        report = dict(from_s=lo, to_s=hi, command_coverage=q([np.mean(np.isfinite(cmd[ids]))]),
                      mean_abs_applied_ma=q([np.mean(abs(cmd[good]))]) if np.any(good) else None,
                      battery_v=q(voltage[ids]), max_abs_encoder_rpm=q(abs(rpm[ids]),100),
                      measured_fraction_above_nominal_rpm=q([np.mean(abs(rpm[good_encoder])>plant.Machine.max_rpm)]) if np.any(good_encoder) else None,
                      imu_coverage=q([np.mean(good_roll)]), left_foot_coverage=q([np.mean(np.isfinite(feet[ids,0]))]),
                      right_foot_coverage=q([np.mean(np.isfinite(feet[ids,1]))]),
                      roll_right_above_4deg_s=round(DT*np.sum(angle[ids]>=4.),4) if np.any(good_roll) else None,
                      roll_left_below_minus4deg_s=round(DT*np.sum(angle[ids]<=-4.),4) if np.any(good_roll) else None,
                      roll_median_deg=q(angle[ids]), fore_aft_median_deg=q(fore[ids]),
                      yaw_left_deg=q([yaw[ids][-1]-yaw[ids][0]]), driven_windows=len(selected),
                      windows_with_unresolved_command=sum(w['driven'] is None for w in available))
        for key in ('encoder_residual_rpm','encoder_residual_with_nominal_limit_rpm','roll_residual_dps'):
            sample = [w[key] for w in selected if w[key] is not None]
            report[key] = dict(available=len(sample), bias=q([np.mean(sample)]) if sample else None,
                               mae=q([np.mean(np.abs(sample))]) if sample else None,p90_abs=q(np.abs(sample),90))
        for side in SIDES:
            matched = [h for h in halves if h['expected_swing']==side and lo<=h['start_s'] and h['end_s']<=hi+.001]
            report[side] = dict(halves=len(matched), camera_available=sum(h['rise_deg'] is not None for h in matched),
                                measured_rise_median_deg=q([h['rise_deg'] for h in matched]),
                                cad_rise_median_deg=q([h['model_rise_deg'] for h in matched]),
                                cad_residual_median_deg=q([h['rise_residual_deg'] for h in matched]))
        summary[name] = report
    quality = {}
    for key,(t,v) in raw.items():
        mask = (t>=0.) & (t<=duration)
        gaps = 1000.*np.diff(t[mask]); quality[key] = dict(unique=len(t[mask]), max_gap_ms=q(gaps,100), p95_gap_ms=q(gaps,95))
    ct, cv = raw['readback']; mask = (ct>=0.) & (ct<=duration); applied = commands(raw,ct[mask]); observed = cv[mask,0]
    electrical = {}
    for polarity, label in ((1,'positive'),(-1,'negative')):
        active = polarity*applied>0.
        electrical[label] = dict(fresh_readbacks=int(sum(active)), median_applied_mA=q(applied[active]),
                                 median_readback_mA=q(observed[active]), readback_p10_ma=q(observed[active],10),
                                 readback_p90_ma=q(observed[active],90))
    pre = raw['feet'][1][(raw['feet'][0]>=-.30)&(raw['feet'][0]<0.)]
    periodic = meta.get('foot_periodic',{})
    e = meta.get('walking_energy',{}); events = meta.get('energy_control_autonomous_zero_cross_events',[])
    ct, values = raw['command']
    nonzero = np.flatnonzero((ct>=0.) & (values[:,0]!=0.))
    off = int(nonzero[-1])+1 if len(nonzero) else len(ct)
    decisions = [{k:r.get(k) for k in ('time_ms','side','target_j','available_j','deficit_j','request_j',
                                         'requested_ms','guarded_ms','executed','output_start_ms','output_end_ms',
                                         'output_work_pred_j','unmet_after_command_j','saturated','extrapolated',
                                         'fore_aft_allowed','fore_aft_reason','completion_reason')}
                 for r in e.get('records',[])]
    floor = dict(status='unobserved', reason='No synchronized floor track supplied; translation and individual contact loads are absent from RWLOG.')
    if floor_track is not None:
        from load_transfer_replay import compare_floor_track
        embedded = re.fullmatch(r'video-floor-(\d+)\.csv',floor_track.name)
        if embedded and int(embedded[1]) != header['run_start_us']:
            raise ValueError('Floor track filename and RWLOG run-start identifier differ')
        if floor_anchors and floor_anchors.parent.parent.name.isdigit() and int(floor_anchors.parent.parent.name) != header['run_start_us']:
            raise ValueError('Heading anchors and RWLOG run-start identifier differ')
        if not cad.is_file():
            raise ValueError('The supplied floor track comparison requires --cad')
        stamps, inertial = raw['imu']
        valid = (stamps>=0.) & np.all(np.isfinite(inertial[:,:2]),axis=1)
        times, heading = raw['yaw']
        floor = compare_floor_track(stamps[valid], inertial[valid,0], inertial[valid,1],
                                    plant.gait.plant.read_cad(cad)[:2], floor_track, floor_anchors,
                                    gyro_heading=(times,heading[:,0]) if len(times)>=2 else None)
    return dict(run_id=header['run_id'], run_start_us=header['run_start_us'], firmware=meta.get('diagnostic_build_id'),
                format=header['format_version'], integrity=integrity, clock_origin=origin, terminal=meta.get('terminal_state'),
                controller_observation=dict(recorded_firmware=meta.get('diagnostic_build_id'),
                    recorded_decisions='walking_energy archive from this exact firmware' if 'records' in e else 'unavailable',
                    pc_step_energy_internal_state='unavailable: this RWLOG schema provides no identified per-tick phase, side loss correction, or limiter trace for the experimental PC StepEnergy law; these values are not imputed'),
                camera=dict(clock_by_foot=periodic_camera_clock(meta,header['run_id']),
                            record_to_control_ms={'median':q(latency),'p95':q(latency,95),'max':q(latency,100),'count':len(latency)},
                            prestart_valid_frames=len(pre), aligned_camera_zero_deg=[q(pre[:,i]) for i in range(2)],
                            periodic={k:periodic.get(k) for k in ('count','stored','both_valid','missed','period_us')}),
                archive=dict(energy_truncated=e.get('truncated'), metadata_truncated=meta.get('metadata_event_detail_truncated'),
                             event_overflow=meta.get('energy_control_autonomous_event_overflow'),
                             event_count=len(events), commands=sorted(set(int(x) for x in raw['command'][1][:,0])),
                             last_nonzero_end_s=q([ct[off]]) if off<len(ct) and values[off,0]==0. else None,
                             last_applied_ma=q([values[-1,0]]) if len(values) else None),
                data_quality=quality, readback_during_command=electrical, measured_roll_cad_replay=status, floor_observation=floor,
                interpretation={'residual':'Measured minus conditional model, over non-overlapping 100 ms. The encoder comparison reports the historical drive response and the same drive with the nominal PC wheel-speed limit. Driven denotes nonzero applied command in this or the preceding window. Unknown command sequences are masked and wheel-memory estimates recover after 0.5 s.',
                                'actuation':'Applied command means accepted by the driver interface. Current readback is a separate electrical observation. Wheel work is inferred from rotor angular momentum and gyro with provisional inertia/sign.',
                                'feet':'Excursions use the valid raw image timestamps of each foot independently. Frame time is the camera-driver timestamp. Periodic held/estimated angles are used only for the cadence counters.',
                                'yaw':'Gyro yaw is relative, positive robot-left. Yaw and foot angles alone do not measure floor translation or individual contact loads.',
                                'decisions':'Only decisions reported by this firmware are listed. Missing controller internals of a different revision cannot be reconstructed as observed values.'},
                periods=summary, half_cycles=halves, windows_100ms=windows, recorded_energy_decisions=decisions)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recordings', nargs='+', type=Path)
    parser.add_argument('--out-dir', type=Path, default=ROOT/'analysis/local/walk-run-diagnostics')
    parser.add_argument('--cad',type=Path,default=plant.gait.plant.SOURCE)
    parser.add_argument('--floor-track',nargs='+',type=Path,help='One synchronized floor CSV per recording in the same order')
    parser.add_argument('--floor-anchors',nargs='+',type=Path,help='Optional video marker heading anchors per floor track')
    args = parser.parse_args()
    if args.floor_anchors and not args.floor_track:
        parser.error('--floor-anchors requires --floor-track')
    for group in (args.floor_track,args.floor_anchors):
        if group and len(group) != len(args.recordings):
            parser.error('Supply one floor file for each recording')
    args.out_dir.mkdir(parents=True, exist_ok=True)
    for i, path in enumerate(args.recordings):
        floor = args.floor_track[i] if args.floor_track else None
        anchors = args.floor_anchors[i] if args.floor_anchors else None
        if path.is_dir():
            result = diagnose(path, args.cad, 'decoded input; original CRC not rechecked', floor, anchors)
        else:
            with tempfile.TemporaryDirectory(prefix='walker-diagnostic-') as folder:
                with redirect_stdout(io.StringIO()):
                    convert(path, Path(folder))
                result = diagnose(Path(folder), args.cad, 'binary CRC and offsets verified', floor, anchors)
        dest = args.out_dir/f"walk-{result['run_start_us']}.json"
        dest.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf8')
        print(dest)


if __name__=='__main__':
    main()
