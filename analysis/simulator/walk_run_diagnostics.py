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
import robust_step_energy as step_model
import whole_body_energy as whole_body

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from convert_rwlog_to_csv import (convert, periodic_foot_rows, STEP_ENERGY_POLICIES, STEP_ENERGY_TRANSFER, WHOLE_BODY_POLICIES, SUPPORT_WORK_POLICY, ROCKER_WORK_POLICY, GRID_POLICIES, GRID_WORK_POLICY, GYRO_WORK_POLICY, CADENCE_POLICY, GYRO_CADENCE_POLICY, step_energy_layout,
                                  STEP_ENERGY_FLAG_NAMES, STEP_ENERGY_WRITE_FIELDS)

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


def clock_and_rows(folder, driver_readbacks=None):
    header = json.loads((folder/'header.json').read_bytes())
    meta = json.loads((folder/'metadata.json').read_bytes())
    rows = []
    with (folder/'timeseries.csv').open(encoding='utf-8-sig', newline='') as stream:
        for r in csv.DictReader(stream):
            if r['state_id'] == '3':
                rows.append(r)
            if (driver_readbacks is not None and 'step_energy_audit' in meta and
                    r.get('roller_current_valid')=='1' and r.get('roller_actual_current_mA') and
                    int(r.get('roller_current_sample_time_us') or 0)):
                driver_readbacks.setdefault(int(r['roller_current_sample_time_us']),(float(r['roller_actual_current_mA']),))
    if not rows:
        return header, meta, rows, header['run_start_us'], 'no measurement-state samples'
    epochs = {(f['frame_us']-f['measurement_time_us']) % 2**32 for f in meta.get('foot_frames', [])
              if f.get('state_id') == 3 and f.get('timestamp_valid') and f.get('measurement_time_us', -1) >= 0}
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
        'position': channel('roller_position_sample_time_us', ['roller_position_deg'], 'roller_position_valid'),
        'shaft_body_rate': channel('body_rate_sample_time_us', ['physical_roll_rate_dps']),
        'readback': channel('roller_current_sample_time_us', ['roller_actual_current_mA'], 'roller_current_valid'),
        'imu': channel('body_rate_sample_time_us', ['pitch_mekf_detector_relative_deg', 'gy_dps', 'mekf_bias_y_dps', 'roll_mekf_abs_deg']),
    }
    imu = raw['imu'][1]
    gyro_scale = meta.get('mekf_gyro_y_scale')
    if len(imu):
        imu[:, 1] = (imu[:, 1]-imu[:, 2])*gyro_scale if gyro_scale is not None else np.nan
    audit = meta.get('step_energy_audit')
    if isinstance(audit,dict) and audit.get('policy') in STEP_ENERGY_POLICIES:
        # This policy uses the absolute MEKF roll and the signed physical rate seen by the runner.
        raw['imu'] = channel('body_rate_sample_time_us',['pitch_mekf_abs_deg','physical_roll_rate_dps',
                                                         'mekf_bias_y_dps','roll_mekf_abs_deg'])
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


def field_commands(folder, meta, epoch, raw, midpoints):
    """Prefer all timestamped driver writes. The sampled fallback preserves sequence gaps."""
    sampled = commands(raw,midpoints)
    block = meta.get('step_energy_audit') or {}
    path = folder/'step_energy_writes.csv'
    if not block.get('available') or block.get('write_dropped') != 0 or not path.is_file():
        return sampled, 'sampled applied sequence with unconfirmed gaps excluded'
    with path.open(encoding='utf-8-sig',newline='') as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) != block.get('write_count'):
        return np.full(len(midpoints),np.nan), 'driver write archive count mismatch'
    states = {}
    for r in rows:
        kind = int(r['kind'])
        if kind in (3,5):
            continue  # cancelled/expired before writing
        stamp = relative_ms(int(r['boot_us']),epoch)*.001
        states[stamp] = (float(r['current_ma']) if kind in (1,2,4,6) and int(r['ok']) else np.nan,)
    times, values = series(states,1)
    if len(times):
        i = np.searchsorted(times,midpoints,side='right')-1
        present = i>=0
        sampled[present] = values[i[present],0]
    return sampled,'completed driver-write archive; sampled applied state before first write'


def wheel_field_diagnostics(raw, grid, drive_ma, voltage, meta, command_source):
    """Condition the two field-wheel stages separately on observations at measurement time."""
    pt,values = raw['position']
    finite = np.isfinite(pt) & np.isfinite(values[:,0])
    pt,values = pt[finite],values[finite]
    rt,speed = raw['encoder']
    inside = (rt>=grid[0]) & (rt<=grid[-1])
    rt, observed = rt[inside],speed[inside,0]
    response = dict(model=plant.FIELD_WHEEL_MODEL, time_unit='seconds from RWLOG measurement epoch',
                    command_source=command_source, raw_position_samples=len(pt), speed_register_samples=len(rt),
                    position_method='Signed continuous shaft degrees; linear interpolation at t-10 and t+10 ms; degree difference divided by 0.120 yields rpm at t. Position gaps above 25 ms and unresolved endpoints are excluded.',
                    register_method='80 ms first-order filter of position-derived rpm on a 5 ms grid, evaluated at each actual register read timestamp. Omit first 400 ms after initialisation or a position gap.',
                    drive_method='Each nonoverlapping 100 ms window starts at measured shaft rpm. Integrate accepted current (mA), battery (V), and concurrent body-rate change (deg/s) at 5 ms. Error is observed endpoint minus predicted endpoint in rpm.',
                    groups='command_on/zero use all midpoint commands in the 100 ms window; shaft_still means all position-derived |rpm| <= 20. Groups may overlap.')
    sign = meta.get('wheel_position_to_speed_sign',1)
    body_sign = meta.get('wheel_speed_to_body_sign',-1)
    if len(pt)<2 or sign not in (-1,1):
        return dict(response,status='unavailable',reason='No usable position samples or unknown position-to-speed sign',windows_100ms=[])
    # The driver supplies signed int32 centidegrees. A wrap of its accumulator
    # should not create a speed impulse near the branch cut.
    full_turn = (2**32)*.01
    delta = (np.diff(values[:,0])+full_turn/2) % full_turn-full_turn/2
    position = np.r_[0.,np.cumsum(delta)][:,None]
    v = (interpolate(pt,position,grid+.010,.025)-interpolate(pt,position,grid-.010,.025))[:,0]*sign/.120
    model = plant.FieldWheelRegister()
    filtered = np.full(len(grid),np.nan)
    count = 0
    for i,n in enumerate(v):
        if not np.isfinite(n):
            count = 0
            continue
        model.sample(count,n)
        if count*DT>=.400:
            filtered[i] = model.filtered_rpm
        count += 1
    predicted = interpolate(grid,filtered[:,None],rt,DT+1e-9)[:,0]
    errors = observed-predicted
    rate = interpolate(*raw['shaft_body_rate'],grid,.025)[:,0]
    windows = []
    groups = {k:([],[]) for k in ('all','command_on','command_zero','shaft_still')}
    def error_stats(samples):
        x = np.asarray(samples); x = x[np.isfinite(x)]
        return dict(count=len(x),mae_rpm=q([np.mean(abs(x))]) if len(x) else None,
                    bias_rpm=q([np.mean(x)]) if len(x) else None,p90_abs_rpm=q(abs(x),90))
    width = round(.100/DT)
    for i in range(0,len(grid)-width,width):
        j = i+width
        pick = (rt>=grid[i])&(rt<grid[j])
        sample = errors[pick]
        u,n,b = drive_ma[i:j],v[i:j+1],voltage[i:j]
        names = ['all']
        if np.isfinite(u).all():
            names.append('command_on' if np.any(u!=0.) else 'command_zero')
        if np.isfinite(n).all() and np.max(abs(n))<=20.:
            names.append('shaft_still')
        end = residual = None
        if (body_sign in (-1,1) and np.isfinite(n).all() and np.isfinite(u).all()
                and np.isfinite(b).all() and np.isfinite(rate[i:j+1]).all()):
            end = n[0]
            for command,volts,delta_rate in zip(u,b,np.diff(rate[i:j+1])):
                torque = plant.field_wheel_torque(command,end,volts)
                end += DT*torque/(plant.gait.WHEEL_INERTIA*RPM)-body_sign*delta_rate/6.
            residual = n[-1]-end
        for label in names:
            groups[label][0].extend(sample)
            if residual is not None:
                groups[label][1].append(residual)
        windows.append(dict(start_s=round(grid[i],3),end_s=round(grid[j],3),groups=names[1:],
                            speed_register_reads=int(pick.sum()),register_residual=error_stats(sample),
                            position_end_rpm=q(n[-1:]),predicted_position_end_rpm=q([end]) if end is not None else None,
                            drive_residual_rpm=q([residual]) if residual is not None else None))
    return dict(response,status='evaluated' if np.isfinite(v).any() else 'insufficient_position_coverage',
                position_velocity_slots=int(np.isfinite(v).sum()),position_velocity_rpm_range=[q(v,0),q(v,100)],
                matched_register_reads=int(np.isfinite(errors).sum()), unmatched_register_reads=int(np.sum(~np.isfinite(errors))),
                summary={k:dict(register_residual=error_stats(a),drive_endpoint_residual=error_stats(b)) for k,(a,b) in groups.items()},
                windows_100ms=windows)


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
    frame_time, paired_feet = raw['feet']
    # Both angles in a difference must come from the same camera exposure.
    relative_deg = paired_feet[:,0] - paired_feet[:,1]
    aligned = relative_deg[(frame_time >= -.35) & (frame_time < 0.) & np.isfinite(relative_deg)]
    aligned_deg = np.median(aligned) if len(aligned) >= 3 else None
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
        both = (frame_time >= grid[i]) & (frame_time < grid[j]) & np.isfinite(relative_deg)
        paired_count = int(np.count_nonzero(both))
        lead = None
        if aligned_deg is not None and paired_count >= 4:
            stamps = frame_time[both]
            if np.max(np.diff(np.r_[grid[i], stamps, grid[j]])) <= .075:
                projected = sign * (relative_deg[both] - aligned_deg) * RAD * plant.gait.SOLE_ARM_MM
                lead = q([np.partition(projected, -2)[-2]])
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
                           foot_frames=len(observations), paired_foot_frames=paired_count,
                           relative_foot_lead_proxy_mm=lead, rise_deg=rise, model_rise_deg=pred_rise,
                           rise_residual_deg=round(rise-pred_rise,5) if rise is not None and pred_rise is not None else None,
                           return_deg=q([feet[j,side]-feet[i,side]]), yaw_left_deg=q([yaw[j]-yaw[i]])))
    return result


def small_sway_observation(rows, energy):
    """Separate measured rocking, controller transitions and issued current.

    A gap or an invalid tick breaks the IMU excursion. Count extrema only
    after a 0.6 degree return from a 0.6 degree move, independent of command
    polarity. Neither an extremum nor a timeout is a measured foot contact.
    """
    extrema = timeouts = turns = at_limit = above_start = 0
    previous, direction = None, 0
    ceiling = float(energy['current_limit_mA'])
    launch = float(energy['launch_limit_mA'])
    for row in rows:
        tick = int(row['tick'])
        event = int(row['event']) & 7
        timeouts += event == 4
        turns += event == 1
        if int(row['submit_ok']):
            ma = abs(int(row['submitted_ma']))
            at_limit += ma == ceiling
            above_start += ma > launch
        angle = float(row['angle_rad']) / RAD
        if not np.isfinite(angle):
            previous = None
            continue
        if previous is None or tick != previous + 1:
            low = high = angle
            direction = 0
        previous = tick
        low, high = min(low, angle), max(high, angle)
        if direction <= 0 and angle-low >= .6:
            extrema += direction < 0
            high, direction = angle, 1
        elif direction >= 0 and high-angle >= .6:
            extrema += direction > 0
            low, direction = angle, -1
    return dict(imu_extrema=extrema, imu_hysteresis_deg=.6, timeout_changes=timeouts,
                reversal_changes=turns, submitted_at_ceiling=at_limit,
                submitted_above_launch=above_start, current_limit_mA=ceiling,
                launch_limit_mA=launch, not_measured_steps=True)


def step_observation(folder, meta, raw, log_epoch, run_id=None):
    """Compare stored controller outputs with replay, then match commands by queue sequence."""
    block = meta.get('step_energy_audit')
    result = dict(recorded_firmware=meta.get('diagnostic_build_id'),
                  recorded_decisions='walking_energy archive from this exact firmware' if 'records' in meta.get('walking_energy',{}) else 'unavailable',
                  pc_step_energy_internal_state='unavailable: the StepEnergy decision archive is absent; model internals are not imputed')
    if block is None:
        return result
    layout = step_energy_layout(block)
    if layout is None:
        result['pc_step_energy_internal_state'] = 'unsupported decision archive revision or policy'
        return result
    fields = layout[1]
    grid = block['policy'] in GRID_POLICIES
    # The Python approximation of v5 cannot reconstruct v6 or the grid policies.
    needs_cpp = grid or block['policy'] in (GYRO_WORK_POLICY, GYRO_CADENCE_POLICY)
    shadow = grid and block['revision']==3
    if shadow:
        fields += ('shadow_evaluated','shadow_valid','shadow_used','shadow_delta_ma')
    is_whole = block['policy'] in WHOLE_BODY_POLICIES
    result.update(policy=block['policy'], configuration=block)
    if block.get('available') is False:
        result['pc_step_energy_internal_state'] = 'declared policy; firmware reports no audit was available for this recording'
        return result
    names = ('step_energy_decisions.csv','step_energy_writes.csv')
    if not all((folder/name).is_file() for name in names):
        result['pc_step_energy_internal_state'] = 'declared in firmware; binary decision/write sections were not exported by this decoder'
        return result
    def read(name):
        with (folder/name).open(encoding='utf8', newline='') as stream:
            return list(csv.DictReader(stream))
    decisions, writes = (read(name) for name in names)
    if len(decisions) != block['count'] or len(writes) != block['write_count']:
        raise ValueError('Decoded StepEnergy rows disagree with recorded archive counts')
    epoch = block['epoch_boot_us']
    offset = relative_ms(epoch,log_epoch)/1000.
    seal = relative_ms(block['seal_boot_us'],epoch)/1000.
    by_sequence, success = {}, []
    kinds = {1:'command_write',2:'initialization_zero',3:'expired_before_write',4:'lease_zero',
             5:'cancelled_before_write',6:'current_target_write'}
    write_counts = {}
    for w in writes:
        seq,kind,ok = int(w['sequence']),int(w['kind']),int(w['ok'])
        stamp = relative_ms(int(w['boot_us']),epoch)/1000.
        kind_name = kinds.get(kind,'unrecognized')
        key = kind_name + ('_ok' if ok else '_not_written' if kind in (3,5) else '_failed')
        write_counts[key] = write_counts.get(key,0)+1
        if kind in (1,3,5,6) and seq:
            by_sequence.setdefault(seq,[]).append((stamp,kind,ok,int(w['current_ma'])))
        if ok and kind in (1,2,4,6):
            success.append(stamp)
    success = np.sort(np.array(success,dtype=float))
    measured_t, measured = raw['readback']
    start = block.get('start_sign')
    sink = []
    settings = step_model.TRANSFER_V2 if block['policy'] == STEP_ENERGY_TRANSFER else step_model.FROZEN
    replay = algebra_start = None
    timing_probe = (meta.get('diagnostic_build_id') or '').endswith(('step6-timing1','step6-timing2','step6-footcal1','step6-course1'))
    # The older Python STEP4 model cannot reproduce the grid policy. Keep
    # actual and counterfactual decisions distinct; use C++ for grid replay.
    if not needs_cpp and start in (-1,1) and block.get('period_us')==5000:
        if block['policy'] == ROCKER_WORK_POLICY:
            replay = whole_body.RockerWork(start, sink.append, timing_probe=timing_probe,
                                          uncapped_course=(meta.get('diagnostic_build_id') or '').endswith('step6-course1'))
        elif is_whole:
            policy = whole_body.FIRMWARE if block['policy']==SUPPORT_WORK_POLICY else whole_body.STEP4
            replay = whole_body.EventEnergy(policy,start,sink.append)
            algebra_start = whole_body.EventEnergy(policy,start)
        else:
            replay = step_model.StepEnergy(settings,start,sink.append)
    if replay and all(block.get(s) is not None for s in ('initial_left_rad','initial_right_rad')):
        replay.set_aligned_feet(block['initial_left_rad'],block['initial_right_rad'])
        if algebra_start is not None:
            algebra_start.set_aligned_feet(block['initial_left_rad'],block['initial_right_rad'])
    inspected = []
    sensors_errors, algebra_errors = [], []
    term_errors = {} if needs_cpp else {field:[] for field in fields[6:20]+(fields[-2:] if is_whole else ())}
    discrete_errors = dict.fromkeys(('swing_side','event' if is_whole else 'input_side','torque_limited','rpm_limited'),0)
    validity_disagreements = 0
    accept_counts = {}
    submitted_checks = dict(compared=0,mismatched=0,guarded_zero=0,replay_unavailable=0)
    flags = {name:0 for name in STEP_ENERGY_FLAG_NAMES}
    camera = {}
    for f in meta.get('foot_frames',[]):
        if (run_id is None or f.get('run_id')==run_id) and f.get('frame_valid') and f.get('timestamp_valid'):
            camera.setdefault(f['sequence'],[]).append(f)
    image_checks = {side:dict(source_frames=0, matched=0, unmatched=0, ambiguous=0,
                              capture_disagreement_us=[],angle_disagreement_deg=[]) for side in SIDES}
    checked_frames = {side:set() for side in SIDES}
    for r in decisions:
        for name in flags:
            flags[name] += int(r[name])
        def value(name):
            return float(r[name]) if r.get(name) not in ('',None) else np.nan
        tick, capture = int(r['tick']),int(r['capture_us'])
        bits = int(r['bits'])
        decision = int(r['decision_us'])*1.e-6
        for side in SIDES:
            seq = int(r[f'{side}_sequence'])
            source = seq,capture
            if not seq or capture<0 or source in checked_frames[side]:
                continue
            checked_frames[side].add(source)
            check = image_checks[side]
            check['source_frames'] += 1
            matches = camera.get(seq,[])
            if len(matches) != 1:
                check['ambiguous' if matches else 'unmatched'] += 1
                continue
            check['matched'] += 1
            f = matches[0]
            check['capture_disagreement_us'].append(abs(round(1000.*relative_ms(f['frame_us'],epoch))-capture))
            if f.get(f'{side}_valid') and f.get(f'{side}_deg') is not None and np.isfinite(value(f'{side}_rad')):
                check['angle_disagreement_deg'].append(abs(value(f'{side}_rad')/RAD-f[f'{side}_deg']))
        evaluated, valid = int(r['evaluated']),int(r['valid'])
        predicted = algebra = None
        if evaluated and replay is not None:
            feet = np.array([value('left_rad'),value('right_rad')])
            extra = dict(motion=(value('hip_mm_s'),value('pitch_ahead_rad')),decision_us=int(r['decision_us'])) if is_whole else {}
            predicted = replay.command(tick,capture/5000. if capture>=0 else -1.,value('angle_rad'),value('rate_rad_s'),
                                       value('yaw_right_rad'),value('encoder_rpm'),feet,**extra)
            regenerated_valid = bool(sink)
            validity_disagreements += int(regenerated_valid != bool(valid))
            if valid and regenerated_valid and np.isfinite(value('output_ma')):
                sensors_errors.append(predicted-value('output_ma'))
                replay_row = sink[-1]
                discrete = ([(key,replay_row[key]) for key in discrete_errors] if is_whole else zip(discrete_errors,replay_row[2:6]))
                terms = ([(key,replay_row[key]) for key in term_errors] if is_whole else zip(term_errors,replay_row[12:26]))
                for name, expected in discrete:
                    discrete_errors[name] += int(int(expected)!=int(r[name]))
                for name, expected in terms:
                    if np.isfinite(value(name)):
                        term_errors[name].append(float(expected)-value(name))
            else:
                predicted = None
            sink.clear()
        if valid and evaluated and not needs_cpp:
            work = value('target_mj')-value('energy_mj')+sum(value(k) for k in ('loss_mj','correction_mj','yaw_mj'))
            if block['policy'] == ROCKER_WORK_POLICY:
                work = value('swing_side')*value('commanded_stroke_work_mj')
            elif is_whole:
                work = value('swing_side')*np.clip(work,-min(.55,value('energy_mj')),value('work_cap_mj'))
            else:
                work = (work+value('foot_mj'))*np.cos(value('phase_rad')+settings.lead_s*value('phase_rate_rad_s'))
            unconstrained = .001*work*step_model.CURRENT_LIMIT/(step_model.WORK_ANGLE*step_model.DRIVE_TORQUE)
            limited = np.clip(unconstrained,-step_model.CURRENT_LIMIT,step_model.CURRENT_LIMIT)
            room = step_model.RPM_LIMIT-(1. if limited>=0. else -1.)*value('encoder_rpm')
            algebra = limited*np.clip(room/step_model.TAPER_RPM,0.,1.)
            if is_whole and algebra_start is not None:
                feet = np.array([value('left_rad'),value('right_rad')])
                if algebra_start.aligned_feet is None:
                    algebra_start.set_aligned_feet(*feet)
                if algebra_start.launch_tick is None:
                    algebra_start.launch_tick=tick
                algebra = algebra_start.starting_current(algebra,(tick-algebra_start.launch_tick)*whole_body.DT,value('angle_rad'),value('rate_rad_s'),
                                                         feet-algebra_start.aligned_feet)
            err = algebra-value('output_ma')
            if np.isfinite(err):
                algebra_errors.append(err)
        predicted_submitted = None
        if int(r['submit_called']):
            # FootAging is advisory and SendFailed is raised only AFTER submission.
            # All other guard bits veto the command. lround uses ties away from zero.
            if bits & (1023 & ~((1<<7)|(1<<8))):
                submitted_checks['guarded_zero'] += 1
                predicted_submitted = 0
            elif predicted is not None:
                predicted_submitted = int(np.copysign(np.floor(abs(predicted)+.5),predicted))
            if predicted_submitted is None:
                submitted_checks['replay_unavailable'] += 1
            else:
                submitted_checks['compared'] += 1
                submitted_checks['mismatched'] += int(predicted_submitted != int(r['submitted_ma']))
        request = int(r['request_sequence'])
        wrote = measured_ma = read_lag = actual = None
        if request:
            matches = [w for w in by_sequence.get(request,[]) if decision-1.e-6 <= w[0] <= seal+1.e-6]
            if len(matches)==1:
                wrote, kind, ok, intended = matches[0]
                status = (kinds[kind] if kind in (3,5) else 'driver_accepted' if ok else 'driver_write_failed')
                if status=='driver_accepted':
                    actual = intended
                    if actual != int(r['submitted_ma']):
                        status = 'accepted_current_differs'
                    first_index = np.searchsorted(success,wrote,side='left')
                    next_index = np.searchsorted(success,wrote,side='right')
                    until = success[next_index] if next_index<len(success) else seal
                    # A missing write could have replaced the accepted current before readback.
                    j = np.searchsorted(measured_t,wrote+offset,side='left')
                    if (not block['write_dropped'] and next_index-first_index==1 and
                            j<len(measured_t) and measured_t[j]<until+offset):
                        measured_ma = float(measured[j,0])
                        read_lag = 1000.*(measured_t[j]-wrote-offset)
            else:
                status = 'ambiguous_sequence' if len(matches)>1 else 'no_result_in_retained_writes'
        elif int(r['submit_called']):
            status = 'no_new_sequence' if int(r['submit_ok']) else 'submission_declined'
        else:
            status = 'not_submitted'
        accept_counts[status] = accept_counts.get(status,0)+1
        # Preserve exact double sensor inputs even when clipping masks their errors in the output.
        stored = [(r[name] if name in ('shadow_mode','grid_match') else
                   int(r[name]) if 20<=i<33 else float(r[name])) if r.get(name) not in ('',None) else None
                  for i,name in enumerate(fields)]
        lag = 1000.*(wrote-decision) if wrote is not None else None
        derived = [predicted,algebra,lag,measured_ma,read_lag]
        if is_whole:
            # Power at the measured roll velocity if the requested torque is delivered.
            # Current readback and real displacement are independent measurements.
            power=1000.*step_model.DRIVE_TORQUE/step_model.CURRENT_LIMIT*value('submitted_ma')*value('rate_rad_s')
            derived.append(power if valid and evaluated and int(r['submit_called']) else None)
        if block['policy'] == STEP_ENERGY_TRANSFER:
            mechanical = 500.*(step_model.I_ROLL*value('rate_rad_s')**2 + step_model.STIFFNESS*value('angle_rad')**2)
            derived.extend([mechanical, value('energy_mj')-mechanical] if evaluated and valid else [None,None])
            derived.extend([replay.nominal_half_s, replay.return_work_mj] if predicted is not None else [None,None])
        derived = [round(float(v),6) if v is not None and np.isfinite(v) else None for v in derived]
        inspected.append(stored + [status,actual,predicted_submitted] + derived)
    def errors(a):
        return dict(count=len(a),max_abs_ma=q(abs(np.asarray(a)),100),p95_abs_ma=q(abs(np.asarray(a)),95),
                    above_0_03_ma=int(np.count_nonzero(abs(np.asarray(a))>.03)))
    ticks = np.array([int(r['tick']) for r in decisions],dtype=np.int64)
    diff = np.diff(ticks)
    active = [r for r in decisions if int(r['valid']) and not int(r['fore_aft_guard'])]
    def samples(field):
        return np.array([float(r[field]) for r in active])
    if shadow:
        compared = [r for r in decisions if int(r['shadow_valid']) and int(r['submit_ok'])]
        used = [r for r in compared if int(r['shadow_used'])]
        costs = [int(r['shadow_cost_us']) for r in decisions if int(r['submit_ok'])]
        result['grid_shadow'] = dict(
            applied=False, compared=len(compared),
            live_used=sum(bool(r['grid_target_rad']) for r in decisions),
            bearing_only=sum(r['shadow_mode']=='bearing' for r in used),
            stripe=sum(r['shadow_mode']=='stripe' for r in used),
            changed=sum(int(r['shadow_delta_ma'])!=0 for r in compared),
            max_abs_delta_ma=max((abs(int(r['shadow_delta_ma'])) for r in compared),default=None),
            cost_p95_us=q(costs,95), cost_max_us=max(costs,default=None),
            received=sum(bool(r['grid_rx_us']) for r in decisions),
            ambiguous=sum(r['grid_match']=='ambiguous' for r in decisions))
    energy = meta.get('walking_energy') or {}
    if block['policy'] == CADENCE_POLICY and energy.get('control_math_revision') in (28, 29):
        result['small_sway'] = small_sway_observation(active, energy)
    elif grid or block['policy'] in (ROCKER_WORK_POLICY, GYRO_WORK_POLICY, GYRO_CADENCE_POLICY):
        events = np.array([int(row['event']) for row in active], dtype=int)
        result['stationary_recovery'] = {
            'reserve_ticks': int(np.count_nonzero(events & 8)),
            'return_work_ticks': int(np.count_nonzero(events & 16)),
            'return_left_ticks': int(np.count_nonzero(events & 32)),
            'return_right_ticks': int(np.count_nonzero(((events & 24) != 0) & ((events & 32) == 0))),
            'event_bits': 'low 3 = support event, 8 = wheel reserve, 16 = return work, 32 = return toward left'}
        if block['policy'] in (GRID_WORK_POLICY, GYRO_WORK_POLICY, CADENCE_POLICY, GYRO_CADENCE_POLICY):
            # The old probe and the new work floor use bit 6 in different policies.
            # A floor can simply remove braking. It does not imply a positive command.
            raised = [row for row in active if int(row['event']) & 64]
            result['return_work_floor'] = dict(
                changed_raw=len(raised),
                requested_inward=sum(float(r['requested_ma'])*int(r['swing_side'])>0 for r in raised),
                submitted_inward=sum(int(r['submit_ok']) and int(r['submitted_ma'])*int(r['swing_side'])>0 for r in raised),
                rpm_limited=sum(int(r['rpm_limited']) for r in raised),
                stage='before current and rpm limits, not measured work')
        elif timing_probe and start in (-1,1):
            visits = [0, 0]
            previous_side = start
            groups = []
            first_tick = next((int(r['tick']) for r in decisions if int(r['valid'])), None)
            complete = (not block.get('dropped', 0) and len(ticks) and ticks[0] == 0 and np.all(diff == 1))
            for r in decisions:
                if not int(r['valid']):
                    continue
                side = int(r['swing_side'])
                foot = 0 if side > 0 else 1
                changed = side != previous_side
                if changed:
                    visits[foot] += 1
                    previous_side = side
                if not groups or changed:
                    arm = ('normal','before','after','after','before','normal')[(visits[foot]+foot) % 6]
                    groups.append(dict(side=SIDES[foot], assignment=arm if complete else 'unknown',
                                       start_s=round(offset+int(r['decision_us'])*1.e-6,5),
                                       post_start_ticks=0, marked_ticks=0, peak_output_reduction_ma=0.))
                g = groups[-1]
                g['end_s'] = round(offset+int(r['decision_us'])*1.e-6,5)
                g['post_start_ticks'] += int(int(r['tick'])-first_tick >= 600)
                if int(r['event']) & 64:
                    g['marked_ticks'] += 1
                    g['peak_output_reduction_ma'] = max(g['peak_output_reduction_ma'],
                                                        round(abs(float(r['output_ma']))/9.,3))
            result['timing_probe'] = dict(visits=groups, event_mask=64, fraction_removed=.1,
                        interpretation='Peak reduction is a fixed-state policy output difference before integer submission. Pair marked and normal visits with the next foot lead; actual current and motion can differ.')
    if not is_whole:
        result['longest_heading_lock_s'] = step_model.heading_lock_seconds(samples('tick'),samples('angle_rad'),
                samples('input_side'),samples('requested_ma'),samples('yaw_mj'),samples('work_mj'))
    scheduling = np.array([int(r['decision_us']) for r in decisions])-ticks*block.get('period_us',5000)
    for check in image_checks.values():
        for name in ('capture_disagreement_us','angle_disagreement_deg'):
            values=check[name]
            check[name]=dict(count=len(values),median=q(values),max=q(values,100))
    result.update(pc_step_energy_internal_state='recorded policy decisions' if flags['valid'] else 'declared; no valid control decision was recorded',
                  recorded_decisions='binary StepEnergy audit from this recording',
                  decision_rows=len(decisions),write_rows=len(writes), flag_bits=list(STEP_ENERGY_FLAG_NAMES),
                  flags=flags,write_outcomes=write_counts,
                  independent_camera_frame_check=image_checks,
                  tick_timing=dict(first_tick=int(ticks[0]) if len(ticks) else None,last_tick=int(ticks[-1]) if len(ticks) else None,
                                   internal_missing_ticks=int(np.maximum(0,diff-1).sum()),duplicate_or_out_of_order=int((diff<=0).sum()),
                                   decision_after_slot_us_median=q(scheduling),decision_after_slot_us_p95=q(scheduling,95)),
                  command_outcomes=accept_counts,validity_disagreements=validity_disagreements,
                  integer_submission_replay=submitted_checks,
                  sensor_replay=errors(sensors_errors),work_reconstruction=errors(algebra_errors),
                  replay_discrete_disagreements=discrete_errors,
                  replay_term_errors={k:dict(count=len(v),max_abs=max(map(abs,v)) if v else None) for k,v in term_errors.items()},
                  decision_columns=list(fields)+['write_outcome','driver_accepted_ma','sensor_replay_submitted_ma','sensor_replay_ma',
                                    'reconstructed_from_work_ma','write_latency_ms','first_fresh_readback_ma','readback_after_write_ms']+
                                   (['mechanical_roll_energy_mj','outward_work_margin_mj','replayed_nominal_half_s','replayed_return_work_mj']
                                    if block['policy']==STEP_ENERGY_TRANSFER else ['commanded_body_power_mW'] if is_whole else []),
                  decisions=inspected, driver_write_columns=list(STEP_ENERGY_WRITE_FIELDS),
                  driver_writes=[[int(w[n]) for n in STEP_ENERGY_WRITE_FIELDS] for w in writes],
                  signals=dict(output_ma='Signed policy output before hardware submission. Only meaningful for evaluated, valid decisions.',
                               submitted_ma='Integer command offered to the motor interface when submit_called.',
                               applied_ma='Last driver-accepted current snapshot taken before this decision.',
                               first_fresh_readback_ma='First independent fresh motor reading after this accepted write and before its next successful replacement or sealing. Missing associations remain null.'))
    return result


def diagnose(folder, cad, integrity, floor_track=None, floor_anchors=None):
    driver_readbacks = {}
    header, meta, rows, epoch, origin = clock_and_rows(folder,driver_readbacks)
    # Driver outcomes continue into END_SYNC. The mechanical summaries below use RUN samples.
    io = dict(readback=series({relative_ms(t,epoch)*.001:v for t,v in driver_readbacks.items()},1))
    if not rows:
        return dict(run_start_us=header['run_start_us'], integrity=integrity, observation_status=origin,
                    field_wheel_observation=dict(status='unavailable',reason='no onboard measurement samples',windows_100ms=[]),
                    floor_observation=dict(status='unobserved',reason='no onboard measurement samples for synchronization'),
                    controller_observation=step_observation(folder,meta,io,epoch,header['run_id']))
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
    field_ma, field_source = field_commands(folder,meta,epoch,raw,grid+.5*DT)
    field_wheel = wheel_field_diagnostics(raw,grid,field_ma,voltage,meta,field_source)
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
                                    gyro_heading=(times,heading[:,0]) if len(times)>=2 else None,
                                    measured_halves=halves)
    controller = step_observation(folder,meta,io,epoch,header['run_id'])
    for visit in controller.get('timing_probe',{}).get('visits',[]):
        matches = [h for h in halves if h['expected_swing']==visit['side'] and
                   visit['start_s']<=h['start_s']<=visit['end_s']]
        visit['central_crossing_s'] = matches[0]['start_s'] if len(matches)==1 else None
        visit['relative_foot_lead_proxy_mm'] = matches[0]['relative_foot_lead_proxy_mm'] if len(matches)==1 else None
    return dict(run_id=header['run_id'], run_start_us=header['run_start_us'], firmware=meta.get('diagnostic_build_id'),
                format=header['format_version'], integrity=integrity, clock_origin=origin, terminal=meta.get('terminal_state'),
                controller_observation=controller,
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
                field_wheel_observation=field_wheel,
                interpretation={'residual':'Measured minus conditional model, over non-overlapping 100 ms. The encoder comparison reports the historical drive response and the same drive with the nominal PC wheel-speed limit. Driven denotes nonzero applied command in this or the preceding window. Unknown command sequences are masked and wheel-memory estimates recover after 0.5 s.',
                                'actuation':'Applied command means accepted by the driver interface. Current readback is a separate electrical observation. Wheel work is inferred from rotor angular momentum and gyro with provisional inertia/sign.',
                                'feet':'Excursions use the valid raw image timestamps of each foot independently. Frame time is the camera-driver timestamp. Periodic held/estimated angles are used only for the cadence counters.',
                                'relative_foot_lead_proxy_mm':'Second largest signed swing-minus-opposite angle in the half-cycle, relative to the aligned pre-start stance, times the CAD hinge-to-marker arm. An onboard approximation of relative fore-aft marker position, not ground travel or contact. Null without baseline or paired camera coverage.',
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
