"""Compare relative foot-marker travel and yaw over matched roll-return intervals.

Run with the simulator interpreter, an output JSON path and decoded trial
folders prepared for support_marker_replay.py. Every plant is shared across
trials. Measured-heading replays are diagnostic controls, never predictions.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import itertools
import json
from pathlib import Path

import numpy as np

import support_marker_replay as support


def change(t, series, start, end):
    return float(np.diff(np.interp([start, end], t, series))[0])


def footprint(t, xy, heading, start, end):
    relative = xy['left'] - xy['right']
    midpoint = (xy['left'] + xy['right']) * .5
    angle = np.interp(start, t, heading)
    return {key: support.displacement(t, series, start, end, angle)
            for key, series in [('relative', relative), ('midpoint', midpoint)]}


def observed(folder, markers, soles):
    td, _, _, yaw = support.replay.drive_and_heading(folder/'decoded')
    ti, roll, *_ = support.replay.recorded_motion(folder/'decoded', sensor_time=True)
    events = json.loads((folder/f'walk-{folder.name}.json').read_bytes())['half_cycles']
    windows = []
    for event in events:
        start, end = event['start_s'], event['end_s']
        if start < 3 or end > 12:
            continue
        mask = (ti >= start) & (ti <= end)
        peak = float(ti[mask][np.argmax(abs(roll[mask]))])
        if start < peak < end:
            windows.append(dict(swing=event['expected_swing'], start=start, peak=peak, end=end,
                                gyro_deg=np.rad2deg(change(td, yaw, peak, end)), video={}))
    for name, args in [('nominal', (145,)), ('early', (145, -.015)), ('late', (145, .015)),
                       ('dim', (125,)), ('bright', (165,))]:
        t, xy, hd, rotations, _, _, torso = support.capture(folder, markers, soles, *args)
        # A known rotation and the two CAD marker locations determine their
        # relative vector without any assumption about which foot is planted.
        co, si = np.cos(hd), np.sin(hd)
        rigid = {}
        for side, marker in markers.items():
            v = marker @ rotations[side]
            rigid[side] = np.c_[-co*v[:, 0]-si*v[:, 1], si*v[:, 0]-co*v[:, 1]]
        for row in windows:
            start, end = row['peak'], row['end']
            if support.bracket(t, start, end):
                row['video'][name] = dict(**footprint(t, xy, hd, start, end),
                                          torso_deg=change(t, torso['nominal'], start, end),
                                          rigid_relative=footprint(t, rigid, hd, start, end)['relative'])
    return [row for row in windows if 'nominal' in row['video']]


def net_yaw(t, yaw):
    # Fixed sample grid gives the same weighting at different sensor rates.
    late = np.interp(np.linspace(11, 12, 201), t, yaw)
    early = np.interp(np.linspace(2, 3, 201), t, yaw)
    return float(np.rad2deg(np.mean(late - early)))


def handoff(t, advantage, start, end, threshold, hold=.040):
    """First sustained new support after sustained old support; positive is new.

    Timestamps mark the first qualifying sample. Unknown/dual support breaks
    a dwell. An image gap may not count towards dwell time.
    """
    previous = 0
    onset = None
    had_old = False
    for i in range(np.searchsorted(t, start), np.searchsorted(t, end, side='right')):
        value = advantage[i]
        state = 1 if value >= threshold else -1 if value <= -threshold else 0
        if previous != state or onset is None or (i and t[i]-t[i-1] > .10):
            onset = t[i]
        if state and t[i]-onset >= hold-1e-9:
            if state == -1:
                had_old = True
            elif had_old:
                return float(onset)
        previous = state
    return None


def rolling_midpoint(heading, rotations, clouds, markers, soles):
    """Floor trajectory if the lowest sole material point rolls without slip.

    The active point can change every frame. Subtract its rigid displacement
    over that frame, using the same material point at both ends.
    """
    co, si = np.cos(heading), np.sin(heading)
    axes = np.stack((-co, si, -si, -co), axis=1).reshape(-1, 2, 2)
    rotation = {s: r[:, :, :2] @ axes for s, r in rotations.items()}
    relative_midpoint = sum(markers[s] @ r for s, r in rotation.items()) / 2
    corrections = {key: np.zeros((len(heading)-1, 2)) for key in ('lowest', 'front', 'rear')}
    gaps = {edge: np.zeros(len(heading)-1) for edge in ('front', 'rear')}
    edges = {s: dict(front=p[:, 1].min(), rear=p[:, 1].max()) for s, p in soles.items()}
    for i in range(len(heading)-1):
        heights = {s: (z[:, i]+z[:, i+1])*.5 for s, z in clouds.items()}
        lowest = min(z.min() for z in heights.values())
        candidates = {k: [] for k in corrections}
        heights_above = {k: [] for k in gaps}
        for s, z in heights.items():
            indices = np.flatnonzero(z <= lowest + 1e-6)
            if len(indices):
                point = soles[s][indices].mean(axis=0)
                dr = rotation[s][i+1]-rotation[s][i]
                candidates['lowest'].append(point @ dr)
                for edge, y in edges[s].items():
                    endpoint = point.copy()
                    endpoint[1] = y
                    candidates[edge].append(endpoint @ dr)
                    heights_above[edge].append((y-point[1]) * (
                        rotations[s][i, 1, 2] + rotations[s][i+1, 1, 2])*.5)
        for key, values in candidates.items():
            corrections[key][i] = np.mean(values, axis=0)
        for key, values in heights_above.items():
            gaps[key][i] = np.mean(values)
    travel = np.diff(relative_midpoint, axis=0)
    tracks = {k: np.vstack((np.zeros(2), np.cumsum(travel-v, axis=0))) for k, v in corrections.items()}
    return tracks, gaps


def transfer_windows(folder, windows, markers, soles):
    t, _, hd, rotations, clouds, _, _ = support.capture(folder, markers, soles, 145)
    rolling, gaps = rolling_midpoint(hd, rotations, clouds, markers, soles)
    for row in windows:
        if support.bracket(t, row['peak'], row['end']):
            start, end = row['peak'], row['end']
            row['rolling'] = {k: support.displacement(t, track, start, end, np.interp(start, t, hd))
                              for k, track in rolling.items()}
            overlap = np.maximum(0., np.minimum(t[1:], end)-np.maximum(t[:-1], start))
            row['edge_clearance_mm'] = {k: float(overlap @ v/(end-start)) for k, v in gaps.items()}
    # Positive when the left sole is geometrically lower. Either foot could
    # share load near equality, even when the geometry chooses a lower foot.
    gap = clouds['right'].min(axis=0) - clouds['left'].min(axis=0)
    for row, following in zip(windows, windows[1:]):
        if following['swing'] == row['swing'] or following['start'] != row['end']:
            continue
        lo, hi = row['peak'], following['peak']
        if not support.bracket(t, lo, hi):
            continue
        signed = gap if row['swing'] == 'left' else -gap
        row['next_peak'] = hi
        row['geometric_switch_s'] = {str(v): handoff(t, signed, lo, hi, v) for v in (.15, .30, .50)}
        # A differential floor-height offset directly shifts the vertical gap.
        # This bounds sensitivity of the proxy; it is not a force measurement.
        sign = 1 if row['swing'] == 'left' else -1
        row['height_sensitivity_s'] = {str(v): handoff(t, signed+sign*v, lo, hi, .30)
                                       for v in (-.50, 0., .50)}


def rolling_validation(field):
    """Fit one longitudinal coordinate on the other trials; score lateral travel in mm."""
    arrays = {}
    for run, data in field.items():
        rows = [w for w in data['steps'] if 'rolling' in w]
        if rows:
            arrays[run] = np.array([[w['video']['nominal']['midpoint']['left_mm'],
                                     *(w['rolling'][k]['left_mm'] for k in ('front', 'rear', 'lowest'))]
                                    for w in rows])
    result = {}
    for run, values in arrays.items():
        others = [v for k, v in arrays.items() if k != run]
        if not others:
            continue
        actual, front, rear, _ = np.concatenate(others).T
        span = rear-front
        if span @ span < 1e-9:
            continue
        fraction = float(np.clip(span @ (actual-front)/(span @ span), 0., 1.))
        actual, front, rear, low = values.T
        prediction = front + fraction*(rear-front)
        result[run] = dict(count=len(values), rear_fraction=fraction,
                           lateral_mae_mm=float(np.mean(abs(prediction-actual))),
                           lowest_mae_mm=float(np.mean(abs(low-actual))),
                           stationary_mae_mm=float(np.mean(abs(actual))))
    return result


def onboard_midpoint(folder, windows, markers, soles):
    """Replay only onboard IMU/foot logs and CAD for a fixed 8 mm virtual pivot.

    The initial heading is arbitrary. Evaluate each return in its own starting
    frame. External camera coordinates are used only for subsequent scoring.
    """
    ti, roll, pitch, _, t, feet = support.replay.recorded_motion(folder/'decoded', sensor_time=True)
    td, _, _, yaw = support.replay.drive_and_heading(folder/'decoded')
    if not windows:
        return
    valid = (t >= max(ti[0], td[0])) & (t <= min(max(w['end'] for w in windows)+.2, ti[-1], td[-1]))
    t, feet = t[valid], feet[valid]
    heading = -np.interp(t, td, yaw)
    angles = np.rad2deg(np.interp(t, ti, pitch)[:, None] - feet)
    lean = np.rad2deg(np.interp(t, ti, roll))
    rotations = {s: np.array([support.rotate(np.eye(3), a, b) for a, b in zip(angles[:, i], lean)])
                 for i, s in enumerate(('left', 'right'))}
    clouds = {s: soles[s] @ rotation[:, :, 2].T for s, rotation in rotations.items()}
    tracks, _ = rolling_midpoint(heading, rotations, clouds, markers, soles)
    fixed = tracks['rear'] + (8./55.)*(tracks['front']-tracks['rear'])
    for w in windows:
        lo, hi = w['peak'], w['end']
        if support.bracket(t, lo, hi):
            angle = np.interp(lo, t, heading)
            w['onboard_8mm'] = support.displacement(t, fixed, lo, hi, angle)
            w['onboard_lowest'] = support.displacement(t, tracks['lowest'], lo, hi, angle)


def simulate(job):
    return simulate_case(*job)


def simulate_case(folder, windows, mu, height, com, contrast, constrained,
             roll_offset=support.replay.NOMINAL.geometry_offset_deg,
             pitch=support.replay.NOMINAL.pitch_deg, heel=support.replay.NOMINAL.right_heel_relief_mm,
             retreat=0.):
    cad = support.replay.sim.gait.plant.SOURCE
    markers, _ = support.marker_geometry(cad)
    machine = replace(support.replay.NOMINAL, sole_height_difference_mm=height, lateral_com_mm=com,
                      geometry_offset_deg=roll_offset, pitch_deg=pitch, right_heel_relief_mm=heel,
                      rear_contact_retreat_mm=retreat)
    def tread(model, _data, time):
        if time == 0 and contrast:
            # Both soles override the floor for this equal-priority contact.
            model.geom_friction[0, 0] = 0.
            for side, value in [('left', mu-contrast), ('right', mu+contrast)]:
                model.geom_friction[model.geom_bodyid == model.body(side).id, 0] = value

    trace = support.model_trace(folder, markers, cad, sliding_friction=mu, machine=machine,
                                measured_heading=constrained, capture=tread)
    t, yaw = trace[:, 0], trace[:, 3]
    if t[0] > 2 or t[-1] < 12:
        raise ValueError(f'Incomplete replay for {folder.name} at {mu}, {height}, {com}')
    xy = {side: np.c_[-trace[:, i+2], trace[:, i]] for side, i in [('left', 8), ('right', 9)]}
    steps = [dict(**footprint(t, xy, -yaw, w['peak'], w['end']),
                  yaw_deg=np.rad2deg(change(t, yaw, w['peak'], w['end']))) for w in windows]
    if any('next_peak' in w for w in windows):
        total = trace[:, 6] + trace[:, 7]
        balance = np.divide(trace[:, 6]-trace[:, 7], total, out=np.zeros_like(total),
                            where=total > .5*support.replay.sim.gait.WEIGHT)
        for row, w in zip(steps, windows):
            if 'next_peak' in w:
                signed = balance if w['swing'] == 'left' else -balance
                row['load_switch_s'] = handoff(t, signed, w['peak'], w['next_peak'], .20)
                at_zero = np.interp(w['end'], t, total)
                new_load = trace[:, 6 if w['swing'] == 'left' else 7]
                row['new_load_share_at_roll_zero'] = (
                    float(np.interp(w['end'], t, new_load)/at_zero)
                    if at_zero > .5*support.replay.sim.gait.WEIGHT else None)
    return dict(run=folder.name, mu=mu, right_mu_offset=contrast, height_mm=height, com_mm=com,
                roll_offset_deg=roll_offset, pitch_deg=pitch, right_heel_relief_mm=heel,
                rear_contact_retreat_mm=retreat, imposed_yaw=constrained,
                net_yaw_right_deg=net_yaw(t, yaw), steps=steps)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('output', type=Path)
    p.add_argument('runs', type=Path, nargs='+')
    p.add_argument('--workers', type=int, default=4)
    group = p.add_mutually_exclusive_group()
    group.add_argument('--neighborhood', action='store_true',
                   help='check the paired-sign case at nearby heights and tread friction contrasts')
    group.add_argument('--transfer', action='store_true',
                       help='compare geometric handoffs and free-yaw load transfers with a common roll datum')
    group.add_argument('--sole-profile', action='store_true',
                       help='test fore/aft pose datum and rear contact relief at common moderate grip')
    group.add_argument('--rear-contact', action='store_true',
                       help='test whether a shorter effective contact surface explains both real runs')
    group.add_argument('--fixed-check', action='store_true',
                       help='evaluate the fixed 8 mm kinematic prediction and two predefined plants on other runs')
    args = p.parse_args()
    markers, soles = support.marker_geometry(support.replay.sim.gait.plant.SOURCE)
    field = {}
    jobs = []
    for folder in args.runs:
        windows = observed(folder, markers, soles)
        t, _, _, yaw = support.replay.drive_and_heading(folder/'decoded')
        field[folder.name] = dict(steps=windows, net_yaw_right_deg=net_yaw(t, yaw))
        if args.transfer or args.sole_profile or args.rear_contact or args.fixed_check:
            transfer_windows(folder, windows, markers, soles)
        if args.fixed_check:
            onboard_midpoint(folder, windows, markers, soles)
            for w in windows:
                rolling = w['rolling']
                a, b = rolling['front']['left_mm'], rolling['rear']['left_mm']
                # CAD edges are at -28 and +27 mm on both feet.
                w['fixed_8mm_left_mm'] = b+(8./55.)*(a-b)
            for retreat in (0., 8.):
                jobs.append((folder, windows, .65, 0., 0., 0., False, 0., .4, .4, retreat))
            continue
        if args.rear_contact:
            for mu, height, offset, retreat in itertools.product((.35, .65), (-.5, 0.), (-2., 0.), (0., 4., 8., 12.)):
                jobs.append((folder, windows, mu, height, 0., 0., False, offset, .4, .4, retreat))
            continue
        if args.sole_profile:
            for height, pitch, heel in itertools.product((-.5, 0., .5), (-.8, .4, 1.6), (0., .4, .8)):
                jobs.append((folder, windows, .50, height, 0., 0., False, 0., pitch, heel))
            continue
        if args.transfer:
            for mu, height, offset in itertools.product((.35, .65), (-.5, 0., .5), (-2., 0., 2.)):
                jobs.append((folder, windows, mu, height, 0., 0., False, offset))
            jobs.extend((folder, windows, .15, h, 0., contrast, False, -2.)
                        for h, contrast in [(0., 0.), (-1., .075)])
            continue
        if args.neighborhood:
            for height, contrast in itertools.product((-1.15, -1., -.85), (.06, .075, .09)):
                jobs.append((folder, windows, .15, height, 0., contrast, False))
            for mu, com in [(.125, 0.), (.175, 0.), (.15, -2.), (.15, 2.)]:
                jobs.append((folder, windows, mu, -1., com, .075, False))
            continue
        for mu, height, com in itertools.product((.15, .35), (-.5, 0., .5), (-2., 0., 2.)):
            jobs.append((folder, windows, mu, height, com, 0., False))
        for mu, height, contrast in itertools.product((.15, .35), (-1., 0., 1.), (-.075, 0., .075)):
            if contrast or height:  # The central symmetric case is already present.
                jobs.append((folder, windows, mu, height, 0., contrast, False))
        jobs.append((folder, windows, .15, 0., 0., 0., True))
    with ProcessPoolExecutor(args.workers) as pool:
        simulations = list(pool.map(simulate, jobs))
    report = dict(field=field, sims=simulations)
    if args.transfer or args.sole_profile or args.rear_contact:
        report['rolling_validation'] = rolling_validation(field)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False),
                           encoding='utf8')
