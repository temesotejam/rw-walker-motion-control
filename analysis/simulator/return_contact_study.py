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
            windows.append(dict(swing=event['expected_swing'], peak=peak, end=end,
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


def simulate(job):
    folder, windows, mu, height, com, contrast, constrained = job
    cad = support.replay.sim.gait.plant.SOURCE
    markers, _ = support.marker_geometry(cad)
    machine = replace(support.replay.NOMINAL, sole_height_difference_mm=height, lateral_com_mm=com)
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
    return dict(run=folder.name, mu=mu, right_mu_offset=contrast, height_mm=height, com_mm=com, imposed_yaw=constrained,
                net_yaw_right_deg=net_yaw(t, yaw), steps=steps)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('output', type=Path)
    p.add_argument('runs', type=Path, nargs='+')
    p.add_argument('--workers', type=int, default=4)
    p.add_argument('--neighborhood', action='store_true',
                   help='check the paired-sign case at nearby heights and tread friction contrasts')
    args = p.parse_args()
    markers, soles = support.marker_geometry(support.replay.sim.gait.plant.SOURCE)
    field = {}
    jobs = []
    for folder in args.runs:
        windows = observed(folder, markers, soles)
        t, _, _, yaw = support.replay.drive_and_heading(folder/'decoded')
        field[folder.name] = dict(steps=windows, net_yaw_right_deg=net_yaw(t, yaw))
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
    args.output.write_text(json.dumps(dict(field=field, sims=simulations), indent=2, allow_nan=False),
                           encoding='utf8')
