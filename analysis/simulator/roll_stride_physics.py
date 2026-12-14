"""Predict the foot motion of two passive legs at a specified *body* roll.

Use the supplied GLB and a level plane. Drive only the roll joint. The hip is
free to translate in all three directions, and the two leg hinges have no
actuators. Pitch is fixed for each scenario. A straight-gait calculation holds
yaw fixed; the sweep also releases yaw. The ideal roll torque isolates the
achieved amplitude from motor authority. The optional IMU replay uses camera
angles and video floor displacements only to choose and score physical parameters.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from functools import partial
import json
import math
from pathlib import Path
import sys
from xml.etree.ElementTree import Element, SubElement, tostring

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'measurement'))
from analyze_energy_neutral_v14 import SOURCE, load_feet, reconstruct_sole_arcs
from replay_video_pose import load_meshes

MASS = .1997
GRAVITY = 9.80665
PARTS = {'right': (0, 5, 6, 10), 'left': (1, 4, 7, 12)}


def mass_properties(meshes):
    """Volume, centre and inertia/mass about COM for closed uniform-density solids (SI)."""
    total = 0.
    first = np.zeros(3)
    second = np.zeros((3, 3))
    for vertices, triangles in meshes:
        a, b, c = (vertices[triangles] * .001).transpose(1, 0, 2)
        volume = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6
        if volume.sum() <= 0:
            raise ValueError('Expected outward-oriented CAD triangles')
        u = a + b + c
        total += volume.sum()
        first += volume @ u / 4
        for v in (a, b, c, u):
            second += v.T @ (volume[:, None] * v) / 20
    center = first / total
    covariance = second / total - np.outer(center, center)
    inertia = np.eye(3) * covariance.trace() - covariance
    if np.linalg.eigvalsh(inertia).min() <= 0:
        raise ValueError('Invalid inertia tensor')
    return total, center, inertia


def read_cad(cad):
    feet, hip, sha = load_feet(cad)
    arcs = reconstruct_sole_arcs(feet)[1]
    meshes = {idx: (p, tri) for idx, p, tri in load_meshes(cad, hip)}
    groups = {name: mass_properties([meshes[i] for i in ids]) for name, ids in PARTS.items()}
    body_ids = sorted(set(meshes) - set(PARTS['right'] + PARTS['left']))
    groups['body'] = mass_properties([meshes[i] for i in body_ids])
    return groups, arcs, sha


def vec(values):
    return ' '.join(f'{x:.12g}' for x in values)


def support_share(roll, rate, earlier_rate, feet, pitch, rate_interval_s=.040):
    """Estimate the right fraction of total normal force from timestamped onboard angles (rad).

    Small-roll operating range of the measured walker. The CAD contact points
    are in mm. Coefficients were calibrated to simulated loads under recorded
    IMU motion; the physical walker has no load cells.
    """
    if not all(math.isfinite(v) for v in (roll, rate, earlier_rate, *feet, pitch, rate_interval_s)) or rate_interval_s <= 0.:
        raise ValueError('support estimation requires finite angles and a positive gyro interval')
    phi = roll-math.radians(1.)
    sp, cp = math.sin(phi), math.cos(phi)

    def sole(leg, centre, inner, outer):
        sa, ca = math.sin(pitch-leg), math.cos(pitch-leg)
        x = max(inner, min(outer, centre+150.*sp/math.hypot(sp, cp*ca)))
        z = 67.09089-math.sqrt(150.**2-(x-centre)**2)
        rotated_z = ca*z+sa*(-28. if sa >= 0. else 27.)
        return cp*x+sp*rotated_z, -sp*x+cp*rotated_z

    xl, hl = sole(feet[0], -1., -46., -6.)
    xr, hr = sole(feet[1], 1., 6., 46.)
    width = xr-xl
    centre = ((120.-82.82576)*sp-.5*(xl+xr))/width
    closing_mm_s = width*rate
    angular_acceleration = (rate-earlier_rate)/rate_interval_s
    # Effective roll inertia about the mass centre, fitted on the older runs.
    effective_inertia = .4285714285714286*(.004-MASS*.120**2)
    share = (.28107526881720435+1.1923502304147466*centre+.13548387096774195*(hl-hr)
             +.05335176651305684*closing_mm_s-effective_inertia*angular_acceleration/(MASS*GRAVITY*width*.001))
    return max(0., min(1., share))


def inertial(body, mass, center, unit_inertia):
    tensor = mass * unit_inertia
    SubElement(body, 'inertial', mass=str(mass), pos=vec(center),
               fullinertia=vec(tensor[(0, 1, 2, 0, 0, 1), (0, 1, 2, 1, 2, 2)]))


def clearance_geometry(arcs, amplitude, side):
    """Aligned feet, level torso in pitch. Hold hip/stance at peak roll, advance the free leg."""
    roll = math.radians(amplitude if side == 'left' else -amplitude)
    other = 'right' if side == 'left' else 'left'

    def bottom(arc, foot_deg):
        a = -math.radians(foot_deg)
        cx, cz, r = arc['center_x_mm'], arc['center_z_mm'], arc['radius_mm']
        x_min, x_max = (arc['profile_points_mm'][i][0] for i in (0, -1))
        x = np.clip(cx + r * math.sin(roll) / math.hypot(math.sin(roll), math.cos(roll)*math.cos(a)), x_min, x_max)
        z = cz - math.sqrt(r*r-(x-cx)**2)
        y = arc['y_extrema_mm'][0 if a >= 0 else 1]
        return -math.sin(roll)*x + math.cos(roll)*(math.sin(a)*y+math.cos(a)*z)

    stance_z = bottom(arcs[other], 0.)
    arc = arcs[side]
    gap = bottom(arc, 0.)-stance_z
    angles = np.linspace(0., 30., 601)
    gaps = np.array([bottom(arc, a)-stance_z for a in angles])
    hits = np.flatnonzero((gaps[1:] <= 0) & (gaps[:-1] > 0))
    hit = None
    if gap <= 1e-7:
        hit = 0.
    elif len(hits):
        j = hits[0]
        hit = float(angles[j] + (angles[j+1]-angles[j])*gaps[j]/(gaps[j]-gaps[j+1]))
    travel = None
    if hit is not None:
        # Longitudinal centre at the cross-section that touches the floor with aligned feet.
        x_min, x_max = (arc['profile_points_mm'][i][0] for i in (0, -1))
        x = np.clip(arc['center_x_mm']+arc['radius_mm']*math.sin(roll), x_min, x_max)
        z = arc['center_z_mm']-math.sqrt(arc['radius_mm']**2-(x-arc['center_x_mm'])**2)
        y = np.mean(arc['y_extrema_mm'])
        a = math.radians(hit)
        travel = float(y*(1-math.cos(a))-z*math.sin(a))
    return dict(roll_deg=amplitude, swing=side, clearance_mm=gap, first_touch_deg=hit,
                centre_advance_at_fixed_hip_mm=travel)


def build(groups, arcs, dt, stations, mu, pitch, drag, foot_mass_scale, cg_height_mm, free_yaw, left_loss_nm,
          right_loss_nm=0., right_heel_relief_mm=0., free_pitch=False, sagittal_com_mm=0., rear_clearance_deg=None,
          sole_contact_time_s=.003, forward_stop_deg=None, lateral_com_mm=0., sole_height_difference_mm=0.,
          rear_contact_retreat_mm=0., *, total_mass_kg=None, hip_height_mm=None):
    mass = MASS if total_mass_kg is None else total_mass_kg
    # Preserve the legacy initial clearance and its CAD height datum for old runs.
    hip_height = .08282576 if hip_height_mm is None else .001*hip_height_mm
    if not (math.isfinite(mass) and mass > 0. and math.isfinite(hip_height) and hip_height > 0.):
        raise ValueError('Invalid mass or hip height')
    if not math.isfinite(sole_contact_time_s) or sole_contact_time_s <= 0.:
        raise ValueError('Sole contact response time must be positive')
    if rear_clearance_deg is not None and (not math.isfinite(rear_clearance_deg) or rear_clearance_deg < 0.):
        raise ValueError('Backward foot clearance must be nonnegative')
    if forward_stop_deg is not None and (not math.isfinite(forward_stop_deg) or forward_stop_deg <= 0.):
        raise ValueError('Forward mechanical foot stop must be positive')
    root = Element('mujoco', model='CAD passive legs on a flat floor')
    SubElement(root, 'compiler', angle='degree', inertiafromgeom='false')
    SubElement(root, 'option', timestep=str(dt), gravity=f'0 0 {-GRAVITY}',
               integrator='implicitfast', cone='elliptic', iterations='60', tolerance='1e-11')
    default = SubElement(root, 'default')
    if free_pitch:
        # Near-zero bearing speed needs a static-friction constraint. The
        # default soft constraint lets an unpowered inverted torso creep.
        SubElement(default, 'joint', solreffriction='0.003 1', solimpfriction='0.999 0.9999 0.0001')
    SubElement(default, 'geom', solref=f'{sole_contact_time_s} 1', solimp='0.97 0.995 0.00015',
               friction=f'{mu} 0 0', condim='3')
    world = SubElement(root, 'worldbody')
    SubElement(world, 'geom', name='floor', type='plane', size='1 1 .1', contype='1', conaffinity='2')
    base = SubElement(world, 'body', name='hip', pos='0 0 .083' if hip_height_mm is None else f'0 0 {hip_height}')
    for name, axis in [('lateral', '1 0 0'), ('sagittal', '0 1 0'), ('vertical', '0 0 1')]:
        SubElement(base, 'joint', name=name, type='slide', axis=axis)
    if free_yaw:
        SubElement(base, 'joint', name='heading', axis='0 0 1')
    SubElement(base, 'joint', name='roll', axis='0 1 0')
    # The older roll-only experiments prescribe this pitch. A passive hinge
    # permits ground reaction and leg inertia to rotate the torso in pitch.
    if free_pitch:
        SubElement(base, 'joint', name='body_pitch', axis='1 0 0')
    body = SubElement(base, 'body', name='torso', euler=f'{pitch} 0 0')
    volumes = sum(v[0] for v in groups.values())
    leg_mass = {s: mass * groups[s][0] / volumes * foot_mass_scale for s in PARTS}
    torso_mass = mass - sum(leg_mass.values())
    cg_height = cg_height_mm*.001 - hip_height
    torso_center = (mass * np.array([lateral_com_mm*.001, sagittal_com_mm*.001, cg_height]) -
                    sum(leg_mass[s] * groups[s][1] for s in PARTS)) / torso_mass
    inertial(body, torso_mass, torso_center, groups['body'][2])
    for side in PARTS:
        leg = SubElement(body, 'body', name=side)
        # Positive hinge motion swings the foot forward. Only the plant receives the stop.
        limits = {}
        if rear_clearance_deg is not None or forward_stop_deg is not None:
            lower = -rear_clearance_deg if rear_clearance_deg is not None else -1e9
            upper = forward_stop_deg if forward_stop_deg is not None else 1e9
            limits = dict(limited='true', range=f'{lower} {upper}',
                          solreflimit='.003 1', solimplimit='.97 .995 .00015')
        SubElement(leg, 'joint', name=side+'_foot', axis='-1 0 0', damping=str(drag),
                   frictionloss=str(left_loss_nm if side=='left' else right_loss_nm), **limits)
        inertial(leg, leg_mass[side], groups[side][1], groups[side][2])
        arc = arcs[side]
        (xmin, _), *_, (xmax, _) = arc['profile_points_mm']
        cx, cz, r = arc['center_x_mm'], arc['center_z_mm'], arc['radius_mm']
        # Small spherical contacts along both longitudinal edges approximate
        # the continuous cylindrical sole. Keep the reference skin on the CAD arc.
        pad = .25  # mm
        front, rear = arc['y_extrema_mm']
        if not 0. <= rear_contact_retreat_mm < rear-front:
            raise ValueError('Rear contact retreat must lie inside the sole span')
        # Sensitivity of load-bearing length only. Preserve CAD mass, marker
        # locations and the vertical profile at every remaining contact point.
        active_rear = rear-rear_contact_retreat_mm
        relieved = side == 'right' and right_heel_relief_mm > 0.
        rows = np.linspace(front, active_rear, 7) if relieved else (front, active_rear)
        # Positive difference extends the right contact face downward relative to the left.
        sole_z_offset = (.0005 if side == 'left' else -.0005)*sole_height_difference_mm
        for x in np.linspace(xmin, xmax, stations):
            depth = math.sqrt(r*r-(x-cx)**2)
            for y in rows:
                center = np.array([x+pad*(cx-x)/r, y, cz-depth+pad*depth/r]) * .001
                center[2] += sole_z_offset
                if relieved:
                    center[2] += .001*right_heel_relief_mm*max(0., y/rear)**2
                SubElement(leg, 'geom', type='sphere', size=str(pad*.001), pos=vec(center),
                           contype='2', conaffinity='1')
        # A fixed material point above the sole centre provides a consistent
        # floor coordinate across heel/edge changes during load transfer.
        middle = .5*(xmin+xmax)
        mark = np.array([middle, np.mean(arc['y_extrema_mm']), cz-math.sqrt(r*r-(middle-cx)**2)]) * .001
        mark[2] += sole_z_offset
        SubElement(leg, 'site', name=side+'_centre', pos=vec(mark), size='.001')
    return mj.MjModel.from_xml_string(tostring(root, encoding='unicode'))


def simulate(params, geometry):
    return run(**params, geometry=geometry)


def run(geometry, amplitude=8., half_s=.37, mu=.5, pitch=0., drag=.00015,
        foot_mass_scale=1., dt=.0005, stations=11, halves=16, extra_negative=0., start_sign=1,
        cg_height_mm=120., free_yaw=False, torque_cap_nm=None, left_loss_nm=0., imu_offset_deg=0.,
        load_share=.60, support_ms=20., recorded=None):
    model = build(*geometry, dt, stations, mu, pitch, drag, foot_mass_scale, cg_height_mm, free_yaw, left_loss_nm)
    data = mj.MjData(model)
    legs = [model.body(s).id for s in ('left','right')]
    sites = [model.site(s+'_centre').id for s in ('left','right')]
    pads = [slice(model.body_geomadr[leg],model.body_geomadr[leg]+model.body_geomnum[leg]) for leg in legs]
    hip_id = model.body('hip').id
    roll = model.joint('roll').dofadr[0]
    angles = [roll]+[model.joint(s+'_foot').qposadr[0] for s in ('left','right')]
    force = np.zeros(6)
    jac = np.zeros((3, model.nv))
    foot_rows = []
    min_distance = 0.
    peak_torque = 0.
    duration = halves*half_s if recorded is None else recorded[-1,0]
    settled_at = 4*half_s if recorded is None else 0.
    times = np.arange(round(duration/dt)+1)*dt
    if recorded is None:
        omega = math.pi / half_s
        sin, cos = np.sin(times*omega), np.cos(times*omega)
        phase = np.minimum(times/(2*half_s),1.)
        ramp = .5*(1-np.cos(np.pi*phase))
        ramp_rate = .25*omega*np.sin(np.pi*phase)
        a = start_sign*math.radians(amplitude+extra_negative/2)
        center = -math.radians(extra_negative/2)
        desired = ramp*(a*sin+center)
        rate = ramp_rate*(a*sin+center)+a*ramp*omega*cos
    else:
        desired, rate = (np.deg2rad(np.interp(times, recorded[:,0], recorded[:,i])) for i in (1,2))
        desired += math.radians(imu_offset_deg)
        data.qpos[roll] = desired[0]
    initial_yaw = None
    outside_arc_at = None
    max_roll = 0.
    for tick,t in enumerate(times):
        mj.mj_step1(model,data)
        torque = 60*(desired[tick]-data.qpos[roll])+.17*(rate[tick]-data.qvel[roll])
        if torque_cap_nm is not None:
            torque = max(-torque_cap_nm,min(torque_cap_nm,torque))
        data.qfrc_applied[roll] = torque
        velocity = data.qvel.copy()
        observed = np.rad2deg(data.qpos[angles])
        mj.mj_step2(model,data)
        max_roll = max(max_roll,abs(observed[0]))
        if max_roll > math.degrees(math.asin(45/150)):
            outside_arc_at = t
            break
        if t < settled_at:
            continue
        hip = -1000*data.xpos[hip_id,1]
        if recorded is not None:
            foot_rows.append((t,*observed,hip))
            continue
        if free_yaw and initial_yaw is None:
            initial_yaw = data.qpos[model.joint('heading').qposadr[0]]
        peak_torque = max(peak_torque,abs(torque))
        loads = [0.,0.]
        slip_load = 0.
        for i in range(data.ncon):
            c = data.contact[i]
            min_distance = min(min_distance,c.dist)
            foot = model.geom_bodyid[c.geom2 if c.geom1==0 else c.geom1]
            mj.mj_contactForce(model,data,i,force)
            loads[legs.index(foot)] += force[0]
            if force[0] > 0.:
                mj.mj_jac(model, data, jac, None, c.pos, foot)
                slip_load += force[0]*abs(jac[1] @ velocity)
        # site_xpos, xpos and loads all correspond to the pre-integration pose.
        y = -1000*data.site_xpos[sites,1].copy()
        gap = [1000*np.min(data.geom_xpos[p,2]-model.geom_size[p,0]) for p in pads]
        # Columns: seconds, roll, left/right hinge, left/right sole Y, hip Y,
        # left/right normal force, load-weighted slip speed, left/right floor gap.
        foot_rows.append((t,*observed,*y,hip,*loads,
                          1000*slip_load/sum(loads) if sum(loads)>.05*MASS*GRAVITY else 0.,*gap))
    if any(w.number for w in data.warning):
        raise RuntimeError('Physics solver reported a warning')
    if recorded is not None:
        if outside_arc_at is not None:
            raise ValueError('IMU replay left the audited rolling surface')
        return np.asarray(foot_rows)
    rows=np.asarray(foot_rows).reshape(-1,12)
    crossings=np.flatnonzero(np.diff(np.signbit(rows[:,1])))
    gait, peaks, steps = [], [], []
    for i,j in zip(crossings,crossings[1:]):
        def zero(n):
            return rows[n,0]-rows[n,1]*dt/(rows[n+1,1]-rows[n,1])
        start, end = zero(i), zero(j)
        side=0 if rows[i+1,1]>0 else 1
        peak = i+1+int(np.argmax(np.abs(rows[i+1:j+1,1])))
        if end-start < .15 or abs(rows[peak,1]) < .5:
            continue
        peaks.append((peak, side))
        # Resample at the firmware's 40 Hz observable cadence, use its same
        # second-highest-minus-opening metric, and keep each camera frame paired.
        times=np.arange(math.ceil(start/.025)*.025,end,.025)
        if len(times)<6:
            continue
        ang=np.interp(times,rows[:,0],rows[:,2+side])
        excursion=float(np.partition(ang,-2)[-2]-np.interp(start,rows[:,0],rows[:,2+side]))
        unloaded_ms = dt*1000*np.count_nonzero(rows[i+1:j+1,7+side] < .05*MASS*GRAVITY)
        slip_mm = dt*rows[i+1:j+1,9].sum()
        gait.append((side,abs(rows[peak,1]),excursion,unloaded_ms,slip_mm))
    # Each foot can receive the load once between opposite peaks. Impacts can
    # briefly redistribute it many times. Require sustained dominance and drop
    # adjacent placement intervals if a transfer was never observed.
    previous = None
    for (a, receiver), (b, next_swing) in zip(peaks, peaks[1:]):
        w = rows[a:b+1]
        total = w[:,7]+w[:,8]
        carrying = (w[:,7+receiver] > load_share*total) & (total > .5*MASS*GRAVITY)
        edges = np.diff(np.r_[False, carrying, False].astype(int))
        on, off = np.flatnonzero(edges==1), np.flatnonzero(edges==-1)
        sustained = on[(off-on)*dt*1000 >= support_ms]
        if not len(sustained) or receiver == next_swing:
            previous = None
            continue
        row = w[sustained[0]]
        place, hip = row[4+receiver], row[6]
        if previous is not None and previous[0]!=receiver:
            steps.append((receiver,place-previous[1],hip-previous[2],place-row[5-receiver]))
        previous=(receiver,place,hip)
    # First physical recontact after the main clearance peak of each swing.
    # The same material point is measured for both feet whatever edge hits.
    # Positive force is enough for impact, even if substantial loading follows later.
    impacts,clearances=[],[]
    previous=None
    for i,j,k in zip(crossings,crossings[1:],crossings[2:]):
        side=0 if rows[i+1,1]>0 else 1
        gap=rows[:,10+side]
        top=i+1+int(np.argmax(gap[i+1:j+1]))
        if rows[j,0]-rows[i,0]<.15 or np.max(np.abs(rows[i+1:j+1,1]))<.5:
            previous=None
            continue
        clearances.append((side,max(0.,gap[top])))
        if gap[top]<.15:
            previous=None
            continue
        hits=np.flatnonzero((gap[top:k+1]<=0)&(rows[top:k+1,7+side]>.005*MASS*GRAVITY))
        if not len(hits):
            previous=None
            continue
        row=rows[top+hits[0]]
        place=row[4+side]
        if previous is not None and previous[0]!=side and row[0]>previous[2]:
            impacts.append((side,place-previous[1],place-row[5-side]))
        previous=(side,place,row[0])
    def summary(table, column):
        medians = {}
        for side, name in enumerate(('left','right')):
            samples = [row[column] for row in table if row[0] == side]
            medians[name] = float(np.median(samples)) if samples else None
        return medians
    return dict(amplitude_deg=amplitude,half_s=half_s,mu=mu,pitch_deg=pitch,hinge_damping=drag,
                foot_mass_scale=foot_mass_scale,dt=dt,stations=stations,extra_negative_roll_deg=extra_negative,
                cg_height_mm=cg_height_mm,free_yaw=free_yaw,torque_cap_nm=torque_cap_nm,left_loss_nm=left_loss_nm,
                load_share=load_share,support_ms=support_ms,max_abs_roll_deg=max_roll,left_rolling_arc_at_s=outside_arc_at,
                yaw_change_deg=(math.degrees(data.qpos[model.joint('heading').qposadr[0]]-initial_yaw)
                                if free_yaw and initial_yaw is not None else 0.),
                start_sign=start_sign,simulated_halves=halves,peak_roll_deg=summary(gait,1),
                excursion_deg=summary(gait,2),unloaded_ms=summary(gait,3),slip_mm=summary(gait,4),
                step_mm=summary(steps,1),hip_advance_mm=summary(steps,2),
                foot_separation_at_transfer_mm=summary(steps,3),
                impact_step_mm=summary(impacts,1),foot_lead_at_impact_mm=summary(impacts,2),
                peak_clearance_mm=summary(clearances,1),impact_intervals=len(impacts),
                max_clearance_any_phase_mm={s:max(0.,float(rows[:,10+i].max())) if len(rows) else None
                                            for i,s in enumerate(('left','right'))},
                # Compare the exact same oscillation phase after whole cycles.
                mean_hip_mm_per_half=(rows[-1,6]-rows[0,6])/(halves-4) if outside_arc_at is None else None,
                half_windows=len(gait),placement_intervals=len(steps),max_penetration_mm=-1000*min_distance,
                max_roll_torque_Nm=peak_torque)


def recorded_trials(report_path, decoded_root):
    """Select near-straight small-roll periods using body, yaw and visibility, regardless of foot outcome."""
    report = json.loads(report_path.read_bytes())
    floor = {(int(run),r['start_ms'],r['end_ms']):r for run,rows in report['floor_displacement'].items() for r in rows}
    second_zero = {(r['run'],r['zero_ms']):r['end_ms'] for r in report['events'] if r['side']=='left'}
    by_run = {}
    for p in report['pairs']:
        run_id, start, end = p['run'],p['start_ms'],p['end_ms']
        observed = floor.get((run_id,start,end))
        if (observed and 4.5<=min(p['left_peak'],p['right_peak']) and max(p['left_peak'],p['right_peak'])<=5.5
                and abs(p['left_peak']-p['right_peak'])<=.4 and abs(p['yaw_deg'])<1.5):
            by_run.setdefault(run_id,[]).append((start,second_zero[run_id,start],end,observed))
    if not by_run:
        raise ValueError('No camera/IMU cycles meet the stated low-turn, bilateral-peak criteria')
    return [(rid,*timed_imu(decoded_root/str(rid)/'decoded',max(p[2] for p in pairs)),pairs)
            for rid,pairs in by_run.items()]


def timed_imu(folder, end_ms):
    meta = json.loads((folder/'metadata.json').read_bytes())
    frames = [f for f in meta['foot_frames'] if f['state_id']==3 and f['measurement_time_us']>0]
    # Clock alignment and camera exposure times only. No measured foot angle is an input.
    epoch = frames[0]['frame_us']-frames[0]['measurement_time_us']
    flags = ('frame_valid','timestamp_valid','zero_ready','left_valid','right_valid',
             'left_control_range_ok','right_control_range_ok')
    captures = np.array([f['measurement_time_us']/1e6 for f in frames if all(f[k] for k in flags)])
    trace = []
    with (folder/'timeseries.csv').open(encoding='utf-8-sig',newline='') as stream:
        for r in csv.DictReader(stream):
            if r['state_id']!='3' or not all(r[k] for k in
                    ('body_rate_sample_time_us','pitch_mekf_detector_relative_deg','gy_dps','mekf_bias_y_dps')):
                continue
            t = ((int(r['body_rate_sample_time_us'])-epoch+2**31)%2**32-2**31)/1e6
            if not trace or t>trace[-1][0]:
                trace.append((t,float(r['pitch_mekf_detector_relative_deg']),
                              (float(r['gy_dps'])-float(r['mekf_bias_y_dps']))*meta['mekf_gyro_y_scale']))
            if t*1000 > end_ms+2:
                break
    imu = np.asarray(trace)
    if len(imu)<2 or imu[0,0]>.010 or imu[-1,0]*1000<end_ms or np.max(np.diff(imu[:,0]))>.020:
        raise ValueError(f'Missing continuous IMU coverage in {folder}')
    return imu,captures


def observed_excursion(t,foot,captures,begin,finish):
    lo = np.searchsorted(captures,begin,side='left')
    hi = np.searchsorted(captures,finish,side='right')
    if hi-lo<6 or lo==0:
        raise ValueError('Incomplete angle window')
    captured = np.interp(captures[lo-1:hi],t,foot)
    opening = np.interp(begin,captures[lo-1:lo+1],captured[:2])
    return float(np.partition(captured[1:],-2)[-2]-opening)


def compare_floor_tracks(params, trials, geometry):
    """Drive only the recorded IMU waveform. Feet and video labels are used after the forward simulation."""
    comparisons = []
    for run_id,imu,captures,pairs in trials:
        simulated = run(geometry,recorded=imu,**params)
        t,roll,left,right,hip = simulated.T
        for start,mid,end,measured in pairs:
            a,b,c = np.array([start,mid,end])/1000.
            mask = (t>=a)&(t<=c)
            comparisons.append(dict(run=run_id,start_ms=start,end_ms=end,
                roll_rms_error_deg=float(np.sqrt(np.mean((roll[mask]-params.get('imu_offset_deg',0.)
                    -np.interp(t[mask],imu[:,0],imu[:,1]))**2))),
                hip_sim_mm_per_half=float((np.interp(c,t,hip)-np.interp(a,t,hip))/2),
                camera_mm_per_half=measured['camera_advance_mm_per_half_cycle'],
                left_sim_deg=observed_excursion(t,left,captures,a,b),right_sim_deg=observed_excursion(t,right,captures,b,c),
                left_measured_deg=measured['left_deg'],right_measured_deg=measured['right_deg']))
    return dict(params=params, comparisons=comparisons)


def error_vector(r):
    return np.abs([r['hip_sim_mm_per_half']-r['camera_mm_per_half'],
                   r['left_sim_deg']-r['left_measured_deg'],r['right_sim_deg']-r['right_measured_deg']])


def check_hypotheses(studies):
    # Score 1 mm in floor projection and 1 degree per foot equally. Give each
    # walk one vote regardless of how many of its consecutive periods qualified.
    runs = sorted({r['run'] for r in studies[0]['comparisons']})
    if len(runs) < 2:
        raise ValueError('At least two independent trials are required for a held-out comparison')
    error = np.array([[np.mean([error_vector(r) for r in s['comparisons'] if r['run']==run_id],axis=0)
                       for run_id in runs] for s in studies])
    folds = []
    for i,run_id in enumerate(runs):
        best = int(np.argmin(np.delete(error,i,axis=1).mean(axis=(1,2))))
        folds.append(dict(held_out=run_id,params=studies[best]['params'],mae=error[best,i].tolist(),
                          nominal_mae=error[0,i].tolist(),
                          comparisons=[r for r in studies[best]['comparisons'] if r['run']==run_id]))
    ranked=np.argsort(error.mean(axis=(1,2)),kind='stable')
    return dict(order=['floor_mm_per_half','left_excursion_deg','right_excursion_deg'],folds=folds,
                candidates=len(studies),params_all_walks=studies[ranked[0]]['params'],
                closest_three=[dict(params=studies[i]['params'],mae=error[i].mean(axis=0).tolist()) for i in ranked[:3]],
                mean_held_out_mae=np.mean([r['mae'] for r in folds],axis=0).tolist(),
                mean_nominal_mae=error[0].mean(axis=0).tolist())


def score_eight(trial, geometry, decoded_root, params):
    """Test the chosen small-angle parameters on previously unused high-roll walks."""
    run_id,events = trial
    imu,captures = timed_imu(decoded_root/str(run_id)/'decoded',max(r['end_ms'] for r in events))
    t,_,left,right,_ = run(geometry,recorded=imu,**params).T
    return [dict(run=run_id,swing=r['side'],start_ms=r['zero_ms'],measured_deg=r['excursion'],
                 simulated_deg=observed_excursion(t,left if r['side']=='left' else right,captures,
                                                  r['zero_ms']/1000,r['end_ms']/1000)) for r in events]


def process_cases(job, cases, workers):
    if workers==1:
        return list(map(job,cases))
    with ProcessPoolExecutor(workers) as pool:
        return list(pool.map(job,cases))


def energy_balance_cases():
    from approach_energy import potential
    # Preserve the sum of the nominal gravitational peak energies at +/-8 deg.
    # This compares achieved roll shapes; it is not an actuator command.
    degrees=np.linspace(7.,9.,2001)
    heights=[potential(a) for a in degrees]
    for left_swing in (7.5,8.,8.5):
        other=float(np.interp(2*potential(8.)-potential(left_swing),heights,degrees))
        yield dict(amplitude=left_swing,extra_negative=other-left_swing)


def plot_results(report,path):
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for font in ('Yu Gothic','Meiryo','Noto Sans CJK JP'):
        if any(f.name==font for f in font_manager.fontManager.ttflist):
            plt.rcParams['font.family']=font
            break
    fig,ax=plt.subplots(1,3,figsize=(13.2,4.1),constrained_layout=True)
    shape=[r for r in report['static'] if r['swing']=='left']
    ax[0].plot([r['roll_deg'] for r in shape],[r['clearance_mm'] for r in shape],'o-',color='#125b85')
    ax[0].set(title='足をそろえ、胴体を傾けたとき',xlabel='胴体の傾き [°]',ylabel='反対足と床のすき間 [mm]')
    # Nominal cases have otherwise identical dynamics and differ only in friction.
    nominal=next(c for c in report['cases'] if c['amplitude_deg']==8.)
    fields=('amplitude_deg','half_s','pitch_deg','hinge_damping','foot_mass_scale','dt','stations','simulated_halves',
            'extra_negative_roll_deg','start_sign','cg_height_mm','free_yaw','torque_cap_nm','left_loss_nm')
    friction=sorted([c for c in report['cases'] if all(c[k]==nominal[k] for k in fields)],key=lambda c:c['mu'])
    ax[1].plot([c['mu'] for c in friction],[c['mean_hip_mm_per_half'] for c in friction],'s-',color='#17755c')
    ax[1].set(title='胴体が左右とも8°に達する計算',xlabel='仮定した床の摩擦係数',ylabel='胴体の前進 [mm/半周期]')
    cv=report.get('parameter_check')
    held_out=[r for fold in cv['folds'] for r in fold['comparisons']]
    for data,label,marker,color in ((report['floor_comparison'],'左右同条件','x','#b25d28'),
            (held_out,f"他の{len(cv['folds'])-1}走で条件を選択",'o','#125b85')):
        ax[2].scatter([r['camera_mm_per_half'] for r in data],[r['hip_sim_mm_per_half'] for r in data],
                      marker=marker,color=color,label=label)
    ax[2].legend(frameon=False,fontsize=9)
    ax[2].plot([0,6],[0,6],color='0.5',linestyle='--',linewidth=1)
    ax[2].set(title=f'両側4.5～5.5°の実測{len(held_out)}往復',xlabel='動画で測った前進 [mm/半周期]',ylabel='同じ胴体波形での計算値 [mm/半周期]',
              xlim=(0,6),ylim=(0,6),aspect='equal')
    for panel in ax:
        panel.grid(alpha=.2)
    fig.savefig(path,dpi=170)
    plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cad',type=Path,default=SOURCE)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--sweep',action='store_true')
    parser.add_argument('--workers',type=int,default=1)
    parser.add_argument('--stride-report',type=Path,help='Output of foot_release_phase.py --paired-stride with floor tracks')
    parser.add_argument('--decoded-root',type=Path,default=Path('analysis/local'))
    parser.add_argument('--check-parameters',action='store_true',help='Compare uniform friction, left hinge loss and roll-zero hypotheses by held-out walk')
    parser.add_argument('--figure',type=Path,help='Plot geometry, friction and leave-one-walk-out floor comparison')
    args=parser.parse_args()
    if args.check_parameters and not args.stride_report:
        parser.error('--check-parameters requires --stride-report')
    if args.figure and not (args.sweep and args.check_parameters):
        parser.error('--figure requires --sweep and --check-parameters for all three panels')
    groups,arcs,sha=read_cad(args.cad)
    cases=[dict(amplitude=a) for a in (0.,4.5,5.5,6.5,7.,7.5,8.)]
    if args.sweep:
        cases += [dict(half_s=x) for x in (.28,.32,.45,.50,.52,.58)]
        cases += [dict(mu=x) for x in (0.,.02,.1,.25,.8)]
        cases += [dict(pitch=x) for x in (-2.,-1.,1.,2.)]
        cases += [dict(drag=x) for x in (0.,.0005,.0015,.005)]
        cases += [dict(foot_mass_scale=x) for x in (.65,1.35)]
        cases += [dict(stations=21),dict(dt=.00025),dict(dt=.00025,stations=21)]
        cases += [dict(halves=32),dict(start_sign=-1),dict(amplitude=4.,extra_negative=3.)]
        cases += [dict(cg_height_mm=128.),dict(free_yaw=True),dict(amplitude=4.,extra_negative=3.,free_yaw=True)]
        cases += [dict(torque_cap_nm=x) for x in (.012,.024,.048)]
    job = partial(simulate, geometry=(groups,arcs))
    results=process_cases(job,cases,args.workers)
    report=dict(cad_sha256=sha,mujoco=mj.__version__,
                static=[clearance_geometry(arcs,a,s) for a in (0.,4.,5.5,7.,8.,9.) for s in PARTS],
                cases=results)
    if args.stride_report:
        trials=recorded_trials(args.stride_report,args.decoded_root)
        hypotheses=[dict(mu=.5,left_loss_nm=0.,imu_offset_deg=0.)]
        if args.check_parameters:
            # Gravity on the neutral CAD leg contributes about 0.0069 Nm.
            grid={(mu,loss,offset) for mu in (.1,.2,.35,.5) for loss in (0.,.003,.006)
                  for offset in (-1.,0.,1.)}
            grid.update((mu,loss,offset) for mu in (.15,.2,.25) for loss in (.0045,.006,.0075)
                        for offset in (-1.5,-1.,-.5))
            hypotheses += [dict(mu=mu,left_loss_nm=loss,imu_offset_deg=offset)
                           for mu,loss,offset in sorted(grid-{(.5,0.,0.)})]
        compare = partial(compare_floor_tracks,trials=trials,geometry=(groups,arcs))
        studies=process_cases(compare,hypotheses,args.workers)
        report['floor_comparison']=studies[0]['comparisons']
        if args.check_parameters:
            cv=check_hypotheses(studies)
            variants={tuple(sorted(f['params'].items())) for f in cv['folds']+cv['closest_three']}
            # The operating point is a *physical* roll of eight degrees. The
            # IMU-zero hypothesis belongs only to the interpretation of the logs.
            cv['physical_eight']=[dict(params=dict(v),model=run((groups,arcs),half_s=h,mu=dict(v)['mu'],
                                                left_loss_nm=dict(v)['left_loss_nm'])) for v in sorted(variants) for h in (.37,.52)]
            used = {r[0] for r in trials}
            external = {}
            for e in json.loads(args.stride_report.read_bytes())['events']:
                if e['run'] not in used and 7.5<=e['peak']<=8.5:
                    external.setdefault(e['run'],[]).append(e)
            evaluate = partial(score_eight,geometry=(groups,arcs),decoded_root=args.decoded_root,params=cv['params_all_walks'])
            cv['external_eight']=[r for group in process_cases(evaluate,external.items(),args.workers) for r in group]
            selected=cv['params_all_walks']
            physical=dict(mu=selected['mu'],left_loss_nm=selected['left_loss_nm'])
            balanced=[dict(**allocation,**physical,half_s=h) for allocation in energy_balance_cases() for h in (.37,.52)]
            cv['energy_balance']=process_cases(job,balanced,args.workers)
            cv['free_heading']=process_cases(job,[dict(**physical,free_yaw=True,half_s=h) for h in (.37,.52)],args.workers)
            cv['transfer_threshold']=process_cases(job,[dict(**physical,load_share=s,support_ms=ms)
                                                        for s,ms in ((.55,15.),(.70,30.))],args.workers)
            cv['refined_eight']=run((groups,arcs),**physical,dt=.00025,stations=21)
            report['parameter_check']=cv
    content=json.dumps(report,indent=2,allow_nan=False)
    if args.figure:
        plot_results(report,args.figure)
    if args.output:
        args.output.write_text(content+'\n',encoding='utf8')
    else:
        print(content)


if __name__=='__main__':
    main()
