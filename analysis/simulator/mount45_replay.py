"""Offline validation for the pre-contact part of 64090393. All times are run seconds.
The two measured leg angles score the replay, never drive it. The potential
audit is separate: it uses the *observed* leg poses, not the simulated feet.
"""
import argparse
import csv
from dataclasses import replace
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from fore_aft_trials import recorded_motion
from mount45 import CAD, Plant, SIDES, verify

TICK = .005
TIME = np.arange(3801)*TICK
RAD = np.pi/180.
# Scalar joints in roll_stride_physics.build with both heading and pitch enabled.
JOINTS = ('lateral','sagittal','vertical','heading','roll','body_pitch','right_foot','left_foot')
YAW, ROLL, PITCH, R, L = range(3,8)


def read_trial(folder):
    meta = json.loads((folder/'metadata.json').read_bytes())
    if meta['imu_mount']['x_deg'] != 45 or meta['step_energy_audit']['period_us'] != 5000:
        raise ValueError('Expected a corrected 45 degree, 5 ms trial')
    epoch = meta['step_energy_audit']['epoch_boot_us']
    if epoch != 69092221:
        raise ValueError('The contact cutoff and return intervals apply to run 64090393 only')
    t, roll, pitch, rate, ft, legs = recorded_motion(folder, sensor_time=True)
    with (folder/'timeseries.csv').open(encoding='utf-8-sig') as f:
        wheel = {}
        for row in csv.DictReader(f):
            if row['roller_speed_valid'] in ('True','1') and row['roller_speed_rpm']:
                at = (int(row['roller_speed_sample_time_us'])-epoch)*1.e-6
                wheel.setdefault(at, float(row['roller_speed_rpm']))
    ts = np.array(sorted(wheel))
    if not len(ts) or min(t[-1], ft[-1], ts[-1]) < 19. or max(t[0], ft[0], ts[0]) > .05:
        raise ValueError('Missing measurement coverage')
    # Spin relative to the housing. The locked wheel is already in torso inertia.
    h = (meta['wheel_speed_to_body_sign']*meta['wheel_work_inertia_kg_m2']*np.pi/30
         *np.interp(TIME,ts,[wheel[x] for x in ts]))
    with (folder/'step_energy_decisions.csv').open(encoding='utf-8-sig') as f:
        sample = np.array([[float(row['decision_us'])*1.e-6, float(row['angle_rad'])]
                           for row in csv.DictReader(f)])
    crossings = []
    for sign in (-1,1):
        q = sign*sample[:,1]
        for i in np.flatnonzero((q[:-1]>7.5*RAD)&(q[1:]<=7.5*RAD))+1:
            k = round(sample[i,0]/TICK)
            if k+50 < len(TIME):
                crossings.append((k, sign))
    # Independent checks within the stall and at the onset of recovery.
    crossings += [(round(s/TICK),-1) for s in (6.775,8.84)]
    body = np.column_stack([np.interp(TIME,t,y) for y in (roll,pitch,rate)])
    pitch_rate = (np.interp(TIME+.015,t,pitch)-np.interp(TIME-.015,t,pitch))/.03
    return body, pitch_rate, ft, legs, h, sorted(crossings)


def torque(q, v, h, dh):
    # Rz(heading) Ry(roll) Rx(pitch). Spin couples to A.qdot, where
    # A=(cos(roll)*sin(pitch), cos(pitch), 0). Generalized rotor torques:
    # Q_i = -dh*A_i + h*sum_j (partial_i A_j - partial_j A_i)*v_j.
    s, c = np.sin(q[ROLL]), np.cos(q[ROLL])
    a, b = np.sin(q[PITCH]), np.cos(q[PITCH])
    y, r, p = v[YAW:PITCH+1]
    return (-dh*c*a + h*(s*a*r-c*b*p), -dh*b + h*(-s*a*y+a*p), h*(c*b*y-a*r))


def replay(trial, plant, cad=CAD, *, gyro_start=True, follow_pitch=False):
    body, pitch_rate, ft, legs, h, crossings = trial
    m = plant.build(cad)
    if tuple(m.joint(i).name for i in range(m.njnt)) != JOINTS:
        raise ValueError('Unexpected plant joint order')
    substeps = round(TICK/plant.dt)
    np.testing.assert_allclose(substeps*plant.dt,TICK)
    ref = body[:,:2]+RAD*np.array([plant.roll_offset_deg,plant.pitch_offset_deg])
    target_rate = np.column_stack([body[:,2],pitch_rate])
    d = mj.MjData(m)
    d.qpos[ROLL:PITCH+1] = ref[0]
    mj.mj_forward(m,d)
    d.qpos[2] -= np.min(d.geom_xpos[1:,2]-m.geom_size[1:,0])
    ids = [m.body(s).id for s in SIDES]
    # Map each floor contact to its parent foot, independent of geom ordering.
    index = np.full(m.ngeom,-1)
    for i, b in enumerate(ids):
        index[m.geom_bodyid==b] = i
    force = np.empty(6)
    def step(state):
        mj.mj_step(m,state,nstep=substeps)
        loads = np.zeros(2)
        for i,contact in enumerate(state.contact):
            mj.mj_contactForce(m,state,i,force)
            loads[max(index[contact.geom1],index[contact.geom2])] += force[0]
        # Resistance uses only the last integration step's load on each side.
        m.dof_frictionloss[[L,R]] = .001*(plant.unloaded_mNm+plant.load_arm_mm*loads)
        return loads

    def servo(on):
        m.jnt_stiffness[ROLL:PITCH+1] = [60.,30.] if on else 0.
        m.dof_damping[ROLL:PITCH+1] = [.17,.14] if on else 0.

    first = {k:sign for k,sign in crossings}
    free = []
    def release(k):
        # Branch for 250 ms with both torso axes free by default. Wheel speed
        # history is actual, including subsequent feedback in the logged walk.
        before = m.dof_frictionloss.copy()
        clone = mj.MjData(m)
        clone.qpos[:] = d.qpos
        clone.qvel[:] = d.qvel
        clone.qacc_warmstart[:] = d.qacc_warmstart
        if gyro_start:
            # Attitude tracking alone underestimates return speed at contact.
            # Preserve the mean instantaneous contact velocity after matching the gyro.
            dv = body[k,2]-clone.qvel[ROLL]
            clone.qvel[ROLL] += dv
            if d.ncon:
                vec = np.mean(d.contact.pos,axis=0)-d.body('hip').xpos
                clone.qvel[:3] -= dv*np.cross(d.xaxis[ROLL],vec)
        servo(False)
        if follow_pitch:  # diagnostic only, inject measured pitch but no leg angles
            m.jnt_stiffness[PITCH] = 30.
            m.dof_damping[PITCH] = .14
        predicted = [d.qpos[ROLL]]
        for j in range(k,k+50):
            clone.qfrc_applied[YAW:PITCH+1] = torque(clone.qpos,clone.qvel,.5*(h[j]+h[j+1]),
                                                   (h[j+1]-h[j])/TICK)
            if follow_pitch:
                m.qpos_spring[PITCH] = .5*(ref[j,1]+ref[j+1,1])
                clone.qfrc_applied[PITCH] += .14*pitch_rate[j]
            step(clone)
            predicted.append(clone.qpos[ROLL])
        servo(True)
        m.dof_frictionloss[:] = before
        # Report on the IMU angle scale, using the same zero for both histories.
        pred = np.array(predicted)/RAD-plant.roll_offset_deg
        actual = body[k:k+51,0]/RAD
        def delay(values):
            ids = np.flatnonzero(first[k]*values <= 0)
            return int(ids[0])*5 if len(ids) else -1
        free.append([TIME[k],first[k],delay(actual),delay(pred),pred[0]-actual[0],
                     pred[20]-actual[20],pred[50]-actual[50],actual[-1],pred[-1],
                     d.qvel[ROLL]/RAD,body[k,2]/RAD])

    servo(True)
    loads = np.zeros(2)
    rows = []
    for i,at in enumerate(TIME):
        if i in first:
            release(i)
        mj.mj_kinematics(m,d)
        # Swapped front markers; reference follows a fixed material point, not the contact patch.
        y = [d.xpos[b,1]*1000 + d.xmat[b,3:6] @ [x,-22.5,-81.214401]
             for x,b in zip((-9.492926,9.492926),ids)]
        rows.append([at,*(d.qpos[[L,R,ROLL,PITCH,YAW]]/RAD),-.5*sum(y),-1000*d.qpos[1],*loads])
        if i+1<len(TIME):
            # Midpoint reference avoids adding a tick of tracking lag.
            m.qpos_spring[ROLL:PITCH+1] = .5*(ref[i]+ref[i+1])
            d.qfrc_applied[ROLL:PITCH+1] = [.17,.14]*target_rate[i]
            loads = step(d)
    trace = np.array(rows)
    trace[:,6:8] -= trace[0,6:8]
    if not np.isfinite(trace).all() or abs(d.time-19.)>1e-6:
        raise RuntimeError('Numerical failure')
    use = (ft>=0)&(ft<=19.)
    pred = np.column_stack([np.interp(ft[use],TIME,y) for y in trace[:,1:3].T])
    obs = legs[use]/RAD
    releases = np.array(free)
    passed, simulated = releases[:,2]>=0, releases[:,3]>=0
    hits = passed==simulated
    summary = dict(frames=int(use.sum()), foot_mae_deg=np.mean(abs(pred-obs),axis=0),
                   correlation=[np.corrcoef(x,y)[0,1] for x,y in zip(pred.T,obs.T)],
                   torso_mae_deg=np.mean(abs(trace[:,3:5]-ref/RAD),axis=0),
                   marker_mm=trace[[1000,1600,2000,3000,3800],6], hip_mm=trace[-1,7],
                   release_hits=int(hits.sum()), releases=len(hits),
                   observed_crossings=int(passed.sum()), reproduced_crossings=int((passed & simulated).sum()),
                   false_crossings=int((~passed & simulated).sum()),
                   release_mae_deg=np.mean(abs(releases[:,5:7]),axis=0))
    return summary, trace, releases


def audit(trial):
    """Height and frozen-pose work at the recorded 413 ticks of stalled return.
    This is a sensitivity check, not a constraint on the actual ground reactions.
    """
    body, _, ft, legs, _, _ = trial
    window = (TIME>=6.775)&(TIME<8.84)
    roll, pitch = body[window,:2].T
    l, r = [np.interp(TIME[window], ft, a) for a in legs.T]
    p = Plant()
    tests = {}
    for offset in (-1.,-.5,0.,.5,1.):
        angles = (pitch+offset*RAD,l,r)
        gap = p.height(roll,*angles)[1]
        work = p.potential(0.,*angles)-p.potential(roll,*angles)
        tests[str(offset)] = dict(gap_mm_q10_50_90=np.percentile(gap,[10,50,90]),
                                  right_lower=int(sum(gap>0)), median_work_mJ=np.median(work))
    return dict(count=len(roll), median_deg=np.median([roll,pitch,l,r],axis=1)/RAD, pitch_offset=tests)


def cases():
    yield 'reference', Plant()
    for key, values in dict(x=(-1.5,1.5), y=(9.35,13.07), z=(21.,27.2), friction=(.25,.6),
                            rear_deg=(0.,.8), unloaded_mNm=(1.,2.), load_arm_mm=(0.,5.),
                            pitch_offset_deg=(-.5,.5), roll_offset_deg=(-1.88,1.),
                            rear_retreat_mm=(4.,8.,12.), dt=(.00025,), stations=(33,)).items():
        for value in values:
            yield f'{key}_{value:g}', replace(Plant(),**{key:value})


def save_run(trial, name, p, out, cad=CAD, **options):
    score, trace, free = replay(trial,p,cad,**options)
    np.savetxt(out/(name+'_returns.csv'),free,fmt='%.6f',delimiter=',',
               header='s,from_sign,observed_ms,replay_ms,error0_deg,error100_deg,error250_deg,measured250_deg,replay250_deg,servo_rate_dps,gyro_dps')
    if name=='reference':
        np.savetxt(out/'trace.csv',trace,fmt='%.6f',delimiter=',',
                   header='s,left_deg,right_deg,roll_deg,pitch_deg,yaw_deg,marker_mm,hip_mm,left_N,right_N')
    print(name, np.round(score['foot_mae_deg'],3), round(score['marker_mm'][-1],1),
          score['release_hits'], np.round(score['release_mae_deg'],2), flush=True)
    return score


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('decoded',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--sweep',action='store_true')
    parser.add_argument('--compare-cad', type=Path, help='previous normalized tensors and leg COMs, same keys as CAD')
    args = parser.parse_args()
    verify()
    run = read_trial(args.decoded)
    args.out.mkdir(exist_ok=True,parents=True)
    result = dict(audit=audit(run), cases={})
    if args.compare_cad:
        old = json.loads(args.compare_cad.read_bytes())
        result['cases']['previous'] = save_run(run,'previous',Plant(),args.out,old)
    for name,p in cases():
        result['cases'][name] = save_run(run,name,p,args.out)
        if not args.sweep:
            break
    if args.sweep:
        for name, flags in [('servo_start',dict(gyro_start=False)), ('follow_pitch',dict(follow_pitch=True))]:
            result['cases'][name] = save_run(run,name,Plant(),args.out,**flags)
    (args.out/'summary.json').write_text(json.dumps(result,default=lambda v:v.tolist(),allow_nan=False,indent=2))
