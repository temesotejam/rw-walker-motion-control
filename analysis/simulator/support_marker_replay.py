"""Compare synchronized floor-marker travel with a free-yaw replay over the same roll lobes.

Input: decoded trial folder, video/tracking.csv, video/grid.json,
video/alignment.json, video/floor-summary.json and walk-<trial>.json.
Floor translations are mm in the heading frame at the start of each lobe.
Positive yaw is right. The expected support side is a roll-phase label.
"""
import argparse
from dataclasses import replace
import json
from pathlib import Path

import numpy as np

import contact_replay as replay
from analyze_energy_neutral_v14 import load_feet, reconstruct_sole_arcs
from measure_ground_contact import ground
from recover_floor_body_pose import plates
from replay_video_pose import rotate


def marker_geometry(cad):
    raw, _, _ = load_feet(cad)
    rims = plates(raw)
    # Same visible rim landmarks as in the independent floor reconstruction.
    markers = {s: .86*rims[s][i]+.09*rims[s][j]+.05*rims[s][k]
               for s, i, j, k in [('right', 1, 0, 2), ('left', 0, 1, 3)]}
    return markers, reconstruct_sole_arcs(raw)[0]


def bracket(t, start, end):
    first = np.searchsorted(t, start, side='right')-1
    last = np.searchsorted(t, end)
    if first < 0 or last >= len(t) or t[last]-t[first] <= 0:
        return False
    return np.max(np.diff(t[first:last+1])) <= .10


def displacement(t, xy, start, end, heading):
    step = np.array([np.interp(end,t,v)-np.interp(start,t,v) for v in xy.T])
    co, si = np.cos(heading), np.sin(heading)
    return dict(forward_mm=float(step @ [si, co]), left_mm=float(step @ [co, -si]))


def body_marker_heading(cal, frames, hip_height, body_rot, zero, neutral, neutral_hip_xy, rel_height):
    """Yaw from two rigid torso markers. Calibrate their locations only at rest.

    rel_height is the assumed marker height relative to the hip in the upright
    CAD frame. Intersect image rays at each marker's attitude-dependent height.
    """
    markers = np.median(frames[neutral,10:14],axis=0).reshape(2,2)
    rotation=body_rot[np.flatnonzero(neutral)[len(np.flatnonzero(neutral))//2]]
    h0=float(np.median(hip_height[neutral]))
    initial=10*ground(cal,markers,(h0+np.asarray(rel_height))/10)
    si,co=np.sin(zero),np.cos(zero)
    to_body=np.array([[-co,-si],[si,-co]])
    local=np.c_[(initial-neutral_hip_xy)@to_body,rel_height] @ rotation.T
    angles=[]
    for i,frame in enumerate(frames):
        projected=local @ body_rot[i]
        observed=10*ground(cal,frame[10:14].reshape(2,2),(hip_height[i]+projected[:,2])/10)
        A=projected[1]-projected[0]; B=observed[1]-observed[0]
        angles.append(np.arctan2(A[1],A[0])-np.arctan2(B[1],B[0]))
    yaw=np.unwrap(angles)
    return -np.rad2deg(yaw-np.median(yaw[neutral]))


def replace_marker_motion(trace, row):
    """Kinematic diagnostic: substitute measured travel in the initial heading frame.

    Keep both endpoint poses of the simulated legs relative to the torso.
    Only the orientation of the line joining the floor-projected landmarks
    changes. Does not impose a force or predict the result of a motor input.
    """
    start=row['start']
    t=trace[:,0]
    hd=np.interp(start,t,trace[:,3])
    fore=np.interp(start,t,trace[:,8]-trace[:,9])
    right=np.interp(start,t,trace[:,10]-trace[:,11])
    baseline=np.array([np.cos(hd)*fore+np.sin(hd)*right,np.sin(hd)*fore-np.cos(hd)*right])
    def vec(p):
        return np.array([p['forward_mm'],p['left_mm']])
    left,right=(vec(row['model'][s]) for s in ('left','right'))
    reference=baseline+left-right
    result={}
    for label, obs in row['video'].items():
        estimates={}
        for source in ('right','left','both'):
            l=vec(obs['left']) if source in ('both','left') else left
            r=vec(obs['right']) if source in ('both','right') else right
            line=baseline+l-r
            if min(np.linalg.norm(reference),np.linalg.norm(line))<1.:continue
            cross=reference[0]*line[1]-reference[1]*line[0]
            estimates[source]=float(row['model_yaw_right_deg']-np.rad2deg(np.arctan2(cross,reference@line)))
        result[label]=estimates
    return result


def capture(folder, markers, soles, threshold, offset_shift=0., height_shift=0., grid_index=1, *, end_s=12.3):
    video = folder/'video'
    offset = json.loads((video/'alignment.json').read_bytes())['offset']+offset_shift
    cal = json.loads((video/'grid.json').read_bytes())[grid_index]
    table = np.loadtxt(video/'tracking.csv', delimiter=',', skiprows=1)
    mask = ((table[:,1]==threshold) & np.all(table[:,2:6]==1,axis=1) &
            (table[:,0]>=offset-.35) & (table[:,0]<=offset+end_s))
    frames = table[mask]
    t = frames[:,0]-offset
    imu, roll, pitch, _, ft, feet = replay.recorded_motion(folder/'decoded',sensor_time=True,need_feet=True)
    td, _, _, yaw = replay.drive_and_heading(folder/'decoded')
    roll, pitch = [np.rad2deg(np.interp(t,imu,v)) for v in (roll,pitch)]
    rotations, heights, clouds = {}, {}, {}
    for i, s in enumerate(('left','right')):
        angles = pitch-np.rad2deg(np.interp(t,ft,feet[:,i]))
        rotations[s] = np.array([rotate(np.eye(3),a,b) for a,b in zip(angles,roll)])
        # Both edges of the CAD rocker are present, including the curved underside.
        clouds[s] = soles[s] @ rotations[s][:,:,2].T
        heights[s] = clouds[s].min(axis=0)
    hip_height = -np.minimum(heights['right'],heights['left'])
    pos = {}
    for s, index in [('right', 6),('left',8)]:
        z = hip_height + rotations[s][:,:,2] @ markers[s] + height_shift
        pos[s] = 10*ground(cal,frames[:,index:index+2],z/10)
    zero = json.loads((video/'floor-summary.json').read_bytes())[str(threshold)]['initial_heading']
    heading = np.deg2rad(zero)-np.interp(t,td,yaw)
    neutral=(t>=-.27)&(t<=0.)
    body_rot=np.array([rotate(np.eye(3),a,b) for a,b in zip(pitch,roll)])
    si,co=np.sin(np.deg2rad(zero)),np.cos(np.deg2rad(zero))
    from_body=np.array([[-co,si],[-si,-co]])
    hip0=np.median(np.concatenate([pos[s][neutral]-(markers[s] @ rotations[s][neutral])[:,:2] @ from_body
                                   for s in ('left','right')]),axis=0)
    upper_yaw={label:body_marker_heading(cal,frames,hip_height,body_rot,np.deg2rad(zero),neutral,hip0,height)
               for label,height in [('nominal',[0.,0.]),('low',[-10.,-10.]),('high',[10.,10.]),
                                    ('tilt',[-1.,1.]),('opposite',[1.,-1.])]}
    return t, pos, heading, rotations, clouds, hip_height, upper_yaw


def model_trace(folder, markers, cad, *, torsion_mm=(4.,4.), sliding_friction=.15, capture=None,
                machine=replay.NOMINAL, measured_heading=False, duration=12.1):
    def setup(model, data, time):
        replay.november_contact_hypothesis(model,data,time,sliding_friction=sliding_friction)
        if time == 0.:
            for s, landmark in markers.items():
                model.site_pos[model.site(s+'_centre').id] = landmark*.001
            # Equal-priority MuJoCo materials take the larger coefficient.
            # Keep the floor neutral so each sole has the requested torsion length.
            model.geom_friction[0,1]=0.
            for s, length in zip(('left','right'),torsion_mm):
                model.geom_friction[model.geom_bodyid==model.body(s).id,1]=length*.001
        if capture is not None:
            capture(model,data,time)
    machine = replace(machine,mu=sliding_friction,forward_stop_deg=5.)
    return replay.replay(folder/'decoded',duration,cad,feet=('left','right'),heading=measured_heading,
                         machine=machine,contact_model=setup)


def rolling_residual(data, side, marker, sole, start, end):
    """Horizontal displacement of the same material point across each image pair.

    Try all CAD points within 0.3 mm of the floor. Integrate the componentwise
    extrema, allowing the point to change between pairs. Conditional kinematics
    only. A lifted or occluded interval has no estimate.
    """
    t, xy, heading, rot, cloud, hip, _ = data
    fwd = np.array([np.sin(np.interp(start,t,heading)),np.cos(np.interp(start,t,heading))])
    left = np.array([fwd[1],-fwd[0]])
    axes = np.stack([fwd,left],axis=1)
    lower, upper, coverage = np.zeros(2),np.zeros(2),0.
    for i in range(np.searchsorted(t,start,side='right')-1,np.searchsorted(t,end)):
        dt = t[i+1]-t[i]
        part = min(t[i+1],end)-max(t[i],start)
        if part<=0: continue
        near = (cloud[side][:,i]+hip[i]+cloud[side][:,i+1]+hip[i+1])*.5<=.30
        if not np.any(near): continue
        def relative(j):
            si,co=np.sin(heading[j]),np.cos(heading[j])
            return rot[side][j,:,:2] @ np.array([[-co,si],[-si,-co]])
        shift=(xy[side][i+1]-xy[side][i])+(sole[near]-marker) @ (relative(i+1)-relative(i))
        moves=(part/dt)*(shift @ axes)
        lower+=moves.min(axis=0);upper+=moves.max(axis=0);coverage+=part
    return dict(duration_s=coverage,fraction=coverage/(end-start),
                forward_mm=[float(lower[0]),float(upper[0])],left_mm=[float(lower[1]),float(upper[1])])


def analyze(folder, torsion_mm=(4.,4.), sliding_friction=.15):
    cad = replay.sim.gait.plant.SOURCE
    markers, soles = marker_geometry(cad)
    a = model_trace(folder,markers,cad,torsion_mm=torsion_mm,sliding_friction=sliding_friction)
    td,_,_,yaw = replay.drive_and_heading(folder/'decoded')
    ti,body_roll,*_=replay.recorded_motion(folder/'decoded',sensor_time=True,need_feet=True)
    variants = dict(nominal=(145,0.,0.,1),dim=(125,0.,0.,1),bright=(165,0.,0.,1),
                    early=(145,-.015,0.,1),late=(145,.015,0.,1),
                    low=(145,0.,-1.,1),high=(145,0.,1.,1),
                    grid_a=(145,0.,0.,0), grid_c=(145,0.,0.,2))
    observed = {k:capture(folder,markers,soles,*args) for k,args in variants.items()}
    events = json.loads((folder/f'walk-{folder.name}.json').read_bytes())['half_cycles']
    rows=[]
    for event in events:
        start,end=event['start_s'],event['end_s']
        if start<3 or end>12: continue
        swing=event['expected_swing']
        support='right' if swing=='left' else 'left'
        record=dict(start=start,end=end,swing=swing,support=support,
                    observed_yaw_right_deg=float(np.rad2deg(np.diff(np.interp([start,end],td,yaw)))[0]),
                    video={},body_marker_yaw={})
        for key,data in observed.items():
            t,pos,hd,*_=data
            if not bracket(t,start,end):continue
            record['video'][key]={s:displacement(t,p,start,end,np.interp(start,t,hd)) for s,p in pos.items()}
            record['body_marker_yaw'][key]={k:float(np.diff(np.interp([start,end],t,v))[0])
                                            for k,v in data[-1].items()}
            if key=='nominal':
                record['conditional_contact']=rolling_residual(data,support,markers[support],soles[support],start,end)
        if bracket(a[:,0],start,end):
            # Model axes are (right,forward). Optical grid axes are (left,forward).
            record['model']={s:displacement(a[:,0],np.c_[-a[:,j+2],a[:,j]],start,end,
                            -np.interp(start,a[:,0],a[:,3])) for s,j in [('left',8),('right',9)]}
            record['model_yaw_right_deg']=float(np.rad2deg(np.diff(np.interp([start,end],a[:,0],a[:,3])))[0])
            record['substituted_yaw_right_deg']=replace_marker_motion(a,record)
            loads=a[(a[:,0]>=start)&(a[:,0]<end),6:8];load=loads.sum(axis=1)
            on=load>.5*replay.sim.gait.WEIGHT
            if np.any(on):
                record['model_support_load_majority_fraction']=float(
                    np.mean(loads[on,0 if support=='left' else 1]>.5*load[on]))
            tm,pos,hd,*_=observed['nominal']
            if 'nominal' in record['video']:
                phase=(ti>=start)&(ti<=end)
                peak=ti[phase][np.argmax(abs(body_roll[phase]))]
                phases={}
                idx=8 if support=='left' else 9
                model_xy=np.c_[-a[:,idx+2],a[:,idx]]
                for name,lo,hi in [('outward',start,peak),('return',peak,end)]:
                    if hi<=lo: continue
                    # The same lobe-start axes make both displacements additive.
                    phases[name]=dict(
                        marker=displacement(tm,pos[support],lo,hi,np.interp(start,tm,hd)),
                        model=displacement(a[:,0],model_xy,lo,hi,-np.interp(start,a[:,0],a[:,3])),
                        measured_yaw=float(np.rad2deg(np.diff(np.interp([lo,hi],td,yaw)))[0]),
                        model_yaw=float(np.rad2deg(np.diff(np.interp([lo,hi],a[:,0],a[:,3])))[0]))
                record['peak_time']=float(peak)
                record['phases']=phases
        rows.append(record)
    return rows


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('runs',type=Path,nargs='+')
    parser.add_argument('--torsion-mm',type=float,nargs=2,default=(4.,4.),metavar=('LEFT','RIGHT'))
    parser.add_argument('--sliding-friction',type=float,default=.15)
    args=parser.parse_args()
    if not all(np.isfinite(x) and x>=0 for x in (*args.torsion_mm,args.sliding_friction)):
        parser.error('Contact coefficients must be finite and nonnegative')
    results={p.name:analyze(p,args.torsion_mm,args.sliding_friction) for p in args.runs}
    args.output.write_text(json.dumps(results,indent=2,allow_nan=False),encoding='utf8')
