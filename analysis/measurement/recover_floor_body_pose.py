"""Recover the November 29 torso trajectory from measured native-video feature coordinates.

Run after measure_ground_contact.py with original MP4s and local decoded trials.
Image PnP is independent of the IMU. A second estimate intersects the same rays
with height surfaces determined by the measured body/leg attitude and CAD
lowest sole; this assumes at least one sole touches the locally planar mat.
All translations refer to the centre of the front crossbar. Heading is
clockwise from the mat's toward-camera axis. No raw videos are copied.
"""
import argparse
import csv
import json
from pathlib import Path

import cv2 as cv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze_energy_neutral_v14 import SOURCE, load_feet, low_height, reconstruct_sole_arcs
from measure_ground_contact import CLIPS, WINDOWS, ground
from replay_video_pose import measured_pose, rotate
from verify_video_body_motion import cad_plate

# Native frame index, upper-left/right and lower-left/right front cap centres.
FRONT = {
    "79914972": {0: [(535,198),(751,198),(535,240),(751,240)],
                 330: [(514,222),(741,202),(517,264),(742,243)],
                 420: [(542,239),(780,225),(544,285),(777,271)],
                 475: [(564,257),(801,234),(566,305),(798,279)],
                 599: [(565,257),(802,234),(566,305),(799,279)],
                 1115: [(565,257),(802,234),(566,305),(799,279)]},
    "196563077": {0: [(510,199),(729,199),(512,240),(727,240)],
                  330: [(514,205),(735,210),(514,251),(735,253)],
                  420: [(503,235),(739,210),(504,281),(739,254)],
                  435: [(534,233),(762,220),(531,278),(758,262)],
                  450: [(547,224),(778,229),(546,271),(773,270)],
                  465: [(524,255),(758,220),(522,304),(755,261)],
                  480: [(563,229),(792,228),(560,278),(792,273)],
                  510: [(571,260),(789,228),(570,311),(785,270)],
                  540: [(594,281),(791,218),(595,336),(789,262)],
                  570: [(641,280),(820,227),(642,336),(820,271)]},
}
# Two visible housing side screw heads, nearby leg-pivot centre, front LED.
SIDE = {570: [(585,278),(604,281),(590,324),(748,276)], 600: [(657,267),(677,270),(663,328),(799,267)],
        619: [(661,301),(684,304),(670,361),(804,282)],
        624: [(693,260),(715,260),(697,317),(827,266)],
        628: [(689,264),(711,265),(694,323),(822,267)],
        629: [(686,269),(709,270),(692,328),(821,269)],
        630: [(687,274),(711,275),(695,334),(821,271)],
        633: [(720,290),(745,290),(731,350),(836,275)],
        634: [(722,290),(747,291),(731,351),(839,275)],
        635: [(720,290),(746,289),(730,349),(839,275)],
        660: [(724,289),(750,291),(734,354),(838,272)],
        720: [(734,303),(761,305),(747,367),(844,278)],
        735: [(736,299),(762,300),(747,363),(844,276)],
        820: [(736,299),(762,300),(747,363),(844,276)], 1134: [(736,299),(762,300),(747,363),(844,276)]}
# Coordinates in the front-bar frame, mm. Housing bores are 8 mm apart.
# Side head stand-off/LED die are approximate real-assembly offsets.
SIDE_MODEL = np.array([[-54,-8.75,15.75],[-54,-8.75,7.75],[-57,8.75,9.9],[0,-1.5,-6]], float)
CROP_X = 430


def camera(cal):
    f = cal["f_px_equal_axis_norm"]
    k = np.array([[f,0,640],[0,f,360],[0,0,1.]])
    basis = np.linalg.inv(k) @ cal["grid_to_pixel"]
    x = basis[:,0] / np.linalg.norm(basis[:,0])
    y = basis[:,1] - x * (x @ basis[:,1])
    y /= np.linalg.norm(y)
    return k, np.column_stack((x,y,-np.cross(x,y)))


def optical_pose(obj, points, k, basis):
    candidates = []
    flags = [cv.SOLVEPNP_SQPNP]
    if np.ptp(obj[:,2]) < 1e-5:
        flags.append(cv.SOLVEPNP_IPPE)
    for flag in flags:
        ok, rotations, translations, _ = cv.solvePnPGeneric(obj, points, k, None, flags=flag)
        if not ok:
            continue
        for rv, tv in zip(rotations, translations):
            matrix = basis.T @ cv.Rodrigues(rv)[0]
            projection = cv.projectPoints(obj,rv,tv,k,None)[0][:,0]
            rms = np.sqrt(np.mean(np.sum((points-projection)**2, axis=1)))
            inclination = np.degrees(np.arccos(np.clip(-matrix[2,1],-1,1)))
            if tv[2,0] <= 0 or inclination > 25:
                continue
            heading = np.degrees(np.arctan2(-matrix[0,2],-matrix[1,2]))
            side_lean = np.degrees(np.arcsin(np.clip(matrix[2,0],-1,1)))
            candidates.append((rms+.03*inclination, [*(basis.T@tv.ravel()), heading, rms, side_lean]))
    return min(candidates, key=lambda v: v[0])[1] if candidates else None


def track(frames, labels):
    """Independent absolute-template tracks from each end; crossed or weak matches are dropped."""
    n = len(frames)
    points = np.full((n,4,2),np.nan)
    good = np.zeros((n,4),bool)

    def direction(start, finish):
        xy = np.array(labels[start],float) - [CROP_X, 0]
        patches = [cv.getRectSubPix(frames[start],(25,25),tuple(p)) for p in xy]
        result = {start:(xy.copy(),np.ones(4))}
        step = 1 if start < finish else -1
        for frame in range(start+step,finish+step,step):
            predicted, _, _ = cv.calcOpticalFlowPyrLK(frames[frame-step],frames[frame],xy.astype(np.float32),None,
                                                       winSize=(21,21),maxLevel=3)
            scores = np.zeros(4)
            for i,(p,patch) in enumerate(zip(predicted,patches)):
                cx,cy = np.rint(p).astype(int)
                x,y = max(0,cx-25),max(0,cy-25)
                window = frames[frame][y:cy+26,x:cx+26]
                if min(window.shape) < 25:
                    continue
                matches = cv.matchTemplate(window,patch,cv.TM_CCOEFF_NORMED)
                _,scores[i],_,best = cv.minMaxLoc(matches)
                xy[i] = np.array(best) + [x+12,y+12]
            result[frame] = (xy.copy(),scores)
        return result

    keys = sorted(labels)
    for lo,hi in zip(keys,keys[1:]):
        forward,backward = direction(lo,hi),direction(hi,lo)
        for i in range(lo,hi+1):
            if i in labels:
                points[i],good[i] = labels[i], True
                continue
            a,sa = forward[i]
            b,sb = backward[i]
            w = (i-lo)/(hi-lo)
            wa,wb = (1-w)*np.maximum(sa,0)**4,w*np.maximum(sb,0)**4
            points[i] = (wa[:,None]*a+wb[:,None]*b)/np.maximum((wa+wb)[:,None],1e-8) + [CROP_X,0]
            good[i] = (np.linalg.norm(a-b,axis=1)<12) & ((sa+sb)/2>.60)
    return points,good


def floor_fit(cal, uv, valid, cad, roll, pitch, support, scale):
    p = rotate(cad,pitch,roll)
    src = -p[valid,:2]
    if len(src)<2 or np.linalg.norm(np.ptp(src,axis=0))<32:
        return None
    dst = ground(cal,uv[valid],(support+p[valid,2])/scale)*scale
    a,b = src-src.mean(0),dst-dst.mean(0)
    u,_,v = np.linalg.svd(a.T@b)
    m = u @ np.diag([1,np.linalg.det(u@v)]) @ v
    offset = dst.mean(0)-src.mean(0)@m
    rms = np.sqrt(np.mean(np.sum((a@m-b)**2,axis=1)))
    centre = rotate(np.array([[0.,-10.,8.75]]),pitch,roll)[0]
    return [*(-centre[:2]@m+offset), support+centre[2],
            np.degrees(np.arctan2(-m[0,1],m[0,0])),rms]


def scenario(rows, initial, final, width):
    """Rotate only the coarse endpoint differences and preserve their lengths, including sideways components."""
    t_stop = max(v[0] for v in rows)
    t = np.arange(width/2,t_stop-width/2,width)
    samples = [initial]
    for centre in t:
        sel = np.abs(rows[:,0]-centre)<width/2
        if sum(sel) >= 3:
            samples.append(np.median(rows[sel,1:5],axis=0))
    samples = np.array([*samples,final])
    delta = np.diff(samples[:,:2],axis=0)
    headings = np.deg2rad((samples[1:,3]+samples[:-1,3])/2 - initial[3])
    alternatives = []
    for correction in (0,.5,1.):
        h = correction*headings
        # Mat X right and Y toward camera. Positive yaw is clockwise from +Y.
        d = np.c_[delta[:,0]*np.cos(h)-delta[:,1]*np.sin(h),
                  delta[:,0]*np.sin(h)+delta[:,1]*np.cos(h)]
        alternatives.append(np.vstack(([0.,0.],np.cumsum(d,axis=0))))
    return alternatives


def hip_centres(points):
    centres = points[:,:5].copy()
    for out,row in zip(centres,points):
        h = np.deg2rad(row[4])
        heading = np.array([[np.cos(h),-np.sin(h)],[np.sin(h),np.cos(h)]])
        # CAD front crossbar centre lies 10 mm ahead and 8.75 mm above the hip midpoint.
        q = rotate(np.array([[0.,-10.,8.75]]),row[7],row[6])[0]
        out[1:3] += q[:2] @ heading
        out[3] -= q[2]
    return centres


def plates(raw):
    corners = {}
    for side,foot in raw.items():
        x0,y0,_ = foot.min(0)
        x1,y1,_ = foot.max(0)
        corners[side] = []
        for x,y in ((x1,y1),(x0,y1),(x0,y0),(x1,y0)):
            z=foot[(abs(foot[:,0]-x)<.03)&(abs(foot[:,1]-y)<.03),2].min()
            corners[side].append((x,y,z+.75))  # Visible rim offset used in the independent floor fit.
        corners[side] = np.array(corners[side])
    return corners


def floor_camera_projection(points,cal,scale):
    p=points/scale
    uv=np.c_[p[:,:2],np.ones(len(p))]@np.array(cal["grid_to_pixel"]).T + p[:,2:]@np.array(cal["height_column"])[None,:]
    return uv[:,:2]/uv[:,2:]


def lab_coordinates(cad,hip,roll,pitch):
    q=rotate(np.asarray(cad,float),pitch,roll)
    h=np.deg2rad(hip[4])
    m=np.array([[np.cos(h),-np.sin(h)],[np.sin(h),np.cos(h)]])
    return np.c_[-q[:,:2]@m+hip[1:3],q[:,2]+hip[3]]


def validate_sole(corners,points,hips,run,args,cal):
    """Held-out external corners assess the foot-angle sign at fixed reconstructed body poses."""
    def projected(i,sign):
        return np.concatenate([floor_camera_projection(lab_coordinates(corners[side],hips[i],points[i,6],
                               points[i,7]+sign*points[i,j]),cal,args.grid_mm)
                               for side,j in (("right",9),("left",8))])
    fixed=[]
    for idx,clicks in ((0,CLIPS[run][3]),(-1,CLIPS[run][4])):
        fixed.append({s:np.linalg.norm(projected(idx,sign)-np.array(clicks),axis=1).tolist()
                      for s,sign in (("positive_CAD_x",1),("negative_CAD_x",-1))})
    by_window, rear_observations = {}, {}
    with (args.ground/f"{run}-rim.csv").open() as stream:
        for row in csv.DictReader(stream):
            t=float(row["measurement_s"])
            idx=np.argmin(abs(points[:,0]-t))
            if abs(points[idx,0]-t)>.018:
                continue
            target=np.array([float(row["u"]),float(row["v"])])
            by_window.setdefault(row["window"],[]).append([np.linalg.norm(projected(idx,s)[2]-target) for s in (1,-1)])
            if row.get("rear_u") and row.get("rear_v"):
                rear=corners["right"][[1]].copy()
                rear[:,2]-=.75
                image_xy=ground(cal,[float(row["rear_u"]),float(row["rear_v"])])[0]*args.grid_mm
                cad_xy=lab_coordinates(rear,hips[idx],points[idx,6],points[idx,7]-points[idx,9])[0,:2]
                rear_observations.setdefault(row["window"],[]).append([t,*image_xy,*cad_xy])
    checks={}
    for window,items in rear_observations.items():
        dat=np.array(items)
        t0,t1=WINDOWS[run][int(window)][:2]
        i,j=(np.argmin(abs(dat[:,0]-t)) for t in (t0,t1))
        delta=dat[j,1:]-dat[i,1:]
        checks[window]=dict(start_end_s=dat[[i,j],0].tolist(), image_net_mm=np.linalg.norm(delta[:2]),
                            model_net_mm=np.linalg.norm(delta[2:]))
    return dict(initial_settled_eight_corner_error_px=fixed,
                moving_front_corner_px={w:dict(n=len(r),median_positive_negative=np.median(r,axis=0).tolist())
                                        for w,r in by_window.items()}, visible_rear_check=checks)


def hidden_heel(cal,corners,points,hips,record_frames,scale):
    """Occluded rear material point. Its motion is constrained by body fit and CAD contact."""
    rear=corners["right"][[1]].copy()
    rear[0,2]-=.75
    cad=np.c_[-SIDE_MODEL[:,0],SIDE_MODEL[:,2]-10.,8.75-SIDE_MODEL[:,1]]
    rng=np.random.default_rng(17)

    def predicted(idx,noise=False):
        row = points[idx]
        hip = hips[idx]
        if noise:
            marks=np.array(SIDE[record_frames[idx]],float) + rng.uniform(-1.5,1.5,(4,2))
            fit=floor_fit(cal,marks,np.ones(4,bool),cad,row[6],row[7],hip[3],scale)
            hip=hip_centres(np.array([[row[0],*fit,row[6],row[7]]]))[0]
        return lab_coordinates(rear,hip,row[6],row[7]-row[9])[0]

    spans=[]
    for a,b in ((628,633),(629,634),(630,635)):
        lo,hi=(record_frames.index(i) for i in (a,b))
        start,stop=predicted(lo),predicted(hi)
        spans.append(dict(frames=[a,b],s=[points[lo,0],points[hi,0]],start_xyz=start.tolist(),end_xyz=stop.tolist(),
                          motion_mm=np.linalg.norm((stop-start)[:2])))
    duration=spans[1]["s"][1]-spans[1]["s"][0]
    stationary=[np.argmin(abs(points[:,0]-t)) for t in [24.,24.+duration]]
    base=np.linalg.norm((predicted(stationary[0])-predicted(stationary[1]))[:2])
    lo,hi=(record_frames.index(i) for i in (629,634))
    click=[np.linalg.norm((predicted(lo,True)-predicted(hi,True))[:2]) for _ in range(250)]
    return dict(clock_earlier_nominal_later=spans,stationary_s=points[stationary,0].tolist(),
                stationary_mm=base,click_sensitivity_5_95_mm=np.percentile(click,[5,95]).tolist())


def run(args):
    args.output.mkdir(parents=True,exist_ok=True)
    figures,axes = plt.subplots(2,3,figsize=(13,7.4),layout="constrained")
    photos,photo_axes = plt.subplots(2,3,figsize=(12,7),layout="constrained")
    limbs=plt.figure(figsize=(13,9.6))
    limbs.subplots_adjust(left=.03,right=.96,bottom=.10,top=.92,hspace=.33,wspace=.10)
    plane = cad_plate(args.cad)
    raw,_,_ = load_feet(args.cad)
    corners=plates(raw)
    soles,_ = reconstruct_sole_arcs(raw)
    summary = {}
    for row,(run,front) in enumerate(FRONT.items()):
        clip,zero,*_ = CLIPS[run]
        cal = json.loads((args.ground/f"{run}-calibration.json").read_text())
        k,basis = camera(cal)
        body,feet = measured_pose(args.data/run/"decoded")
        cap = cv.VideoCapture(str(args.videos/f"WIN_20261129_{clip}_Pro.mp4"))
        frames,times = [],[]
        end_frame = max(front) if row==0 else max(SIDE)
        panels = [0,420 if not row else 570,end_frame]
        while len(frames)<=end_frame:
            ok,bgr = cap.read()
            if not ok:
                raise ValueError("Video ended before the last annotated frame")
            frames.append(cv.cvtColor(bgr[:398,CROP_X:930],cv.COLOR_BGR2GRAY))
            times.append(cap.get(cv.CAP_PROP_POS_MSEC)/1000-zero)
            idx=len(frames)-1
            if idx in panels:
                ax=photo_axes[row,panels.index(idx)]
                ax.imshow(cv.cvtColor(bgr[20:610,435:925],cv.COLOR_BGR2RGB))
                for labels,col in [(front,"#fbce31"),(SIDE if row else {},"#49edf7")]:
                    if idx in labels:
                        pts=np.array(labels[idx])-[435,20]
                        ax.scatter(*pts.T,s=50,edgecolors=col,facecolors="none",lw=1.5)
                when="before motion" if idx==0 else f"{times[-1]:.2f} s"
                ax.set_title(f"Run {row+1}   |   {when}")
                ax.axis("off")
        cap.release()
        sides = [("front",plane,front)]
        if row==1:
            sides.append(("side",SIDE_MODEL,SIDE))
        records,independent,overlap = [],[],{}
        end_model = sides[-1][1]
        end_pixels = np.array(sides[-1][2][end_frame],float)
        start_pixels = np.array(front[0],float)
        for facet,obj,labels in sides:
            q,valid = track(frames,labels)
            cad = np.c_[-obj[:,0],obj[:,2]-10.,8.75-obj[:,1]]
            for frame in range(min(labels),max(labels)+1):
                t = times[frame]
                roll,pitch = [np.interp(max(0,t*1000),body[:,0],v) if t>=0 else 0. for v in body.T[1:]]
                lf,rf = [np.interp(max(0,t*1000),feet[np.isfinite(v),0],v[np.isfinite(v)]) if t>=0 else 0. for v in feet.T[1:]]
                # Positive observed leg angle swings forward, towards -CAD Y. A point below the
                # CAD X hinge moves towards +CAD Y under positive X rotation, so subtract it here.
                support = -min(low_height(sol,-leg,pitch,np.array([roll]))[0] for sol,leg in ((soles["left"],lf),(soles["right"],rf)))
                fit = floor_fit(cal,q[frame],valid[frame],cad,roll,pitch,support,args.grid_mm)
                if valid[frame].all() and (t>=0 or frame==0):
                    opt = optical_pose(obj,q[frame],k,basis)
                    if opt and opt[4]<=2.5:
                        independent.append([t,*opt,roll])
                if not fit or fit[4]>5:
                    continue
                if row==1 and frame==min(SIDE):
                    overlap[facet]=fit
                    if facet=="side":
                        continue
                records.append([t,*fit,roll,pitch,lf,rf,int(valid[frame].sum()),frame,facet])
        with (args.output/f"{run}-body.csv").open("w",newline="") as f:
            wr=csv.writer(f)
            wr.writerow(["measurement_s","mat_x_mm","mat_y_mm","bar_z_mm","heading_deg","horizontal_landmark_rms_mm","imu_lateral_deg","imu_foreaft_deg","left_deg","right_deg","n_landmarks","frame","facet"])
            wr.writerows(records)
        with (args.output/f"{run}-independent-pnp.csv").open("w",newline="") as f:
            wr=csv.writer(f)
            wr.writerow(["measurement_s","camera_origin_x_mm","camera_origin_y_mm","camera_origin_z_mm","heading_deg","reprojection_rms_px","image_lateral_inclination_deg","imu_lateral_deg"])
            wr.writerows(independent)
        points=np.array([v[:11] for v in records],float)
        initial,final=points[0,1:5],points[-1,1:5]
        active=points[(points[:,0]>=0)&(points[:,0]<=30)]
        d=final-initial
        opt_a=np.array(optical_pose(plane,start_pixels,k,basis))
        opt_b=np.array(optical_pose(end_model,end_pixels,k,basis))
        rng=np.random.default_rng(29)
        variation=[]
        # Repeat endpoint PnP with +/-1.5 px per click, +/-2% focal, and assembly-offset uncertainty.
        for _ in range(500):
            cam=k.copy()
            cam[0,0]=cam[1,1]=k[0,0]*rng.uniform(.98,1.02)
            physical=end_model.copy()
            if row:
                physical[:2,0]+=rng.uniform(-1.5,1.5)
                physical[2,0]+=rng.uniform(-1.5,1.5)
                physical[3] += rng.uniform([-1,-2,-3],[1,2,3])
            a=optical_pose(plane,start_pixels+rng.uniform(-1.5,1.5,start_pixels.shape),cam,basis)
            b=optical_pose(physical,end_pixels+rng.uniform(-1.5,1.5,end_pixels.shape),cam,basis)
            if a and b:
                variation.append(np.array(b[:4])-a[:4])
        full=np.array(independent)
        # Fore/aft is largely unresolved by the short 17.5 mm vertical front-point separation.
        # Report independent rolling-angle agreement only on moving frames with all four markers.
        lim=9 if row==0 else 15
        moving=full[(full[:,0]>0)&(full[:,0]<lim)]
        corr=np.corrcoef(moving[:,6],moving[:,7])[0,1] if len(moving)>2 else None
        trials={w: scenario(active,initial,final,w) for w in [1.,2.,3.]}
        hips=hip_centres(points)
        sign_check=validate_sole(corners,points,hips,run,args,cal)
        hip_paths={w: scenario(hips[(hips[:,0]>=0)&(hips[:,0]<=30)],hips[0,1:5],hips[-1,1:5],w)
                   for w in [1.,2.,3.]}
        summary[run]=dict(endpoint_floor_xyz_yaw=d.tolist(),endpoint_independent_pnp_xyz_yaw=(opt_b[:4]-opt_a[:4]).tolist(),
                          pnp_start_end_rms_px=[opt_a[4],opt_b[4]],pnp_sensitivity_5_95=np.percentile(variation,[5,95],axis=0).tolist(),
                          sensitivity_accepted=len(variation),valid_active_frames=len(active),available_active_frames=sum(0<=t<=times[-1] for t in times),
                          latest_analysed_measurement_s=float(points[-1,0]),median_grid_rms_mm=float(np.median(active[:,5])),
                          pnp_moving_roll_vs_imu_r=corr,independent_moving_frames=len(moving),overlap_estimates=overlap,
                          coarse_xy_by_bin_width_mm={str(w):[v[-1].tolist() for v in paths] for w,paths in trials.items()},
                          hip_xyz_yaw_change=(hips[-1,1:5]-hips[0,1:5]).tolist(),sole_validation=sign_check,
                          hip_coarse_xy_by_bin_width_mm={str(w):[v[-1].tolist() for v in paths] for w,paths in hip_paths.items()})
        if row==1:
            summary[run]["hidden_right_inner_rear_model"]=hidden_heel(cal,corners,points,hips,[v[-2] for v in records],args.grid_mm)
        for panel,frame in enumerate(panels):
            idx=np.argmin(abs(points[:,0]-times[frame]))
            hp=hips[idx]
            roll,pitch=points[idx,6:8]
            ax=limbs.add_subplot(2,3,row*3+panel+1,projection="3d")
            for side,col,theta,side_sign in (("right","#cb632a",points[idx,9],1),("left","#26779b",points[idx,8],-1)):
                floor_points=lab_coordinates(corners[side],hp,roll,pitch-theta)
                ring=floor_points[[0,1,2,3,0]]
                ax.plot(*ring.T,color=col,lw=2.7)
                uv=floor_camera_projection(ring,cal,args.grid_mm)-[435,20]
                photo_axes[row,panel].plot(*uv.T,color=col,lw=.9)
                if frame in (0,end_frame):
                    observed=np.array(CLIPS[run][3 if frame==0 else 4])[(0 if side=="right" else 4):][:4]-[435,20]
                    photo_axes[row,panel].scatter(*observed.T,s=9,c="white",marker="x",linewidths=.7)
                joint=lab_coordinates([[side_sign*44,0,0]],hp,roll,pitch)[0]
                # Schematic leg connects the hip axis to its plate. Plate quad and four body
                # mounts use their CAD coordinates, wheel is a schematic circle centred on the CAD axis.
                axle=lab_coordinates([[side_sign*44,0,-65]],hp,roll,pitch-theta)[0]
                ax.plot(*np.array([joint,axle,floor_points.mean(0)]).T,color=col,lw=3)
            body_attachments=lab_coordinates(np.c_[-plane[:,0],plane[:,2]-10,8.75-plane[:,1]],hp,roll,pitch)
            ax.plot(*body_attachments[[0,1,3,2,0]].T,color="#4c575d",lw=3)
            wheel=np.linspace(0,2*np.pi,81)
            wheel_points=lab_coordinates(np.c_[33*np.cos(wheel),np.full(len(wheel),-14.),58+33*np.sin(wheel)],hp,roll,pitch)
            ax.plot(*wheel_points.T,color="#647077",lw=1.8)
            ax.plot(*hips[(hips[:,0]>=0)&(hips[:,0]<=hp[0]),1:3].T,zs=0.,color="#626871",lw=.8)
            ax.set(xlim=(-67,117),ylim=(-84,100),zlim=(0,190),xlabel="Right (mm)",ylabel="Toward (mm)",zlabel="Up (mm)",
                   title=f"Run {row+1}  |  "+("before motion" if frame==0 else f"{times[frame]:.2f} s"))
            ax.set_box_aspect((1,1,1))
            ax.set_xticks([-50,0,50,100])
            ax.set_yticks([-50,0,50,100])
            ax.set_zticks([0,50,100,150])
            ax.tick_params(labelsize=8)
            ax.view_init(elev=21,azim=-66)
        a,b,c=axes[row]
        for path,col,l in zip(hip_paths[2.],["#116889","#ab6d10","#31804f"],["observed","half yaw removed","all yaw removed"]):
            a.plot(*path.T,color=col,lw=1.7,label=l)
        a.set(xlabel="Mat right (mm)",ylabel="Toward camera (mm)",title=f"Run {row+1}  |  hip midpoint",aspect="equal")
        a.set_xlim((-8,41) if row==0 else (-7,74))
        a.legend(fontsize=8)
        b.plot(active[:,0],active[:,4]-initial[3],".",ms=2,color="#116889",label="Height-constrained")
        sel=(full[:,0]>=0)&(full[:,0]<=30)
        b.plot(full[sel,0],full[sel,4]-opt_a[3],".",ms=1.6,alpha=.4,color="#bb6121",label="Image-only PnP")
        b.set(xlabel="Measurement (s)",ylabel="Heading change (deg)",title="Yaw from the initial camera-facing heading")
        b.legend(fontsize=8)
        for j,col,l in [(1,"#19779d","right"),(2,"#39875a","toward camera"),(3,"#a76427","up (CAD contact)")]:
            c.plot(active[:,0],active[:,j]-initial[j-1],".",ms=2,color=col,label=l)
        c.set(xlabel="Measurement (s)",ylabel="Front bar displacement (mm)",title="3D translation in mat coordinates")
        c.legend(fontsize=8)
        for ax in (a,b,c):
            ax.grid(alpha=.25)
    figures.savefig(args.output/"body-trajectories.png",dpi=150)
    plt.close(figures)
    photos.suptitle("Original videos  |  circles: body fit, orange / blue: CAD foot rims, white crosses: observed corners")
    photos.savefig(args.output/"body-landmarks.png",dpi=145)
    plt.close(photos)
    limbs.suptitle("Reconstructed motion in a common floor frame  |  orange: right foot, blue: left foot, grey: torso and wheel outline")
    limbs.savefig(args.output/"articulated-3d.png",dpi=145,bbox_inches="tight",pad_inches=.25)
    plt.close(limbs)
    (args.output/"body-summary.json").write_text(json.dumps(summary,indent=2),encoding="utf8")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data",type=Path,default=Path("analysis/local"))
    parser.add_argument("--videos",type=Path,default=Path.home()/"Pictures/Camera Roll")
    parser.add_argument("--ground",type=Path,default=Path("analysis/local/20261129-ground"))
    parser.add_argument("--output",type=Path,default=Path("analysis/local/20261129-body3d"))
    parser.add_argument("--cad",type=Path,default=SOURCE)
    parser.add_argument("--grid-mm",type=float,default=10.)
    cv.setNumThreads(1)
    run(parser.parse_args())
