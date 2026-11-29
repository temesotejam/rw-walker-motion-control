"""Ground grid calibration and apparent sole-corner travel on two synchronized walkway clips.

Needs original MP4s, decoded RWLOGs, NumPy, OpenCV, Matplotlib and the known GLB.
The trial constants contain video-minus-measurement clock offsets, maximum residuals
from 36 LED transitions, and initial/settled image corners marked on frames at
measurement times 0 and 17 s. All computed paths are in the fixed camera's grid.
For the rim, vary both the optical threshold and timing. Separately allow either
endpoint to rise 3 mm. Those cases illustrate sensitivity, not confidence limits.
The instrument supplies no direct contact load measurement.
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

from analyze_energy_neutral_v14 import SOURCE, load_feet, reconstruct_sole_arcs
from replay_video_pose import measured_pose, rotate


# Four persistent material corners of each plate: outer/inner order on the image-left plate
# followed by the opposite plate. Points refer to the initial and settled native 1280x720 frames.
CLIPS = {
    "79914972": ("16_55_08", 7.255136, .024827,
                 [(540,368),(631,380),(630,435),(539,425),(654,381),(744,368),(748,425),(655,436)],
                 [(550,449),(641,445),(683,518),(580,522),(659,439),(757,414),(802,483),(705,511)]),
    "196563077": ("16_57_04", 7.880850, .033005,
                  [(518,368),(611,380),(609,435),(517,425),(633,381),(719,368),(726,425),(633,436)],
                  [(675,552),(716,505),(852,531),(835,583),(696,488),(734,435),(864,456),(848,518)]),
}
# Right plate inner/front material rim. Two 2D edge directions point INTO this same plate.
# Start = support assistance, end = mechanical zero or closest to it on the failed return.
WINDOWS = {
    "79914972": [(6.609,6.751,(654,486),((-1,-.07),(-.4,-1))),
                 (8.229,8.509,(677,510),((-1,0),(-.54,-1)))],
    "196563077": [(11.428,11.652,(773,532),((-.92,.45),(-.98,-.4))),
                  (13.073,13.245,(845,531),((-.7,.7),(-1,-.24)))],
}
# Physical inner-rear right vertex beside the white fiducial, visible in trial 1.
# In trial 2 the shank covers this vertex; the visible front edge has a different material identity.
REAR_SEEDS = {"79914972": ((633,427), (638,446), (641,445))}


def quadratic_peak(values, axis):
    i = np.argmax(values)
    if i in (0, len(values)-1) or np.ptp(values) < 4:
        return None
    curvature = values[i-1] - 2*values[i] + values[i+1]
    return axis[i] + (.5*(values[i-1]-values[i+1])/curvature if curvature else 0)


def grid_calibration(frame):
    # Seed the major lattice (fine subdivisions are not full squares), then localize edges.
    green = frame[:,:,1].astype(float)
    world, image = [], []
    rows = (381,390,399,409,420,431,442,454,467,480,494,508,523,539,556,574,592,612,633)
    for iy, line_y in enumerate(rows):
        for ix in range(-8,9):
            x = round(632 + (line_y-454)*.0076 + ix*(24.03+(line_y-454)*.0445))
            y = round(line_y-(x-632)*.002)
            if not 369<=x<=912 or (y<440 and 505<x<760) or (y>584 and not 563<=x<=855):
                continue
            if green[y,x] <= max(60, float(frame[y,x,2])+12):
                continue
            xs, ys = np.arange(x-4,x+5), np.arange(y-4,y+5)
            px = quadratic_peak(green[y-3:y+4,xs].mean(0), xs)
            py = quadratic_peak(green[ys,x-7:x+8].mean(1), ys)
            if px is not None and py is not None:
                image.append((px,py))
                world.append((ix,iy-7))
    xy, uv = np.array(world, float), np.array(image, float)
    held = np.arange(len(xy))%4 == 0
    if held.sum() < 40:
        raise ValueError("Insufficient visible grid intersections")
    h, _ = cv.findHomography(xy[~held], uv[~held], cv.RANSAC, .9)
    errors = np.linalg.norm(cv.perspectiveTransform(xy[held,None,:], h)[:,0,:]-uv[held],axis=1)
    # Square pixel model, central principal point and equal physical grid-axis lengths.
    height,width = frame.shape[:2]
    cx,cy = width/2,height/2
    a,b = (np.array([[1,0,-cx],[0,1,-cy],[0,0,1.]])@h)[:,:2].T
    focal = np.sqrt((a[:2]@a[:2]-b[:2]@b[:2])/(b[2]**2-a[2]**2))
    k = np.array([[focal,0,cx],[0,focal,cy],[0,0,1.]])
    axes = np.linalg.inv(k)@h
    up = -np.cross(axes[:,0],axes[:,1])
    up /= np.linalg.norm(up)
    z_col = (k@up)*np.mean(np.linalg.norm(axes[:,:2],axis=0))
    if np.percentile(errors,90)>1.2 or not 800<focal<1100:
        raise ValueError("Floor geometry outside the calibrated camera setup")
    cal = dict(grid_to_pixel=h.tolist(), pixel_to_grid=np.linalg.inv(h).tolist(),
               f_px_equal_axis_norm=focal, height_column=z_col.tolist(), n_train=int((~held).sum()),
               n_test=int(held.sum()), held_out_median_px=np.median(errors),
               held_out_p90_px=np.percentile(errors,90), axes="major squares, X right and Y toward camera")
    return cal


def ground(cal, pixels, height_cells=0.):
    uv = np.atleast_2d(pixels).astype(float)
    inv = np.array(cal["pixel_to_grid"])
    ray = np.c_[uv,np.ones(len(uv))]@inv.T
    up = inv @ np.array(cal["height_column"])
    z = np.broadcast_to(height_cells, (len(uv),))[:,None]
    return ray[:,:2]*(1+up[2]*z)/ray[:,2:] - z*up[:2]


def plate_scale(cal,feet,initial):
    xyz=[]
    for side in ("right","left"):
        p=feet[side]
        x0,y0,z0 = p.min(0)
        x1,y1,_ = p.max(0)
        for x,y in ((x1,y1),(x0,y1),(x0,y0),(x1,y0)):
            zs = p[(abs(p[:,0]-x)<.03)&(abs(p[:,1]-y)<.03),2]
            xyz.append((x,y,zs.min()-z0))
    p=np.array(xyz)
    results=[]
    for rim_offset in (0.,.75,1.50):
        errors=[]
        scales=np.arange(8,12.005,.01)
        for scale in scales:
            obs = ground(cal,initial,(p[:,2]+rim_offset)/scale)
            dst=obs-obs.mean(0)
            src=-(p[:,:2]-p[:,:2].mean(0))/scale
            u,_,v=np.linalg.svd(src.T@dst)
            errors.append(np.sqrt(np.mean(np.sum((src@(u@v)-dst)**2,axis=1))))
        i=np.argmin(errors)
        results.append((round(float(scales[i]),3),float(errors[i])))
    return results


def edge_corner(frame,guess,directions,threshold):
    x,y=np.int32(guess)
    patch=frame[y-42:y+43,x-42:x+43].astype(np.int16)
    mask=np.uint8(patch[:,:,1]-patch[:,:,2]>threshold)
    mask=cv.morphologyEx(mask,cv.MORPH_CLOSE,np.ones((3,3),np.uint8))
    points=np.flip(np.argwhere(cv.Canny(mask*255,50,100)),axis=1)+[x-42,y-42]
    lines, axes=[],[]
    for vector in directions:
        d=np.array(vector,float)
        d/=np.linalg.norm(d)
        normal=np.array([-d[1],d[0]])
        off,along=(points-guess)@normal,(points-guess)@d
        select=points[(along>5)&(along<27)&(abs(off)<7)]
        if len(select)<7:
            return None
        line=cv.fitLine(select.astype(np.float32),cv.DIST_WELSCH,0,.01,.01).ravel()
        if abs(line[:2]@d)<.94:
            return None
        normal=np.array([-line[1],line[0]])
        lines.append([*normal,normal@line[2:]])
        axes.append(line[:2]*np.sign(line[:2]@d))
    coeff=np.array(lines)
    if abs(np.linalg.det(coeff[:,:2]))<.15:
        return None
    corner=np.linalg.solve(coeff[:,:2],coeff[:,2])
    return (corner,axes) if np.linalg.norm(corner-guess)<=9 else None


def track_rim(frames,reference,pos,directions,threshold):
    gray=[cv.cvtColor(frame,cv.COLOR_BGR2GRAY) for frame in frames]
    seed = edge_corner(frames[reference], np.array(pos, float), directions, threshold)
    p, dirs = seed or (np.array(pos, float), directions)
    coords,fit=np.zeros((len(frames),2)),np.zeros(len(frames),bool)
    coords[reference]=p
    fit[reference] = seed is not None
    for direction in (-1,1):
        current,axes=p,dirs
        for j in range(reference+direction, -1 if direction<0 else len(frames), direction):
            previous=current.astype(np.float32).reshape(1,1,2)
            guess,ok,_=cv.calcOpticalFlowPyrLK(gray[j-direction],gray[j],previous,None,winSize=(15,15),maxLevel=2)
            if not ok.item():
                raise ValueError("Rim tracking lost")
            guess=guess.ravel()
            estimate=edge_corner(frames[j],guess,axes,threshold)
            if estimate:
                current,axes=estimate
                fit[j]=True
            else:
                current=guess
            coords[j]=current
    return coords,fit


def board_heading(pair):
    plates=pair.reshape(2,4,2)
    axis=plates[:,2:,:].mean((0,1))-plates[:,:2,:].mean((0,1))
    return np.degrees(np.arctan2(axis[0],axis[1]))


def samples(cap, offset, start, end):
    cap.set(cv.CAP_PROP_POS_MSEC,(start+offset)*1000)
    frames,times=[],[]
    while True:
        ok,frame=cap.read()
        t=cap.get(cv.CAP_PROP_POS_MSEC)/1000-offset
        if not ok or t>end:
            break
        frames.append(frame)
        times.append(t)
    return frames,np.array(times)


def stationary_check(cap, offset, corners, elapsed, cal, mm_per_cell):
    """Same visible corner, tracking procedure and duration after both feet have settled."""
    start = 24.0
    frames, times = samples(cap, offset, start - .06, start + elapsed + .05)
    begin = np.argmin(abs(times - start))
    end = np.argmin(abs(times - start - elapsed))
    corners = np.asarray(corners)
    directions = corners[[1,3]] - corners[2]
    control = []
    for threshold in (18,25,32):
        coords, fitted = track_rim(frames, begin, corners[2], directions, threshold)
        xy = ground(cal, coords) * mm_per_cell
        distance = np.linalg.norm(xy[begin:end+1] - xy[begin], axis=1)
        control.append(dict(threshold=threshold, net_mm=distance[-1], max_mm=max(distance),
                            edge_refit_fraction=fitted[begin:end+1].mean()))
    return control


def minimums(soles,body,feet,t,foot_sign=-1):
    roll,pitch=[np.interp(t*1000,body[:,0],body[:,i]) for i in (1,2)]
    mins,coords={},{}
    for i,side in enumerate(("left","right"),1):
        angle=np.interp(t*1000,feet[:,0],feet[:,i])
        # CAD +Y points back. A positive logged leg angle swings the foot forward.
        cloud=rotate(soles[side],pitch+foot_sign*angle,roll)
        index=np.argmin(cloud[:,2])
        mins[side]=cloud[index,2]
        coords[side]=soles[side][index]
    return mins["left"]-mins["right"],coords["right"]


def marker_basis(frame, seed, threshold):
    """Local centroid and two principal image axes of the entire rear-foot white fiducial."""
    x, y = seed
    origin = np.array([x-25, y-18])
    patch = frame[y-18:y+31, x-25:x+13].astype(float)
    mask = np.uint8((patch.min(2) >= threshold) & (np.ptp(patch, axis=2) < 63))
    _, labels, stats, _ = cv.connectedComponentsWithStats(mask)
    marker = 1 + np.argmax(stats[1:,cv.CC_STAT_AREA])
    points = np.argwhere(labels == marker)[:,::-1] + origin
    if not 25 <= len(points) <= 330:
        raise ValueError("White rear fiducial not fully visible")
    variance, axes = np.linalg.eigh(np.cov(points.T))
    axes[:,1] *= np.sign(axes[0,1])
    axes[:,0] *= np.sign(axes[1,0])
    return points.mean(0), axes*np.sqrt(variance)


def endpoint_sensitivity(cal, coords, times, start, end, clock, scale):
    cases = []
    for lag in (-clock,0,clock):
        b, e = (np.argmin(abs(times-t-lag)) for t in (start,end))
        for h0,h1 in ((0,0),(0,3),(3,0),(3,3)):
            xy = ground(cal,coords[[b,e]],[h0/scale,h1/scale])
            cases.append(dict(shift_s=lag,height_start_mm=h0,height_end_mm=h1,
                              net_mm=scale*np.linalg.norm(xy[1]-xy[0])))
    return cases


def rear_motion(frames, times, start, end, seed, clock, cal, scale):
    begin, finish = (np.argmin(abs(times-t)) for t in (start,end))
    cases, results = [], []
    for threshold in (125,150,175):
        observed = [marker_basis(frame, seed, threshold) for frame in frames]
        center, basis = observed[begin]
        local_vertex = np.linalg.solve(basis, seed-center)
        coords = np.asarray([c + shape @ local_vertex for c,shape in observed])
        xy = ground(cal, coords)*scale
        motion = np.linalg.norm(xy-xy[begin], axis=1)
        tag = ground(cal,[c for c,_ in observed])*scale
        results.append(dict(threshold=threshold, net_mm=motion[finish],
                            marker_center_net_mm=np.linalg.norm(tag[finish]-tag[begin])))
        cases.extend(endpoint_sensitivity(cal, coords, times, start, end, clock, scale))
        if threshold == 150:
            nominal = coords, motion
    zero_height = [c["net_mm"] for c in cases if c["height_start_mm"] == c["height_end_mm"] == 0]
    all_heights = [c["net_mm"] for c in cases]
    report = dict(visibility="visible at white marker", nominal_net_mm=results[1]["net_mm"],
                  thresholds=results, threshold_and_clock_net_mm_range=[min(zero_height),max(zero_height)],
                  threshold_clock_and_0_to_3mm_endpoint_height_range_mm=[min(all_heights),max(all_heights)])
    return report, nominal


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data",type=Path,default=Path("analysis/local"))
    parser.add_argument("--videos",type=Path,default=Path.home()/"Pictures/Camera Roll")
    parser.add_argument("--cad",type=Path,default=SOURCE)
    parser.add_argument("--out",type=Path,default=Path("analysis/local/20261129-ground"))
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    feet,_,_=load_feet(args.cad)
    soles,_=reconstruct_sole_arcs(feet)
    report={}
    fig,axes=plt.subplots(2,2,figsize=(10.8,7.7),layout="constrained")
    for col,(run,(name,offset,clock,initial,settled)) in enumerate(CLIPS.items()):
        cap=cv.VideoCapture(str(args.videos/("WIN_20261129_"+name+"_Pro.mp4")))
        ok,reference=cap.read()
        if not ok or reference.shape[:2]!=(720,1280):
            raise ValueError("Expected the original native video")
        cal=grid_calibration(reference)
        (args.out/(run+"-calibration.json")).write_text(json.dumps(cal,indent=2))
        scale_fits=plate_scale(cal,feet,initial)
        mm_per_cell=scale_fits[1][0]
        g0,g1=ground(cal,initial),ground(cal,settled)
        shift=g1.mean(0)-g0.mean(0)
        result=dict(scale_mm_per_major_square_and_rms_in_cells=scale_fits,footprint_shift_cells=shift.tolist(),
                    footprint_heading_change_deg=float(board_heading(g1)-board_heading(g0)),windows=[],
                    rear_corner_windows=[], front_corner_material="right inner front; CAD y=-28 mm",
                    cad_sign="body pitch minus forward-positive measured foot angle")
        start, end = WINDOWS[run][-1][:2]
        control = stationary_check(cap, offset, settled, end - start, cal, mm_per_cell)
        result["stationary_same_corner_24s"] = control
        if run in REAR_SEEDS:
            static_end = 24 + end-start
            still, times = samples(cap,offset,23.89,static_end+.10)
            result["stationary_rear_corner_24s"], _ = rear_motion(
                still,times,24,static_end,REAR_SEEDS[run][2],clock,cal,mm_per_cell)
        else:
            result["stationary_rear_corner_24s"] = dict(visibility="occluded by shank",nominal_net_mm=None)
        ax=axes[0,col]
        for pair,color,label in ((g0,"#4e6e82","Start"),(g1,"#c05c36","Settled")):
            for i,poly in enumerate(pair.reshape(2,4,2)):
                poly=np.vstack((poly,poly[0]))
                ax.plot(poly[:,0],poly[:,1],color=color,label=label if i==0 else None)
        ax.set(aspect="equal",title="Trial "+str(col+1)+"   "+run,xlabel="Right (grid squares)",ylabel="Toward camera (grid squares)")
        ax.legend(fontsize=8)
        ax.grid(alpha=.25)
        body,foot=measured_pose(args.data/run/"decoded")
        rows=[]
        for k,(start,end,pos,dirs) in enumerate(WINDOWS[run]):
            frames,times=samples(cap,offset,start-.11,end+.10)
            begin=int(np.argmin(abs(times-start)))
            finish=int(np.argmin(abs(times-end)))
            model=[minimums(soles,body,foot,t) for t in times]
            other_sign = [minimums(soles,body,foot,t,1) for t in times[begin:finish+1]]
            if run in REAR_SEEDS:
                rear, (rear_uv,rear_mm) = rear_motion(frames,times,start,end,REAR_SEEDS[run][k],
                                                       clock,cal,mm_per_cell)
                axes[1,col].plot((times-start)*1000,rear_mm,".--",ms=3,color=("tab:blue","tab:orange")[k],
                                 label=("Rear, earlier","Rear, final")[k])
            else:
                rear = dict(visibility="occluded by shank",nominal_net_mm=None)
                rear_uv = None
            for label, values in (("forward_positive_CAD",model[begin:finish+1]),("opposite_sign_CAD",other_sign)):
                gaps, points = zip(*values)
                rear[label] = dict(left_minus_right_lowest_mm=[min(gaps),max(gaps)],
                                   right_material_min_mm=np.min(points,axis=0).tolist(),
                                   right_material_max_mm=np.max(points,axis=0).tolist())
            result["rear_corner_windows"].append(dict(start_s=start,end_s=end,**rear))
            results,sensitivity=[],[]
            for threshold in (18,25,32):
                coords,fit=track_rim(frames,begin,pos,dirs,threshold)
                floor=ground(cal,coords)
                delta=floor[finish]-floor[begin]
                results.append(dict(threshold=threshold,dx_cells=delta[0],dy_cells=delta[1],norm_cells=np.linalg.norm(delta)))
                sensitivity.extend(endpoint_sensitivity(cal,coords,times,start,end,clock,mm_per_cell))
                if threshold!=25:
                    continue
                # Compare the same visible front rim accounting for its height above the rear.
                # Both endpoints share x and z in the local right sole. This correction
                # assumes the inner-rear material point lies on the mat at both times.
                tt = 1000*times[[begin,finish]]
                roll = np.interp(tt,body[:,0],body[:,1])
                pitch = np.interp(tt,body[:,0],body[:,2]) - np.interp(tt,foot[:,0],foot[:,2])
                span = np.ptp(soles["right"][:,1])
                dz = -span*np.sin(np.deg2rad(pitch))*np.cos(np.deg2rad(roll))
                corrected = ground(cal,coords[[begin,finish]],dz/mm_per_cell)*mm_per_cell
                front_geometry = dict(front_minus_rear_height_mm=dz.tolist(),
                                      xy_change_mm_assuming_rear_at_ground=(corrected[1]-corrected[0]).tolist())
                for i,(t,uv,xy,(gap,point),refit) in enumerate(zip(times,coords,floor,model,fit)):
                    heel = list(rear_uv[i]) if rear_uv is not None else ["",""]
                    rows.append([k,t,*uv,*xy,gap,*point,int(refit),*heel])
                overlay=[]
                for j in sorted(set([begin,(begin+finish)//2,finish])):
                    frame=frames[j].copy()
                    u,v=np.rint(coords[j]).astype(int)
                    cv.drawMarker(frame,(u,v),(0,210,255),cv.MARKER_CROSS,16,1,cv.LINE_AA)
                    if rear_uv is not None:
                        cv.drawMarker(frame,tuple(np.rint(rear_uv[j]).astype(int)),
                                      (255,80,210),cv.MARKER_CROSS,13,1,cv.LINE_AA)
                    x,y=pos
                    crop=frame[y-70:y+61,x-95:x+96].copy()
                    cv.putText(crop,"%.3f s"%times[j],(3,16),cv.FONT_HERSHEY_SIMPLEX,.46,(80,225,255),1,cv.LINE_AA)
                    overlay.append(crop)
                cv.imwrite(str(args.out/f"{run}-rim-{k}.jpg"),np.hstack(overlay))
                ax=axes[1,col]
                mm=mm_per_cell*np.linalg.norm(floor-floor[begin],axis=1)
                ax.plot((times-start)*1000,mm,marker=".",color=("tab:blue","tab:orange")[k],
                        label=("Front, earlier","Front, final")[k])
                ax.plot((times[finish]-start)*1000,mm[finish],"ko",ms=3)
            gaps=[g for g,_ in model[begin:finish+1]]
            contact=np.stack([p for _,p in model[begin:finish+1]])
            result["windows"].append(dict(start_s=start,end_s=end,first_frame_s=times[begin],last_frame_s=times[finish],
                      cadence_span_s=(times[finish]-times[begin]),corner_threshold_results=results,
                      front_geometry=front_geometry,
                      cad_left_minus_right_lowest_mm=[min(gaps),max(gaps)],
                      right_sole_material_min_mm=contact.min(0).tolist(),right_sole_material_max_mm=contact.max(0).tolist(),
                      threshold_and_clock_net_mm_range=[min(v["net_mm"] for v in sensitivity if v["height_start_mm"]==v["height_end_mm"]==0),
                                                        max(v["net_mm"] for v in sensitivity if v["height_start_mm"]==v["height_end_mm"]==0)],
                      threshold_clock_and_0_to_3mm_endpoint_height_range_mm=[min(v["net_mm"] for v in sensitivity),max(v["net_mm"] for v in sensitivity)]))
        ax=axes[1,col]
        ax.set(xlabel="Time from right approach decision (ms)",ylabel="Apparent rim displacement (mm)")
        ax.grid(alpha=.25)
        ax.axhline(control[1]["net_mm"], color="#777", ls=":", lw=1.5, label="Stationary front")
        if run not in REAR_SEEDS:
            ax.text(.04,.78,"Rear corner occluded",transform=ax.transAxes,color="#666")
        ax.legend(fontsize=7,ncol=2,loc="upper left")
        cap.release()
        with (args.out/(run+"-rim.csv")).open("w",newline="") as stream:
            writer=csv.writer(stream)
            writer.writerow(("window","measurement_s","u","v","floor_x_cells","floor_y_cells","left_minus_right_min_height_mm",
                             "right_lowest_cad_x_mm","right_lowest_cad_y_mm","right_lowest_cad_z_mm","edge_refined",
                             "rear_u","rear_v"))
            writer.writerows(rows)
        report[run]=result
    (args.out/"ground-summary.json").write_text(json.dumps(report,indent=2))
    fig.savefig(args.out/"ground-foot-motion.png",dpi=150)
    plt.close(fig)


if __name__=="__main__":
    main()
