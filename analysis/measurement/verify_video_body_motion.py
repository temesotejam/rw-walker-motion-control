"""Recover camera-relative body motion without an IMU input, then compare against the IMU.

python analysis/measurement/verify_video_body_motion.py --data analysis/local \
    --output analysis/local/visual-energy-20261129

Inputs are the original local videos and decoded RWLOGs. The accompanying JSON holds
the archived LED clock envelopes and optical annotations. Seed positions are in a
512-pixel wide reference image. The four circles
are on the front faces of CAD solids 08 and 17. The separate centre LED is held out.
The source video, CAD, local derived tables and figures are never uploaded.
"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze_energy_neutral_v14 import SOURCE
from replay_video_pose import load_meshes, measured_pose


SEEDS = {
    "105712643": [(175, 57.5), (316, 57.5), (175, 86), (316, 86), (245, 64.5)],
    "302756926": [(190.5, 61.5), (331.5, 61), (191, 90), (331.5, 90), (261, 68.5)],
}
FOCALS = (360, 460, 560)  # Uncalibrated horizontal focal length at width 512.
INPUTS = Path(__file__).with_name("video_validation_inputs.json")


def recording_annotations(run):
    reference = json.loads(INPUTS.read_text(encoding="utf8"))
    recording = reference["optical"][run]
    events = [dict(zip(reference["event_columns"], row)) for row in recording["events"]]
    bands = {row[0]: dict(zip(reference["foot_edge_columns"], row)) for row in recording["foot_edges"]}
    return recording["clock"], events, bands


def read_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def write_rows(path, rows):
    with path.open("w", newline="", encoding="utf8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def cad_plate(source):
    meshes = {index: pts for index, pts, _ in load_meshes(source, np.zeros(3))}
    centres = []
    for part in (17, 8):
        pts = meshes[part]
        front = pts[np.isclose(pts[:, 1], pts[:, 1].min(), atol=.05)]
        for ring in (front[front[:, 2] > 90], front[front[:, 2] < 90]):
            centres.append((ring.min(0) + ring.max(0)) / 2)
    # Object axes follow the reference image: x right, y down, z into the image.
    cad = np.array(centres)[[0, 2, 1, 3]]
    cad -= cad.mean(0)
    return np.column_stack((-cad[:, 0], -cad[:, 2], cad[:, 1]))


def refine_ring(gray, seed, scale):
    """Refine the initial pointer using radial gradient magnitudes around a circular head."""
    gy, gx = np.gradient(gray.astype(float))
    theta = np.arange(0, 2*np.pi, np.pi/24)
    uv = np.column_stack((np.cos(theta), np.sin(theta)))
    best = (-np.inf, None)
    for dx in np.arange(-1.5, 1.51, .25):
        for dy in np.arange(-1.5, 1.51, .25):
            for radius in np.arange(4.5, 7.01, .5):
                centre = (np.asarray(seed) + [dx, dy]) * scale
                x, y = np.rint(centre + uv * radius * scale).astype(int).T
                score = np.median(np.abs(gx[y, x]*uv[:, 0] + gy[y, x]*uv[:, 1]))
                if score > best[0]:
                    best = score, centre
    return best[1]


def peak_offset(a, b, c):
    denom = a - 2*b + c
    return float(np.clip(.5 * (a - c) / denom, -.6, .6)) if denom < -1e-6 else 0.


def track_template(gray, patch, prev, scale):
    # Absolute reference patches avoid accumulating frame-to-frame drift.
    r = patch.shape[0]//2
    margin = round(10*scale)
    cx, cy = np.rint(prev).astype(int)
    x, y = max(0, cx-margin-r), max(0, cy-margin-r)
    window = gray[y:cy+margin+r+1, x:cx+margin+r+1]
    if min(np.subtract(window.shape, patch.shape)) < 2:
        return prev, 0.
    scores = cv2.matchTemplate(window, patch, cv2.TM_CCOEFF_NORMED)
    _, score, _, (i, j) = cv2.minMaxLoc(scores)
    ox = peak_offset(*scores[j, i-1:i+2]) if 0 < i < scores.shape[1]-1 else 0.
    oy = peak_offset(*scores[j-1:j+2, i]) if 0 < j < scores.shape[0]-1 else 0.
    return np.array([x+i+r+ox, y+j+r+oy]), score


def pose(cad, pts, focal):
    K = np.array([[focal, 0., 255.5], [0., focal, 143.5], [0., 0., 1.]])
    ok, rv, tv = cv2.solvePnP(cad, pts, K, None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or tv[2, 0] <= 0:
        raise ValueError("No front-camera pose")
    projected = cv2.projectPoints(cad, rv, tv, K, None)[0][:, 0]
    rms = np.sqrt(np.mean(np.sum((projected-pts)**2, axis=1)))
    return tv.ravel(), rv.ravel(), rms


def tilt(points):
    across = np.mean(points[[1, 3]] - points[[0, 2]], axis=0)
    return np.rad2deg(np.arctan2(across[1], across[0]))


def floor_check(reference, current, corners):
    """Check for zoom or drift of the stationary mat, independent of the body fit."""
    if corners is None or len(corners)<8:
        return {}
    options = dict(winSize=(17,17), maxLevel=2)
    dst, ok, _ = cv2.calcOpticalFlowPyrLK(reference,current,corners,None,**options)
    back, ok2, _ = cv2.calcOpticalFlowPyrLK(current,reference,dst,None,**options)
    usable = ok.ravel().astype(bool) & ok2.ravel().astype(bool) & (np.linalg.norm((back-corners)[:,0],axis=1)<.7)
    if usable.sum()<8:
        return {}
    a, b = corners[usable,0], dst[usable,0]
    affine, good = cv2.estimateAffinePartial2D(a,b,method=cv2.RANSAC,ransacReprojThreshold=1.)
    if affine is None or good.sum()<8 or np.ptp(a[good.ravel()>0,0])<160:
        return {}
    p = np.array([255.5,143.5])
    return dict(floor_n=int(good.sum()),floor_scale=float(np.linalg.norm(affine[:,0])),
                floor_drift_px=float(np.linalg.norm(affine[:,:2]@p+affine[:,2]-p)))


def track(run, folder, cad, end_ms):
    video = folder/"sync/source=dv.mp4"
    capture = cv2.VideoCapture(str(video))
    if not capture.isOpened():
        raise ValueError(f"Cannot open {video}")
    output, midview = [], None
    while True:
        ok, frame = capture.read()
        if not ok or capture.get(cv2.CAP_PROP_POS_MSEC) > end_ms:
            break
        width = min(frame.shape[1], 1024)
        scale = width/512
        gray = cv2.cvtColor(cv2.resize(frame, (width, round(288*scale)), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        floor_gray = cv2.resize(gray,(512,288),interpolation=cv2.INTER_AREA)
        if not output:
            pts = np.array([refine_ring(gray, p, scale) for p in SEEDS[run][:4]] + [np.array(SEEDS[run][4])*scale])
            r = round(9*scale)
            templates = [cv2.getRectSubPix(gray,(2*r+1,2*r+1),tuple(p.astype(float))) for p in pts]
            reference = pts.copy()/scale
            initial_floor = floor_gray.copy()
            mask = np.zeros((288,512),np.uint8)
            mask[230:282,12:147] = 255
            mask[230:282,367:500] = 255
            corners = cv2.goodFeaturesToTrack(initial_floor,160,.015,5,mask=mask)
        tracked, scores = zip(*(track_template(gray, template, p, scale) for template, p in zip(templates, pts)))
        pts = np.array(tracked)
        pixels = pts/scale
        H = cv2.getPerspectiveTransform(reference[:4].astype("float32"), pixels[:4].astype("float32"))
        led = cv2.perspectiveTransform(reference[4:].reshape(-1,1,2), H)[0, 0]
        row = dict(frame=int(capture.get(1))-1, video_ms=capture.get(cv2.CAP_PROP_POS_MSEC),
                   clockwise_deg=tilt(pixels[:4]), min_head_ncc=min(scores[:4]), led_ncc=scores[4],
                   led_error_px=float(np.linalg.norm(led-pixels[4])),
                   floor_n=0, floor_scale=np.nan, floor_drift_px=np.nan)
        if row["frame"] % 10 == 0:
            row.update(floor_check(initial_floor,floor_gray,corners))
        for i, (x, y) in enumerate(pixels):
            row.update({f"x{i}_px": x, f"y{i}_px": y})
        for f in FOCALS:
            t, rotvec, rms = pose(cad, pixels[:4], f)
            row.update({f"{k}_{f}_mm": v for k, v in zip("xyz", t)})
            row[f"fit_{f}_px"] = rms
            if f==460:
                row.update({f"rotvec_{k}_rad":v for k,v in zip("xyz",rotvec)})
        output.append(row)
        if row["frame"] == 200:
            midview = cv2.resize(frame,(512,288),interpolation=cv2.INTER_AREA)
            for i, p in enumerate(pixels):
                cv2.circle(midview,tuple(np.rint(p).astype(int)),7 if i<4 else 5,(0,210,255) if i<4 else (245,245,245),1,cv2.LINE_AA)
    capture.release()
    return output, midview


def analyze(folder, run, cad, out):
    (clock_lo, clock_hi, clocks), opt, _ = recording_annotations(run)
    end = float(opt[-1]["video_confirmed_ms"]) + 150.
    rows, midview = track(run, folder, cad, end)
    t = np.array([r["video_ms"] for r in rows])
    clock = np.array(clocks)
    def log_times(vid):
        return clock[:,0,None]*np.atleast_1d(vid) + clock[:,1,None]
    ts = np.median(log_times(t),axis=0)
    imu, _ = measured_pose(folder/"decoded")
    # Use the same unshifted LED-clock midpoint for timing; zero each sensor once at run start.
    def sensor_angle(timing):
        angles = np.interp(timing,imu[:,0],imu[:,1],left=np.nan,right=np.nan)
        i = np.clip(np.searchsorted(imu[:,0],timing),1,len(imu)-1)
        return np.where(imu[i,0]-imu[i-1,0]<=15.,angles,np.nan)
    imu_deg = sensor_angle(ts)
    angles = np.array([r["clockwise_deg"] for r in rows])
    quality = np.array([r["min_head_ncc"]>=.6 and r["fit_460_px"]<=1.5 for r in rows])
    valid = quality & np.isfinite(imu_deg) & (t>=clock_lo) & (t<=clock_hi)
    start = int(np.flatnonzero(valid)[0])
    visual = angles - angles[start]
    imu_deg -= imu_deg[start]
    for i, row in enumerate(rows):
        row.update(log_ms_mid=ts[i], led_anchored=int(clock_lo<=t[i]<=clock_hi), pose_accepted=int(quality[i]),
                   img_clockwise_relative_deg=visual[i], imu_lateral_relative_deg=imu_deg[i])
    write_rows(out/f"{run}-camera-pose.csv", rows)
    events = []
    for e in opt:
        lo, hi = int(e["frame_lo"]), int(e["frame_hi"])
        idx = np.arange(hi, hi+3)
        if idx[-1]>=len(rows) or not valid[idx].all():
            continue
        rate_img = np.polyfit(t[idx]/1000, visual[idx], 1)[0]
        rate_log = np.polyfit(ts[idx]/1000, imu_deg[idx], 1)[0]
        alternative_rates = []
        for times in log_times(t[idx]):
            sensor = sensor_angle(times)
            if np.isfinite(sensor).all():
                alternative_rates.append(float(np.polyfit(times/1000,sensor,1)[0]))
        r = dict(run=run, frame_lo=lo, frame_hi=hi, side=e["apparent_lower_side_after"],
                 video_ms=t[hi], window_ms=t[idx[-1]]-t[hi], camera_clockwise_rate_dps=rate_img,
                 imu_rate_dps=rate_log,log_start_ms=ts[idx[0]],log_end_ms=ts[idx[-1]],
                 camera_logger_rate_dps=-rate_img,imu_clock_vertex_count=len(alternative_rates),
                 imu_clock_min_dps=min(alternative_rates, default=np.nan),
                 imu_clock_max_dps=max(alternative_rates, default=np.nan))
        for f in FOCALS:
            for k in "xyz":
                key = f"{k}_{f}_mm"
                r[f"delta_{key}"] = rows[idx[-1]][key]-rows[idx[0]][key]
        events.append(r)
    # Compare equal-phase poses one full alternation apart, reducing rocking-induced depth changes.
    cycles = []
    event_index = {int(v["frame_hi"]):i for i,v in enumerate(opt)}
    for i, event in enumerate(events):
        future = next((v for v in events[i+1:] if v["side"]==event["side"]), None)
        if future and event_index[future["frame_hi"]]-event_index[event["frame_hi"]]!=2:
            future = None
        later_frame = future["frame_hi"] if future else None
        event["next_same_side_frame"] = later_frame
        if later_frame is not None:
            cycles.append(event)
        for f in FOCALS:
            key = f"z_{f}_mm"
            event[f"same_side_cycle_dz_{f}_mm"] = rows[later_frame][key]-rows[event["frame_hi"]][key] if future else np.nan
    base = (t>=100) & (t<=1000) & quality
    led_errors = [r["led_error_px"] for r,keep in zip(rows,valid) if keep and r["led_ncc"]>=.85]
    floor = [r for r,keep in zip(rows,valid) if keep and r["floor_n"]>=8]
    def net_displacement(axis,f):
        z = np.array([r[f"{axis}_{f}_mm"] for r,b in zip(rows,valid) if b])
        return float(z[-1]-z[0])
    matched = [r for r in events if np.sign(r["imu_rate_dps"])==np.sign(r["camera_logger_rate_dps"])]
    metrics = dict(run=run, n_frames=len(rows), anchors_video_ms=[clock_lo,clock_hi],
                   n_accepted=int(quality.sum()), n_synced=int(valid.sum()), n_rate_events=len(events),
                   tilt_corr_logger_sign=float(np.corrcoef(-visual[valid],imu_deg[valid])[0,1]),
                   tilt_mae_deg=float(np.mean(np.abs(visual[valid]+imu_deg[valid]))),
                   rate_direction_matches=len(matched),
                   same_side_cycles=len(cycles),
                   cycles_approaching_for_all_focals=sum(all(v[f"same_side_cycle_dz_{f}_mm"]<0 for f in FOCALS) for v in cycles),
                   rate_mae_dps=float(np.mean([abs(r["camera_logger_rate_dps"]-r["imu_rate_dps"]) for r in events])),
                   rate_sign_matches_all_clock_vertices=int(sum(r["imu_clock_vertex_count"]==len(clocks) and
                      min(r["imu_clock_min_dps"]*r["camera_logger_rate_dps"],r["imu_clock_max_dps"]*r["camera_logger_rate_dps"])>0 for r in events)),
                   axis_net_xyz_mm_by_focal={f:[net_displacement(k,f) for k in "xyz"] for f in FOCALS},
                   camera_comparison_duration_s=float(np.ptp(t[valid])/1000),
                   floor_zoom_checks=len(floor),
                   floor_max_scale_error=float(max((abs(r["floor_scale"]-1) for r in floor),default=np.nan)),
                   floor_max_drift_px=float(max((r["floor_drift_px"] for r in floor),default=np.nan)),
                   static_roll_95_range_deg=float(np.ptp(np.quantile(visual[base],[.025,.975]))),
                   heldout_led_valid_frames=len(led_errors),
                   heldout_led_median_px=float(np.median(led_errors)),
                   heldout_led_p95_px=float(np.quantile(led_errors,.95)),
                   x_y_z_static_95_range_mm=[float(np.ptp(np.quantile([r[f"{k}_460_mm"] for r,b in zip(rows,base) if b],[.025,.975]))) for k in "xyz"])
    return rows, events, metrics, midview


def score_pointmaps(prediction, run):
    """Audit two-view model output on the foot plates and stationary cyan mat."""
    manifest = json.loads((prediction/"summary.json").read_text())
    if "pairs" not in manifest:
        raise ValueError(f"Inference incomplete in {prediction}")
    frames = {v["frame_index"]:v for v in manifest["frames"]}
    _, optical, bands = recording_annotations(run)
    events = {(v["strong_old_frame"],v["strong_new_frame"]):v["apparent_lower_side_after"]
              for v in optical[:4]}
    output = []
    for pair in manifest["pairs"]:
        a, b = pair["frames"]
        if (a,b) not in events and (a,b)!=(30,34):
            continue
        matches = read_rows(prediction/pair["folder"]/"matches.csv")
        q = np.array([[float(r[k]) for k in ("u0","v0","u1","v1","x0","y0","z0","x1","y1","z1","conf0","conf1")] for r in matches]).reshape(-1,12)
        coords, regions = [], []
        for i, frame in enumerate((a,b)):
            info, edges = frames[frame], bands[frame]
            grid = info["network_grid"]
            x0,y0,x1,y1 = grid["source_box_xyxy"]
            xy = (q[:,2*i:2*i+2]+[grid["center_crop_x"]+.5,grid["center_crop_y"]+.5])*[(x1-x0)/grid["resized_width"],(y1-y0)/grid["resized_height"]]+[x0-.5,y0-.5]
            xy = (xy+.5)*512/info["width"]-.5
            coords.append(xy)
            img = cv2.resize(cv2.imread(str(prediction/info["image"])),(512,288),interpolation=cv2.INTER_AREA)
            u,v = np.rint(xy).astype(int).T
            blue,green,red = img[v,u].astype(float).T
            labels = np.zeros(len(xy),int)
            for code, (side,frac) in enumerate((("right",.24),("left",.76)),1):
                width = float(edges[f"{side}_width"])
                xmin = float(edges[f"{side}_x"])-frac*width
                edge = float(edges[f"{side}_edge_y"])
                # Restrict the red surface to the interior span; shirt and dark leg are excluded.
                plate = (red-blue>5)&(red>1.13*green)&(red<155)&(green<105)&(blue<125)
                labels[plate & (u>xmin+2)&(u<xmin+width-2)&(v>=max(207,edge-14))&(v<=edge+4)] = code
            mat = (green>135)&(blue>1.35*(red+1))&(v>max(float(edges["right_edge_y"]),float(edges["left_edge_y"]))+8)
            labels[mat] = 3
            regions.append(labels)
        # Preserve low-confidence sensitivity only if the inference actually exported it.
        for threshold in [c for c in (1.,1.2,1.5) if c>=manifest["min_point_confidence"]]:
            valid = np.minimum(q[:,10],q[:,11])>=threshold
            delta = q[:,7:10]-q[:,4:7]
            row = dict(run=run, input=prediction.name,frame0=a,frame1=b,side=events.get((a,b),"still"),confidence=threshold,
                       total_matches=int(valid.sum()))
            for code,side in enumerate(("right","left","mat"),1):
                sel = valid & (regions[0]==code) & (regions[1]==code)
                row[f"{side}_n"] = int(sel.sum())
                xy_delta = (coords[1]-coords[0])[sel]
                norm_delta = 100*delta[sel]/q[sel,6:7]  # percent of initial modeled camera depth
                for axis,val in enumerate("xyz"):
                    row[f"{side}_d{val}_pct_z"] = np.median(norm_delta[:,axis]) if len(norm_delta) else np.nan
                row[f"{side}_dy_px"] = np.median(xy_delta[:,1]) if len(xy_delta) else np.nan
                row[f"{side}_dz_scatter_p90_pct_z"] = np.quantile(np.abs(norm_delta[:,2]-np.median(norm_delta[:,2])),.9) if len(norm_delta) else np.nan
            for side in ("right","left"):
                key=side+"_edge_y"
                row[f"{side}_edge_dy_px"] = float(bands[b][key])-float(bands[a][key])
            output.append(row)
    return output


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data",type=Path,default=Path("analysis/local"))
    ap.add_argument("--cad",type=Path,default=SOURCE)
    ap.add_argument("--output",type=Path,required=True)
    ap.add_argument("--pointmaps",type=Path,nargs="+",help="Existing MASt3R run folders named RUN or RUN-suffix")
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(1)
    cad = cad_plate(args.cad)
    fig, axes = plt.subplots(2,3,figsize=(13,6),gridspec_kw={"width_ratios":[.9,1.6,1.2]})
    path_fig = plt.figure(figsize=(10,4.8))
    all_events, summaries = [], []
    for run, panels in zip(SEEDS, axes):
        rows, events, metrics, view = analyze(args.data/run,run,cad,args.output)
        all_events.extend(events)
        summaries.append(metrics)
        panels[0].imshow(cv2.cvtColor(view,cv2.COLOR_BGR2RGB))
        panels[0].set_title(f"Trial {run}")
        panels[0].axis("off")
        d = [r for r in rows if r["led_anchored"] and r["pose_accepted"] and np.isfinite(r["imu_lateral_relative_deg"])]
        t = np.array([r["log_ms_mid"]/1000 for r in d])
        panels[1].plot(t,[-r["img_clockwise_relative_deg"] for r in d],label="Camera (logger sign)",lw=1.25)
        panels[1].plot(t,[r["imu_lateral_relative_deg"] for r in d],label="Independent IMU",lw=1.15,alpha=.85)
        panels[1].set_ylabel("Body tilt from start (deg)")
        for f in FOCALS:
            z = np.array([r[f"z_{f}_mm"] for r in d])
            panels[2].plot(t,z-z[0],lw=1,label=f"f = {f} px")
        panels[2].set_ylabel("Camera depth change (mm)")
        for ax in panels[1:]:
            ax.set_xlabel("Time from measurement start (s)")
            ax.grid(alpha=.2)
            ax.legend(fontsize=8)
        axis = path_fig.add_subplot(1,2,len(summaries),projection="3d")
        xyz = np.array([[r[f"{k}_460_mm"] for k in "xyz"] for r in d])
        xyz -= xyz[0]
        trace = axis.scatter(*xyz.T,c=t,cmap="viridis",s=7)
        axis.scatter(*xyz[0],c="black",marker="x",s=32)
        axis.set(xlabel="Right (mm)",ylabel="Down (mm)",zlabel="Away (mm)",title=f"Trial {run}")
        axis.set_box_aspect(np.maximum(np.ptp(xyz,axis=0),8))
        path_fig.colorbar(trace,ax=axis,shrink=.55,label="Time (s)")
    fig.tight_layout()
    fig.savefig(args.output/"camera-pose-validation.png",dpi=160)
    path_fig.suptitle("CAD hinge-centre trajectory in camera coordinates (focal assumption 460 px)")
    path_fig.tight_layout()
    path_fig.savefig(args.output/"camera-body-path.png",dpi=160)
    write_rows(args.output/"camera-event-windows.csv",all_events)
    if args.pointmaps:
        point_rows = [r for p in args.pointmaps for r in score_pointmaps(p,p.name.split("-")[0])]
        write_rows(args.output/"foot-pointmap-windows.csv",point_rows)
    (args.output/"camera-pose-summary.json").write_text(json.dumps(dict(cad_mm=cad.tolist(),runs=summaries),indent=2),encoding="utf8")
    print(json.dumps(summaries,indent=2))


if __name__ == "__main__":
    main()
