"""Measure image-plane motion around the last rightward intervention in two videos."""
import argparse
import csv
import json
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


# Pixel coordinates in a 640 x 360 image. The body patches avoid the spinning wheel.
# The two bolt/camera landmarks give a separate image angle; the third checks their projection.
REGIONS = {
    "64352791": (
        [[(336,139),(378,140),(393,155),(386,170),(351,171),(337,163)],
         [(398,142),(436,141),(434,173),(404,178),(399,162)]],
        [[(164,224),(251,224),(253,329),(172,325)]],
        [(325,152),(417,167),(374,165)]),
    "72996579": (
        [[(456,3),(512,3),(513,79),(463,83)],
         [(223,1),(306,1),(330,48),(300,60),(263,35),(233,30)]],
        [[(10,281),(181,282),(172,349),(12,349)]],
        [(240,34),(483,50),(295,73)]),
}


def panel_angles(frames, anchor, points):
    result = np.full((len(frames), 4), np.nan)
    if points is None or len(points) < 8:
        return result
    result[anchor] = [0, len(points), len(points)//4, 0]
    for sequence in (range(anchor+1,len(frames)),range(anchor-1,-1,-1)):
        previous, retained = anchor, points.copy()
        ids = np.arange(len(points))
        total = 0.
        for current in sequence:
            opts = dict(winSize=(17,17),maxLevel=3)
            next_points,ok,_ = cv2.calcOpticalFlowPyrLK(frames[previous],frames[current],retained,None,**opts)
            back,ok2,_ = cv2.calcOpticalFlowPyrLK(frames[current],frames[previous],next_points,None,**opts)
            valid = (ok.ravel()>0)&(ok2.ravel()>0)&(np.linalg.norm((back-retained)[:,0],axis=1)<.65)
            train, test = valid&(ids%4!=0), valid&(ids%4==0)
            if train.sum()<6 or test.sum()<2:
                break
            transform, inliers = cv2.estimateAffinePartial2D(retained[train],next_points[train],
                                                              method=cv2.RANSAC,ransacReprojThreshold=1.)
            if transform is None or inliers.sum()<6:
                break
            residual = retained[test,0]@transform[:,:2].T + transform[:,2] - next_points[test,0]
            heldout_error = np.median(np.linalg.norm(residual,axis=1))
            if heldout_error>.8:
                break
            total += np.rad2deg(np.arctan2(transform[1,0],transform[0,0]))
            result[current] = [total,inliers.sum(),test.sum(),heldout_error]
            retained, ids, previous = next_points[valid], ids[valid], current
    return result


def landmarks(frames, anchor, seeds):
    original = np.array(seeds,dtype=float)
    patches = [cv2.getRectSubPix(frames[anchor],(19,19),tuple(p)) for p in original]
    result = np.full((len(frames),4),np.nan)
    base = original[1]-original[0]
    for sequence in (range(anchor,len(frames)),range(anchor,-1,-1)):
        previous = original.copy()
        for current in sequence:
            points, scores = [], []
            for centre,patch in zip(previous,patches):
                x,y = np.rint(centre).astype(int)
                x0,y0 = max(0,x-51),max(0,y-51)
                image = frames[current][y0:y+52,x0:x+52]
                if min(image.shape)<19:
                    break
                ncc = cv2.matchTemplate(image,patch,cv2.TM_CCOEFF_NORMED)
                _,score,_,(u,v) = cv2.minMaxLoc(ncc)
                points.append([x0+u+9,y0+v+9])
                scores.append(score)
            if len(points)<3:
                break
            previous = np.array(points)
            line = previous[1]-previous[0]
            dot = (base@line)/(base@base)
            cross = (base[0]*line[1]-base[1]*line[0])/(base@base)
            third = previous[0]+np.array([[dot,-cross],[cross,dot]])@(original[2]-original[0])
            result[current] = [np.rad2deg(np.arctan2(cross,dot)), min(scores[:2]),scores[2],
                               np.linalg.norm(third-previous[2])]
    return result


def track(run, video, timing):
    clocks = np.array(timing["clock_vertices"])
    pulse = timing["log_start_ms"]
    target = np.median((pulse-clocks[:,1])/clocks[:,0])
    capture = cv2.VideoCapture(str(video))
    if not capture.isOpened():
        raise ValueError(f"Cannot read {video}")
    capture.set(cv2.CAP_PROP_POS_FRAMES,int((target-750)*capture.get(cv2.CAP_PROP_FPS)/1000)-3)
    frames,times,indices = [],[],[]
    while True:
        ok,image = capture.read()
        if not ok:
            break
        times.append(capture.get(cv2.CAP_PROP_POS_MSEC))
        indices.append(int(capture.get(cv2.CAP_PROP_POS_FRAMES))-1)
        frames.append(cv2.resize(image,(640,360),interpolation=cv2.INTER_AREA))
        if times[-1]>target+1600:
            break
    capture.release()
    if not times or not times[0] <= target <= times[-1]:
        raise ValueError(f"Terminal pulse lies outside decoded frames in {video}")
    gray = [cv2.cvtColor(im,cv2.COLOR_BGR2GRAY) for im in frames]
    anchor = int(np.argmin(np.abs(np.asarray(times)-target)))
    overlay = frames[anchor].copy()
    body, floor, seeds = REGIONS[run]
    columns = {}
    for group, polygons, color in (("body",body,(10,240,255)),("floor",floor,(80,245,55))):
        mask = np.zeros(gray[anchor].shape,np.uint8)
        for poly in polygons:
            cv2.fillPoly(mask,[np.array(poly)],255)
        points = cv2.goodFeaturesToTrack(gray[anchor],120,.002,3,mask=mask)
        motion = panel_angles(gray,anchor,points)
        for name, data in zip(("cw_deg","inliers","heldout","heldout_median_px"),motion.T):
            columns[group+"_adj_"+name] = data
        if points is not None:
            for p in points[:,0]:
                cv2.circle(overlay,tuple(np.rint(p).astype(int)),2,color,1)
    for name, data in zip(("cw_deg","ncc","hold_ncc","hold_px"),landmarks(gray,anchor,seeds).T):
        columns["landmark_"+name] = data
    rows = []
    for i,(t,frame) in enumerate(zip(times,indices)):
        bounds = clocks[:,0]*t+clocks[:,1]
        rows.append(dict(run=run,frame=frame,video_ms=t,pulse_ms=pulse,
                         log_ms_lower=min(bounds),log_ms_mid=np.median(bounds),log_ms_upper=max(bounds),
                         **{key:values[i] for key,values in columns.items()}))
    return rows,overlay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video-64352791",type=Path,required=True)
    parser.add_argument("--video-72996579",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    timing = json.loads(Path(__file__).with_name("video_validation_inputs.json").read_text())["terminal"]
    cv2.setNumThreads(1)
    figure, panels = plt.subplots(2,2,figsize=(10,6),gridspec_kw={"width_ratios":[1,1.75]})
    combined = []
    for run, video, (photo,axis) in zip(REGIONS,(args.video_64352791,args.video_72996579),panels):
        rows,overlay = track(run,video,timing[run])
        combined.extend(rows)
        photo.imshow(cv2.cvtColor(overlay,cv2.COLOR_BGR2RGB))
        photo.set_title("Trial "+run)
        photo.axis("off")
        pulse = timing[run]["log_start_ms"]
        for group, label in (("body","Body panel / LED time range"),("floor","Mat")):
            valid = [r for r in rows if np.isfinite(r[group+"_adj_cw_deg"])]
            x = np.array([r["log_ms_mid"] for r in valid])
            y = [r[group+"_adj_cw_deg"] for r in valid]
            if group=="body":
                errors = [x-np.array([r["log_ms_lower"] for r in valid]),np.array([r["log_ms_upper"] for r in valid])-x]
                axis.errorbar(x-pulse,y,xerr=errors,fmt=".-",lw=1.4,elinewidth=.45,capsize=1.5,label=label)
            else:
                axis.plot(x-pulse,y,label=label)
        axis.axvspan(0,timing[run]["width_ms"],alpha=.18,color="orange",label="Current command")
        axis.set(xlim=(-245,228),ylim=(-3.8,3.2),xlabel="Time from terminal intervention (ms)",
                 ylabel="Image-plane rotation (deg)")
        axis.grid(alpha=.25)
        axis.legend(fontsize=8)
    with (args.output/"terminal-image-motion.csv").open("w",encoding="utf8",newline="") as stream:
        writer = csv.DictWriter(stream,fieldnames=list(combined[0]))
        writer.writeheader()
        writer.writerows(combined)
    figure.tight_layout()
    figure.savefig(args.output/"terminal-image-motion.png",dpi=160)


if __name__ == "__main__":
    main()
