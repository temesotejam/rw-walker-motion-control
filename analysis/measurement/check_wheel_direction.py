"""Compare a four-bolt rotor in a frontal video with signed encoder travel.

Supply the LED-measured video time at RUN start, the hub centre and the midpoint
of the fixed crossbar, in pixels of the original frame. An increasing image
angle points clockwise. Four equally spaced bolts repeat every 90 degrees.
"""
import argparse
import csv
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2 as cv
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "analysis" / "support"))
from convert_rwlog_to_csv import convert
from score_observed_transfers import measurement_epoch


def encoder(rwlog):
    with TemporaryDirectory() as tmp:
        folder = Path(tmp)
        convert(rwlog, folder)
        epoch = measurement_epoch(json.loads((folder / "metadata.json").read_bytes()))
        if epoch is None:
            raise ValueError("Missing unique RUN measurement epoch")
        positions, speeds = {}, {}
        with (folder / "timeseries.csv").open(encoding="utf-8-sig", newline="") as stream:
            for row in csv.DictReader(stream):
                for name, unit, target in (("position", "deg", positions), ("speed", "rpm", speeds)):
                    prefix = "roller_" + name
                    if row.get(prefix + "_valid") == "1":
                        stamp = int(row[prefix + "_sample_time_us"])
                        elapsed = ((stamp - epoch + 2**31) % 2**32 - 2**31) / 1e6
                        target[elapsed] = float(row[prefix + "_" + unit])
    if len(positions) < 2 or len(speeds) < 2:
        raise ValueError("Position and speed samples with acquisition timestamps are required")
    return np.array(sorted(positions.items())).T, np.array(sorted(speeds.items())).T


def four_bolt_phase(gray, centre, inner, outer):
    theta = np.deg2rad(np.arange(360))
    radius = np.arange(inner, outer + 1)[:, None]
    x = (centre[0] + radius * np.cos(theta)).astype("float32")
    y = (centre[1] + radius * np.sin(theta)).astype("float32")
    signal = cv.remap(gray, x, y, cv.INTER_LINEAR).mean(axis=0)
    harmonic = np.mean((signal - signal.mean()) * np.exp(4j * theta))
    return np.angle(harmonic, deg=True) / 4, abs(harmonic)


def optical_samples(video, origin, hub, bar, radius, half_span, seconds):
    cap = cv.VideoCapture(str(video))
    try:
        cap.set(cv.CAP_PROP_POS_MSEC, max(0, origin - .5) * 1000)
        ok, first = cap.read()
        if not ok:
            raise ValueError("Could not read the frontal video at the supplied LED origin")
        gray = cv.cvtColor(first, cv.COLOR_BGR2GRAY)
        x, y = bar
        groups = []
        for u in (x - half_span, x + half_span):
            mask = np.zeros_like(gray)
            mask[max(0,y-21):y+23, max(0,u-20):u+20] = 255
            features = cv.goodFeaturesToTrack(gray, 40, .012, 3, mask=mask)
            if features is None or len(features) < 3:
                raise ValueError("Fewer than three visible features on one side of the fixed crossbar")
            groups.append(features)
        reference = np.concatenate(groups)[:, 0]
        left = np.arange(len(reference)) < len(groups[0])
        points = reference[:, None].copy()
        alive = np.ones(len(points), dtype=bool)
        cx, cy = hub
        du, dv = np.meshgrid(np.arange(-10, 11), np.arange(-10, 11))
        hole = du**2 + dv**2 <= 100
        if not (radius+1 < cx < gray.shape[1]-radius-1 and radius+1 < cy < gray.shape[0]-radius-1):
            raise ValueError("The hub and bolt ring must lie inside the reference frame")
        samples = []
        while True:
            ok, frame = cap.read()
            t = cap.get(cv.CAP_PROP_POS_MSEC) / 1000 - origin
            if not ok or t > seconds:
                break
            current = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
            next_points, fwd, _ = cv.calcOpticalFlowPyrLK(gray, current, points, None)
            back, rev, _ = cv.calcOpticalFlowPyrLK(current, gray, next_points, None)
            alive &= (fwd[:,0] != 0) & (rev[:,0] != 0) & (np.linalg.norm(back[:,0]-points[:,0], axis=1) < 1)
            if min(np.sum(alive & left), np.sum(alive & ~left)) < 3:
                break
            M, inliers = cv.estimateAffinePartial2D(reference[alive], next_points[alive,0],
                                                    method=cv.RANSAC, ransacReprojThreshold=1.4)
            group = left[alive][inliers[:,0] != 0] if M is not None else []
            if len(group) < 6 or min(np.sum(group), np.sum(~group)) < 3:
                # Image blur can make one crossbar end briefly uninformative.
                # Resume with the next frame; long gaps are excluded from comparisons.
                gray, points = current, next_points
                continue
            stable = cv.warpAffine(current, M, (gray.shape[1], gray.shape[0]),
                                   flags=cv.INTER_LINEAR | cv.WARP_INVERSE_MAP)
            patch = stable[cy-10:cy+11, cx-10:cx+11]
            weights = np.maximum(0., np.percentile(patch[hole], 35)-patch) * hole
            centre = (cx, cy)
            if np.sum(weights > 0) >= 10:
                centre = (cx + np.average(du, weights=weights), cy + np.average(dv, weights=weights))
            phase, contrast = four_bolt_phase(stable, centre, radius-4, radius+3)
            fixed, _ = four_bolt_phase(stable, (x-half_span+1, y), 9, 14)
            samples.append((t, phase, contrast, fixed))
            gray, points = current, next_points
    finally:
        cap.release()
    if len(samples) < 3:
        raise ValueError("Too few frames with a tracked hub and fixed crossbar")
    return np.array(samples).T


def compare(samples, position, speed, offset, details=False):
    t, phase, contrast, fixed = samples
    pt, travel = position
    vt, rpm = speed
    delta_t = np.diff(t)
    shifted = t + offset
    predicted = np.diff(np.interp(shifted, pt, travel))
    wrap = lambda degrees: (degrees + 45) % 90 - 45
    observed = wrap(np.diff(phase))
    speed_at_frame = np.interp(shifted, vt, rpm)
    speed_delta = 3 * (speed_at_frame[:-1] + speed_at_frame[1:]) * delta_t
    # The four-bolt pattern cannot distinguish +50 from -40 degrees per frame.
    # Use the magnitude of measured position change for the alias gate under both sign hypotheses.
    valid = ((t[1:] > 0) & (delta_t > .020) & (delta_t < .052) &
             (np.minimum(contrast[:-1], contrast[1:]) > 3) & (abs(observed) > 2) &
             (abs(predicted) > 4) & (abs(predicted) < 35))
    for i in np.flatnonzero(valid):
        lo = pt.searchsorted(shifted[i], side="right") - 1
        hi = pt.searchsorted(shifted[i+1], side="left")
        valid[i] = lo >= 0 and hi < len(pt) and np.max(np.diff(pt[lo:hi+1])) <= delta_t[i]
    d, a = predicted[valid], observed[valid]
    med = lambda v: round(float(np.median(v)), 3) if len(v) else None
    result = dict(n=len(d), positive=int(np.sum(d > 0)), negative=int(np.sum(d < 0)),
                  positive_agree=int(np.sum((d > 0) & (a > 0))), negative_agree=int(np.sum((d < 0) & (a < 0))),
                  encoder_cw_error_deg=med(abs(wrap(a-d))), encoder_ccw_error_deg=med(abs(wrap(a+d))),
                  rpm_cw_error_deg=med(abs(wrap(a-speed_delta[valid]))),
                  rpm_ccw_error_deg=med(abs(wrap(a+speed_delta[valid]))),
                  median_image_move_deg=med(abs(a)), median_crossbar_residual_deg=med(abs(wrap(np.diff(fixed))[valid])))
    if details:
        result["pairs"] = [dict(end_s=round(float(e), 4), image_cw_deg=round(float(o), 2),
                                motor_position_delta_deg=round(float(v), 2))
                           for e, o, v in zip(t[1:][valid], a, d)]
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("video", type=Path)
    p.add_argument("rwlog", type=Path)
    p.add_argument("--origin-s", required=True, type=float, help="LED-derived video timestamp of RUN start")
    p.add_argument("--hub", nargs=2, metavar=("X","Y"), required=True, type=int)
    p.add_argument("--bar", nargs=2, metavar=("X","Y"), required=True, type=int)
    p.add_argument("--bar-half-span", type=int, default=106)
    p.add_argument("--bolt-radius", type=int, default=27)
    p.add_argument("--front-seconds", type=float, default=4, help="Duration for which the front still faces the camera")
    p.add_argument("--sync-uncertainty-ms", type=int, default=34)
    p.add_argument("--output", type=Path, help="Save summary and independently selected frame pairs as JSON")
    args = p.parse_args()
    if args.bolt_radius <= 4 or args.bar_half_span <= 0 or args.front_seconds <= 0 or args.sync_uncertainty_ms < 0:
        p.error("The geometry and duration must be positive and uncertainty must be nonnegative")
    cv.setNumThreads(1)
    position, speed = encoder(args.rwlog)
    samples = optical_samples(args.video, args.origin_s, args.hub, args.bar, args.bolt_radius,
                              args.bar_half_span, args.front_seconds)
    nominal = compare(samples, position, speed, 0, True)
    ms = args.sync_uncertainty_ms
    offsets = sorted(set([0, ms, -ms, *range(-ms, ms+1, 2)]))
    supported = []
    for shift in offsets:
        result = compare(samples, position, speed, shift/1000)
        if result["positive"] and result["negative"]:
            supported.append(result["encoder_cw_error_deg"] - result["encoder_ccw_error_deg"])
    hypothesis = "unresolved"
    if supported and len(supported) == len(offsets):
        if max(supported) < 0 and 2*nominal["positive_agree"] > nominal["positive"] and 2*nominal["negative_agree"] > nominal["negative"]:
            hypothesis = "positive motor travel is clockwise in the recorded front view"
        if min(supported) > 0 and 2*nominal["positive_agree"] < nominal["positive"] and 2*nominal["negative_agree"] < nominal["negative"]:
            hypothesis = "positive motor travel is counterclockwise in the recorded front view"
    report = dict(video=args.video.name, rwlog=args.rwlog.name, origin_s=args.origin_s, nominal=nominal,
                  sync_uncertainty_ms=ms, clock_offsets=len(offsets), offsets_with_both_signs=len(supported),
                  offsets_favouring_clockwise=sum(x < 0 for x in supported), hypothesis=hypothesis,
                  front_only_s=args.front_seconds, usable_encoder_magnitude_deg_per_frame=[4, 35],
                  unresolved="Frames with high blur, insufficient encoder coverage or ambiguous four-bolt phase")
    if args.output:
        args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({**report, "nominal":{k:v for k,v in nominal.items() if k != "pairs"}}, indent=2))


if __name__ == "__main__":
    main()
