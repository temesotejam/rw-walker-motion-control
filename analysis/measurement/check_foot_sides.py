"""Compare logged and swapped foot angles against independently labelled video markers.

For the two November 29 20:xx trials, the walker faces the camera at 0-8 s
and faces away at 21-24 s. In the original, unflipped image its physical
right foot is image-left when facing the camera and image-right when facing
away. Marker selection uses only the image, its approximate search region,
and this view direction. Each hypothesis gets the same body attitude and yaw,
the same flat mat and marker geometry, and a fresh common horizontal offset.
"""
import argparse
import csv
import json
from itertools import combinations
from pathlib import Path

import cv2 as cv
import numpy as np

from analyze_energy_neutral_v14 import SOURCE, load_feet, low_height, reconstruct_sole_arcs
from measure_ground_contact import ground
from recover_floor_body_pose import floor_camera_projection, plates
from replay_video_pose import cad_foot_pitch, interpolate, measured_pose, rotate


# LED-synchronized video origin, initial heading from visible plate corners,
# and fixed-camera projection per 10 mm mat square. The (u,v) pairs guide
# the image crop at 3 s intervals; they do not assign either marker to a foot.
TRIALS = {
    48249539: dict(
        video="WIN_20261129_20_14_42_Pro.mp4", origin=6.14130517, initial_yaw=-0.09566315,
        grid=((23.68212540, -13.79512996, 637.68971483),
              (0.03271374, 1.47473735, 452.52331131), (0.00038759845, -0.02236547361, 1)),
        height=(-6.31724074, -24.99664172, -0.00995385409),
        centres=((648,392), (648,405), (650,436), (676,469), (727,492),
                 (794,503), (891,494), (935,462), (928,429))),
    161807316: dict(
        video="WIN_20261129_20_16_35_Pro.mp4", origin=7.10971833, initial_yaw=-0.78290285,
        grid=((23.67782072, -13.88220779, 637.95756805),
              (0.07058166, 1.38076340, 453.24208216), (0.00045084481, -0.02247391453, 1)),
        height=(-6.28090316, -24.97348011, -0.00995428791),
        centres=((625,391), (625,405), (629,430), (650,466), (690,504),
                 (785,516), (873,503), (895,463), (881,423))),
}
SIDES = ("right", "left")
MAT_SQUARE_MM = 10.0


def observed_pair(image, centre, back):
    """Return physical right then left. Skip frames with multiple plausible pairs."""
    x, y = np.rint(centre).astype(int)
    x0, y0 = x - 68, y - 46
    roi = image[y0:y+47, x0:x+69].astype(np.int16)
    white = ((roi.min(2) > 145) & (np.ptp(roi, axis=2) < 61)).astype(np.uint8)
    _, _, stats, centroids = cv.connectedComponentsWithStats(white)
    candidates = [(u+x0, v+y0, area) for (_, _, w, h, area), (u, v) in zip(stats[1:], centroids[1:])
                  if 55 <= area <= 390 and 8 <= w <= 29 and 4 <= h <= 20 and area/(w*h) > .43]
    pairs = []
    for first, second in combinations(candidates, 2):
        a, b = sorted((first, second))
        if not (20 <= b[0]-a[0] <= 69 and abs(b[1]-a[1]) < 45 and max(a[2], b[2]) < 3*min(a[2], b[2])):
            continue
        pair = np.array([a[:2], b[:2]])
        if np.linalg.norm(pair.mean(axis=0)-centre) < 45:
            pairs.append(pair)
    if len(pairs) == 1:
        return pairs[0][::-1] if back else pairs[0]
    return None


def projection_error(uv, markers, soles, legs, roll, pitch, yaw_matrix, cal):
    points, lowest = [], []
    for side, leg in zip(SIDES, legs):
        points.append(rotate(markers[side][None], cad_foot_pitch(pitch, leg), roll)[0])
        lowest.append(low_height(soles[side], -leg, pitch, [roll])[0])
    points = np.asarray(points)
    heights = points[:, 2] - min(lowest)
    ray_xy = ground(cal, uv, heights / MAT_SQUARE_MM) * MAT_SQUARE_MM
    relative_xy = -points[:, :2] @ yaw_matrix
    hip_xy = (ray_xy - relative_xy).mean(axis=0)
    pred = floor_camera_projection(np.c_[relative_xy + hip_xy, heights], cal, MAT_SQUARE_MM)
    return np.linalg.norm(pred - uv, axis=1).mean()


def score_video(video, decoded, cad, trial):
    body, feet = measured_pose(decoded)
    with (decoded / "timeseries.csv").open(encoding="utf-8-sig", newline="") as stream:
        headings = np.array([(float(r["t_test_ms"])/1000, float(r["gyro_heading_deg"]))
                             for r in csv.DictReader(stream) if r["state_id"] == "3" and r["gyro_heading_valid"] == "1"])
    if not len(headings):
        raise ValueError("No valid RUN heading samples")
    angles = np.unwrap(np.deg2rad(headings[:, 1]))
    angles += np.deg2rad(trial["initial_yaw"]) - angles[0]
    raw_feet, _, _ = load_feet(cad)
    soles, _ = reconstruct_sole_arcs(raw_feet)
    corners = plates(raw_feet)
    # White marker centres lie just inside the two inner rear plate corners.
    markers = {side: .86 * corners[side][inner] + .09 * corners[side][outer] + .05 * corners[side][front]
               for side, inner, outer, front in (("right", 1, 0, 2), ("left", 0, 1, 3))}
    cal = dict(grid_to_pixel=trial["grid"], pixel_to_grid=np.linalg.inv(trial["grid"]), height_column=trial["height"])
    centres = np.array(trial["centres"])
    times = np.arange(len(centres))*3
    cap = cv.VideoCapture(str(video))
    try:
        if not cap.isOpened() or (cap.get(cv.CAP_PROP_FRAME_WIDTH), cap.get(cv.CAP_PROP_FRAME_HEIGHT)) != (1280, 720):
            raise ValueError(f"Expected an original 1280 x 720 video at {video}")
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            t = cap.get(cv.CAP_PROP_POS_MSEC)/1000 - trial["origin"]
            if t > 24:
                break
            if t < 0 or 8 < t < 21:
                continue
            back = t >= 21
            centre = np.array([np.interp(t, times, v) for v in centres.T])
            uv = observed_pair(frame, centre, back)
            if uv is None:
                continue
            roll, pitch = interpolate(body, t*1000, 10)
            left, right = interpolate(feet, t*1000, 60)
            if not np.isfinite([roll, pitch, left, right]).all():
                continue
            yaw = np.interp(t, headings[:, 0], angles)
            c, s = np.cos(yaw), np.sin(yaw)
            matrix = np.array([[c, -s], [s, c]])
            errors = [projection_error(uv, markers, soles, legs, roll, pitch, matrix, cal)
                      for legs in ((right, left), (left, right))]
            yield (t, int(back), right, left, *uv.ravel(), *errors)
    finally:
        cap.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--decoded", required=True, type=Path, help="Directory from the RWLOG decoder")
    parser.add_argument("--video", type=Path, help="Original MP4 (default: matching video in Pictures/Camera Roll)")
    parser.add_argument("--cad", type=Path, default=SOURCE, help="November assembly GLB")
    parser.add_argument("--csv", type=Path, help="Optional per-frame coordinates, angles, and errors")
    args = parser.parse_args()
    run = json.loads((args.decoded/"header.json").read_bytes())["run_start_us"]
    if run not in TRIALS:
        parser.error(f"No video calibration for run {run}. Available runs: {list(TRIALS)}")
    trial = TRIALS[run]
    video = args.video or Path.home()/"Pictures/Camera Roll"/trial["video"]
    rows = np.asarray(list(score_video(video, args.decoded, args.cad, trial)))
    if not len(rows):
        parser.error("No usable synchronized frames")
    if args.csv:
        columns = "measurement_s,back,right_deg,left_deg,physical_right_u,physical_right_v,physical_left_u,physical_left_v,current_px,swapped_px"
        np.savetxt(args.csv, rows, delimiter=",", header=columns, comments="")
    print("view | angle difference | frames | current lower | median px current / swapped")
    for back, view in ((0, "front"), (1, "back")):
        for difference in (2, 4):
            selected = rows[(rows[:, 1] == back) & (np.abs(rows[:, 2]-rows[:, 3]) >= difference)]
            if len(selected):
                current, swapped = selected[:, -2:].T
                print(f"{view} | >= {difference} deg | {len(selected)} | {np.sum(current < swapped)} | "
                      f"{np.median(current):.2f} / {np.median(swapped):.2f}")


if __name__ == "__main__":
    main()
