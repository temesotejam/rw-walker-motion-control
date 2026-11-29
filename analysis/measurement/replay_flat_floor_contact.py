"""Reconstruct a grounded walker on a single plane and score its visible motion.

Each trial directory contains decoded/ plus video/pose.json (mat calibration,
initial heading) and video/contact-motion.json (tracked material points, image
timestamps and quality). Distances are in mm. After the first frame, camera
points only score the rolling hypothesis. They never correct its translation.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from analyze_energy_neutral_v14 import SOURCE, load_feet, reconstruct_sole_arcs
from measure_ground_contact import ground
from recover_floor_body_pose import floor_camera_projection, plates
from replay_video_pose import cad_foot_pitch, interpolate, measured_pose, rotate


def place_on_floor(relative_soles):
    """For a grounded pose, solve both unilateral contacts with one vertical translation."""
    minima = np.array([points[:, 2].min() for points in relative_soles])
    height = -minima.min()
    return height, minima + height


def replay(trial, cad, maximum_step_ms=5, trajectory_output=None):
    video = trial / "video"
    pose = json.loads((video / "pose.json").read_bytes())
    cal = pose["cal"]
    raw = load_feet(cad)[0]
    soles, arcs = reconstruct_sole_arcs(raw)
    boards = plates(raw)
    centers = {}
    for side in ("right", "left"):
        x, y, _ = (raw[side].min(axis=0) + raw[side].max(axis=0)) / 2
        arc = arcs[side]
        z = arc["center_z_mm"] - np.sqrt(arc["radius_mm"]**2 - (x-arc["center_x_mm"])**2)
        centers[side] = [x, y, z]
    # The rear white marks sit just inside the three indicated plate corners.
    right_plate, left_plate = boards["right"], boards["left"]
    right_rear = np.array([.86, .09, .05]) @ right_plate[[1, 0, 2]]
    left_rear = np.array([.86, .09, .05]) @ left_plate[[0, 1, 3]]
    markers = [np.stack([right_rear, right_plate[3], centers["right"]]),
               np.stack([left_rear, centers["left"]])]
    body, feet = measured_pose(trial / "decoded")
    with (trial / "decoded/timeseries.csv").open(newline="") as stream:
        headings = np.array([(float(row["t_test_ms"]), float(row["gyro_heading_deg"]))
                             for row in csv.DictReader(stream)
                             if row["state_id"] == "3" and row["gyro_heading_valid"] == "1"])
    heading = np.unwrap(np.radians(headings[:, 1]))
    initial_heading = np.radians(pose["knots"][0]["xyz_yaw"][3])
    def relative(time_ms, foot_angles=None):
        roll, pitch = interpolate(body, time_ms, 20.)
        left, right = interpolate(feet, time_ms, 75.) if foot_angles is None else foot_angles
        yaw = np.interp(time_ms, headings[:, 0], heading) - heading[0] + initial_heading
        if not np.isfinite([roll, pitch, left, right, yaw]).all():
            raise ValueError("Missing attitude or foot observation inside the replay window")
        rotation = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])

        def orient(points, leg):
            p = rotate(points, cad_foot_pitch(pitch, leg), roll)
            p[:, :2] = -p[:, :2] @ rotation
            return p

        floor_points = [orient(soles["right"], right), orient(soles["left"], left)]
        rear_r, front_r, center_r = orient(markers[0], right)
        rear_l, center_l = orient(markers[1], left)
        return floor_points, np.stack([rear_r, rear_l, front_r, center_r, center_l])

    if trajectory_output:
        # At native foot observation times, avoid inventing a world XY position
        # over gaps where the two body-position markers could not be tracked.
        hip_track = np.genfromtxt(video / "hips-from-markers.csv", delimiter=",", names=True)
        tracks = np.c_[hip_track["t_s"], hip_track["mat_right_mm"], hip_track["toward_camera_mm"]]
        with trajectory_output.open("w", encoding="utf8", newline="") as stream:
            writer = csv.writer(stream)
            header = ["time_s", "left_forward_deg", "right_forward_deg", "hip_z_mm", "xy_visible"]
            for side in ("right", "left"):
                header += [f"{side}_sole_min_z_mm", f"{side}_center_x_right_mm",
                           f"{side}_center_y_toward_camera_mm", f"{side}_center_z_mm"]
            writer.writerow(header)
            for ms, left, right in feet:
                if not np.isfinite([left, right, *interpolate(body, ms, 20.)]).all():
                    continue
                soles_now, points = relative(ms, (left, right))
                z, clearance = place_on_floor(soles_now)
                xy = interpolate(tracks, ms/1000, .102)
                visible = np.isfinite(xy).all()
                row = [round(ms / 1000, 6), left, right, z, int(visible)]
                for gap, center in zip(clearance, points[3:]):
                    center_xy = xy + center[:2] if visible else ("", "")
                    row.extend([gap, *center_xy, z + center[2]])
                writer.writerow(row)

    windows = json.loads((video / "contact-motion.json").read_bytes())
    results = []
    for w in windows:
        time = np.array(w["times_s"])
        if len(time) < 2 or time[0] < 0:
            continue
        names = ("R rear marker", "L rear marker", "R outer front rim")
        tracks = [w["points"][name][1] for name in names]
        observed = np.stack([track["xy"] for track in tracks], axis=1)
        good = np.stack([track["quality"] for track in tracks], axis=1) > 0
        initial_visible = np.flatnonzero(good[0])
        if len(initial_visible) < 2:
            continue
        prev, material = relative(time[0] * 1000)
        z, _ = place_on_floor(prev)
        first = ground(cal, observed[0], (material[:3, 2] + z) / 10.) * 10. - material[:3, :2]
        initial_xy = first[initial_visible].mean(axis=0)
        xy = initial_xy.copy()
        predictions = []
        fixed_predictions = []
        heights = []
        gaps = []
        sides = []
        for i, t in enumerate(time):
            if i:
                # Rolling is a separate hypothesis. The instantaneously lowest
                # material point at each midpoint has zero horizontal velocity.
                start_ms, end_ms = time[i-1] * 1000, t * 1000
                steps = max(1, int(np.ceil((end_ms - start_ms) / maximum_step_ms)))
                grid = np.linspace(start_ms, end_ms, steps + 1)
                for a, b in zip(grid, grid[1:]):
                    mid, _ = relative((a + b) / 2)
                    side = int(np.argmin([points[:, 2].min() for points in mid]))
                    j = mid[side][:, 2].argmin()
                    nxt, material = relative(b)
                    xy += prev[side][j, :2] - nxt[side][j, :2]
                    prev = nxt
                    sides.append(side)
            z, clearance = place_on_floor(prev)
            heights.append(float(z))
            gaps.append(clearance.tolist())
            position = material[:3] + np.r_[xy, z]
            predictions.append(floor_camera_projection(position, cal, 10.))
            fixed_position = material[:3] + np.r_[initial_xy, z]
            fixed_predictions.append(floor_camera_projection(fixed_position, cal, 10.))

        def score(pred):
            # Compare displacement from frame 0; initial point marking/model offsets cancel.
            change = np.array(pred) - pred[0]
            error = change - (observed - observed[0])
            visible = good & good[0]
            visible[0] = False
            rms = []
            for k in range(len(names)):
                point_errors = error[visible[:, k], k]
                rms.append(float(np.sqrt(np.mean(np.sum(point_errors**2, axis=1))))
                           if len(point_errors) else None)
            return rms

        results.append({
            "window": w["id"],
            "start_s": float(time[0]),
            "end_s": float(time[-1]),
            "observations": len(time),
            "timestamps_s": time.tolist(),
            "point_names": names,
            "scored_frames_per_point": (good[1:] & good[0]).sum(axis=0).tolist(),
            "hip_height_mm": heights,
            "sole_clearance_right_left_mm": gaps,
            "inferred_hip_delta_xy_mm": (xy - initial_xy).tolist(),
            "fraction_steps_lower_right": float(np.mean(np.array(sides) == 0)),
            "rolling_motion_rms_px": score(predictions),
            "stationary_hip_motion_rms_px": score(fixed_predictions),
        })
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path)
    parser.add_argument("--cad", type=Path, default=SOURCE)
    parser.add_argument("--step-ms", type=float, default=5.)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--trajectory-output", type=Path, help=(
        "Write per-observation sole clearances and foot center XYZ. "
        "Requires video/hips-from-markers.csv."
    ))
    args = parser.parse_args()
    if not 0 < args.step_ms <= 20:
        parser.error("step-ms must be in (0, 20]")
    results = replay(args.trial, args.cad, args.step_ms, args.trajectory_output)
    args.output.write_text(json.dumps(results, indent=2, allow_nan=False), encoding="utf8")
