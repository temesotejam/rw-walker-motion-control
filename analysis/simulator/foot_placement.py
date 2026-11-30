"""Forecast the moving foot's angle at the torso extremum and following return ZERO.

Positive torso excursions swing the left leg. Both phases use raw paired camera
measurements as outcomes. Return ZERO is a proxy for the
support exchange. Neither phase identifies a load split or ground displacement.
For each foot the reference is its preceding same-side event; changes in entry
speed (degrees/s) and modeled wheel work (microjoules) are evaluated against it.
Training uses ordinary entries with observed subsequent torso extrema. The
return-angle error requires the subsequent ZERO and valid camera brackets.
The work correction replay scores its direction under recorded inputs, without
assuming a changed command would preserve the observed motion.
Fit with --train, validate with disjoint --holdout decoded RWLOG directories.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from foot_release_phase import CAMERA_FLAGS, relative_ms


def frames_and_packets(folder, meta):
    frames = [f for f in meta["foot_frames"] if f["state_id"] == 3 and f["measurement_time_us"] >= 0
              and all(f[k] for k in CAMERA_FLAGS)]
    if not frames:
        raise ValueError(f"No valid paired camera observations in {folder}")
    ft = np.array([f["measurement_time_us"] / 1000 for f in frames])
    angles = {s: np.array([f[s + "_deg"] for f in frames]) for s in ("left", "right")}
    epoch = frames[0]["frame_us"] - frames[0]["measurement_time_us"]
    receipt = np.array([relative_ms(f["control_observed_us"], epoch) for f in frames])
    with (folder / "foot_periodic.csv").open(encoding="utf8", newline="") as stream:
        packets = list(csv.DictReader(stream))
    pt = np.array([int(p["publish_us"]) / 1000 for p in packets])
    if np.any(np.diff(ft) <= 0) or np.any(np.diff(pt) <= 0):
        raise ValueError(f"Non-monotonic camera timestamps in {folder}")
    return ft, angles, receipt, packets, pt


def angle_at(ft, angles, receipt, event, cutoff):
    hi = int(np.searchsorted(ft, event))
    if hi < len(ft) and ft[hi] == event:
        return float(angles[hi]) if receipt[hi] <= cutoff else None
    if hi == 0 or hi == len(ft) or ft[hi] - ft[hi - 1] > 75 or max(receipt[hi-1:hi+1]) > cutoff:
        return None
    return float(np.interp(event, ft[hi-1:hi+1], angles[hi-1:hi+1]))


def events(folder):
    meta = json.loads((folder / "metadata.json").read_bytes())
    run = json.loads((folder / "header.json").read_bytes())["run_start_us"]
    energy = meta["walking_energy"]
    if (energy["truncated"] or len(energy["records"]) != energy["total"] or
            meta.get("metadata_event_detail_truncated") or meta.get("energy_control_autonomous_event_overflow")):
        raise ValueError(f"Incomplete event history in {folder}")
    ft, angles, receipt, packets, pt = frames_and_packets(folder, meta)
    ordinary = {w["peak_ms"]: w for w in energy["records"]
                if not (w["optional"] or w["return_event"] or w["rescue"])}
    peaks = meta["energy_control_autonomous_peak_events"]
    peak_times = np.array([p["peak_time_ms"] for p in peaks])
    restart = meta["walking_restart"]
    restarts = [r[restart["columns"].index("start_ms")] for r in restart["rows"]]
    observed, paired = {}, []
    zeros = [z for z in meta["energy_control_autonomous_zero_cross_events"]
             if z["event_kind"] == "energy_control_zero_cross"]
    for n, z in enumerate(zeros):
        t = z["zero_cross_time_ms"]
        k = int(np.searchsorted(peak_times, t))
        w = ordinary.get(z["previous_peak_time_ms"])
        if not w or k == 0 or k == len(peaks) or peak_times[k-1] != w["peak_ms"]:
            continue
        apex = int(peak_times[k])
        side = z["physical_next_peak_side"]
        if (peaks[k]["physical_peak_side"] != side or not 0 <= w["time_ms"] - t <= 8
                or not 50 <= apex - t <= 520 or (w["executed"] and
                (not w["completion_valid"] or not w["planned_duration_completed"] or w["output_end_ms"] > apex))):
            continue
        if any(t < x < apex for x in restarts) or any(
                a is not w and a["executed"] and t <= a["output_start_ms"] < apex for a in energy["records"]):
            continue
        leg = "left" if side == 1 else "right"
        j = np.searchsorted(pt, t, side="right") - 1
        if j < 0 or t - pt[j] > 25:
            continue
        p = packets[j]
        if not p[leg + "_age_us"] or not p[leg + "_est_deg"] or not p[leg + "_observed_deg"]:
            continue
        age = float(p[leg + "_age_us"]) / 1000 + t - pt[j]
        if age > 75 or not(p["left_sequence"] == p["right_sequence"] != "0"):
            continue
        value = angle_at(ft, angles[leg], receipt, apex, np.inf)
        if value is None or (w["executed"] and w["output_work_pred_j"] is None):
            continue
        work = 1e6 * (w["output_work_pred_j"] or 0) if w["executed"] else 0.
        row = dict(run=run, side=side, zero=t, peak=apex, y=value, work=work,
                   speed=z["zero_cross_abs_rate_dps"], current_foot=float(p[leg + "_est_deg"]),
                   age=age, assisted=w.get("assisted_cycle", False))
        if n + 1 < len(zeros):
            return_zero = zeros[n+1]
            end = return_zero["zero_cross_time_ms"]
            if (return_zero["physical_next_peak_side"] == -side and
                    return_zero["previous_peak_time_ms"] == apex and 50 <= end-apex <= 520
                    and not any(t <= x < end for x in restarts)):
                row["return_zero"] = end
                row["retained"] = angle_at(ft, angles[leg], receipt, end, np.inf)
                row["post_apex_aid"] = any(a["executed"] and apex <= a["output_start_ms"] < end
                                           for a in energy["records"])
        observed[k] = row
        last = observed.get(k-2)
        if (not last or last["side"] != side or t-last["peak"] > 1200
                or any(last["peak"] <= x <= t for x in restarts)):
            continue
        previous = angle_at(ft, angles[leg], receipt, last["peak"], t)
        if previous is None:
            continue
        sample = dict(row, last=previous, delta_speed=row["speed"]-last["speed"],
                      delta_work=work-last["work"], delta_foot=row["current_foot"]-last["current_foot"])
        if last.get("retained") is not None:
            sample["last_retained"] = angle_at(ft, angles[leg], receipt, last["return_zero"], t)
        paired.append(sample)
    return run, paired


MODELS = {
    "persistence": [],
    "speed_change": ["delta_speed"],
    "work_change": ["delta_work"],
    "speed_and_work_change": ["delta_speed", "delta_work"],
    "speed_work_and_entry_foot": ["delta_speed", "delta_work", "delta_foot"],
}


def matrix(rows, terms):
    return np.array([[r[key] for key in terms] for r in rows], dtype=float).reshape(len(rows), len(terms))


def fit(rows, terms):
    return np.linalg.lstsq(matrix(rows, terms), [r["y"] - r["last"] for r in rows], rcond=None)[0]


def errors(rows, terms, coefficients):
    return np.array([r["last"] - r["y"] for r in rows]) + matrix(rows, terms) @ coefficients


def metrics(residuals):
    if not len(residuals):
        return dict(n=0, mae=None, rmse=None)
    return dict(n=len(residuals), mae=float(np.mean(abs(residuals))),
                rmse=float(np.sqrt(np.mean(residuals**2))))


def compare(train, held, sides=((1, "left"), (-1, "right"))):
    if set(train) & set(held) or len(train) < 2 or not held:
        raise ValueError("Specify at least two independent training runs and disjoint field runs")
    report = {}
    for side, label in sides:
        training = [r for rows in train.values() for r in rows if r["side"] == side]
        test = [r for rows in held.values() for r in rows if r["side"] == side]
        if len({r["run"] for r in training}) < 2 or not test:
            raise ValueError(f"Need eligible {label} observations in two training runs and in held data")
        models = {}
        for name, terms in MODELS.items():
            coefficients = fit(training, terms)
            folds = []
            coeffs = []
            for run in train:
                other = [r for r in training if r["run"] != run]
                fold = [r for r in training if r["run"] == run]
                coef = fit(other, terms)
                coeffs.append(coef)
                folds.extend(errors(fold, terms, coef))
            models[name] = dict(terms=terms, coefficients=coefficients.tolist(),
                                fold_coefficient_min=np.min(coeffs, axis=0).tolist(),
                                fold_coefficient_max=np.max(coeffs, axis=0).tolist(),
                                leave_one_run_out=metrics(np.asarray(folds)),
                                held=metrics(errors(test, terms, coefficients)),
                                held_by_run={r: metrics(errors([x for x in test if x["run"] == r], terms, coefficients))
                                             for r in held})
        report[label] = dict(models=models, best_training_mae=min(models, key=lambda n: models[n]["leave_one_run_out"]["mae"]),
                             training_ranges={key: [min(x[key] for x in training), max(x[key] for x in training)]
                                              for key in ("speed", "work", "delta_speed", "delta_work")},
                             entry_age_ms_p50_p95=np.percentile([x["age"] for x in test], [50, 95]).tolist(),
                             zero_to_apex_ms_p10_p50_p90=np.percentile([x["peak"]-x["zero"] for x in test], [10,50,90]).tolist())
    return report


def retained_rows(groups, omit_post_apex_aid=False):
    return {run: [dict(row, previous_apex=row["last"], measured_apex=row["y"],
                       y=row["retained"], last=row["last_retained"])
                  for row in rows if row.get("last_retained") is not None and row.get("retained") is not None
                  and not (omit_post_apex_aid and row["post_apex_aid"])] for run, rows in groups.items()}


# Fixed video-positive windows (floor-plane analysis, not a force sensor).
WINDOWS = {246618128: [(4088, 6043)], 320851567: [(3307, 6505)],
           63001416: [(4091, 4906), (5680, 6494)]}


def reference_window(folder, run):
    meta = json.loads((folder / "metadata.json").read_bytes())
    ft, angles, receipt, _, _ = frames_and_packets(folder, meta)
    returns = {z["previous_peak_time_ms"]: z for z in meta["energy_control_autonomous_zero_cross_events"]
               if z["event_kind"] == "energy_control_zero_cross"}
    output = []
    for p in meta["energy_control_autonomous_peak_events"]:
        t = p["peak_time_ms"]
        interval = next(((lo, hi) for lo, hi in WINDOWS[run] if lo <= t <= hi), None)
        z = returns.get(t)
        if interval is None or z is None or z["physical_next_peak_side"] != -p["physical_peak_side"]:
            continue
        end = z["zero_cross_time_ms"]
        if not 50 <= end - t <= 520:
            continue
        side = "left" if p["physical_peak_side"] == 1 else "right"
        output.append(dict(side=side, apex_ms=t, return_zero_ms=end, return_inside_window=end <= interval[1],
                           apex_deg=angle_at(ft, angles[side], receipt, t, np.inf),
                           retained_deg=angle_at(ft, angles[side], receipt, end, np.inf)))
    return output


def predicted_rows(train, groups, side, name, exclude_run):
    terms = MODELS[name]
    training = [r for rows in train.values() for r in rows if r["side"] == side]
    output = []
    for run, rows in groups.items():
        eligible = [r for r in rows if r["side"] == side]
        fit_rows = [r for r in training if not exclude_run or r["run"] != run]
        predicted = np.array([r["last"] for r in eligible]) + matrix(eligible, terms) @ fit(fit_rows, terms)
        output.extend(dict(r, predicted=float(y)) for r, y in zip(eligible, predicted))
    return output


def check_dose(rows, limits, target, ceiling, deadband, require_excess_for_trim):
    """Evaluate requested changes on the original trajectory without inventing new outcomes."""
    blocks = {}
    for label, subset in (("all", rows), ("before_6s", [r for r in rows if r["zero"] < 6000]),
                          ("from_6s", [r for r in rows if r["zero"] >= 6000])):
        if not subset:
            continue
        actual = np.array([r["y"] for r in subset])
        estimated = np.array([r["predicted"] for r in subset])
        work = np.array([r["work"] for r in subset])
        # Diagnostic at nominal modeled work, prior to pulse quantization and body reserves.
        err = target - estimated
        proposed = np.clip(30.6 * np.sign(err) * np.maximum(abs(err) - deadband, 0), -work/4, work/4)
        over = np.array([r["previous_apex"] for r in subset]) > ceiling
        veto = over & (proposed > 0)
        trim_veto = (~over) & (proposed < 0) & require_excess_for_trim
        guarded = np.where(veto | trim_veto, 0., proposed)
        active = guarded != 0
        blocks[label] = dict(n=len(subset), extra_before_veto=int(sum(proposed > 0)),
                             extra_after_veto=int(sum(guarded > 0)), trimmed=int(sum(guarded < 0)),
                             trims_without_excess_suppressed=int(sum(trim_veto)),
                             vetoed=int(sum(veto)), post_apex_aid=sum(bool(r["post_apex_aid"]) for r in subset),
                             forecast_error_mae_deg=float(np.mean(abs(actual-estimated))),
                             measured_target_error_mae_deg=float(np.mean(abs(target-actual))),
                             requested_correction_uJ_p10_p50_p90=np.percentile(guarded, [10,50,90]).tolist(),
                             correct_extra_direction=int(sum((guarded > 0) & (actual < target))),
                             correct_trim_direction=int(sum((guarded < 0) & (actual > target))),
                             sign_agrees_with_measured_error=int(sum(active & (guarded*(target-actual) > 0))),
                             nonzero_requests=int(sum(active)),
                             inside_training_speed_work=sum(all(limits[k][0] <= r[k] <= limits[k][1] for k in limits)
                                                           for r in subset),
                             observed_apex_median_deg=float(np.median([r["measured_apex"] for r in subset])),
                             measured_retained_median_deg=float(np.median(actual)),
                             decision_to_return_ms_p10_p50_p90=np.percentile(
                                 [r["return_zero"] - r["zero"] for r in subset], [10,50,90]).tolist())
    return blocks


def overswing_conflict(groups):
    """Compare the two objectives on recorded right strokes after overswing."""
    # 0.7 degrees is the older run-excluded right apex forecast MAE, rounded.
    eligible = [r for rows in groups.values() for r in rows if r["side"] == -1 and
                r["work"] > 0 and r["last"] > 5.7 and r.get("last_retained") is not None]
    result = {}
    for threshold in (None, 2.4, 2.9, 3.4):
        prior = [r for r in eligible if threshold is None or r["last_retained"] > threshold]
        measured = [r for r in prior if r.get("retained") is not None]
        result[str(threshold)] = dict(eligible=len(prior), has_return=sum("return_zero" in r for r in prior),
                                      measured=len(measured), next_apex_above5=sum(r["y"] > 5 for r in measured),
                                      retained_below2p4=sum(r["retained"] < 2.4 for r in measured),
                                      retained_below2p9=sum(r["retained"] < 2.9 for r in measured),
                                      retained_above3p4=sum(r["retained"] > 3.4 for r in measured),
                                      post_apex_aid=sum(r["post_apex_aid"] for r in measured))
    return result


def heading_by_phase(folders):
    """Gyro heading changes in complete 6–24 s strokes; positive yaw is leftward."""
    rows, coverage = [], {}
    for run, folder in folders.items():
        meta = json.loads((folder / "metadata.json").read_bytes())
        zeros = [z for z in meta["energy_control_autonomous_zero_cross_events"]
                 if z["event_kind"] == "energy_control_zero_cross"]
        peaks = {p["peak_time_ms"]: p["physical_peak_side"] for p in meta["energy_control_autonomous_peak_events"]}
        with (folder / "timeseries.csv").open(encoding="utf8", newline="") as stream:
            imu = [(float(r["time_s"])*1000, float(r["gyro_heading_deg"])) for r in csv.DictReader(stream)
                   if r["state_id"] == "3" and r["gyro_heading_valid"] == "1" and r["gyro_heading_deg"]]
        counts = dict(ordinary_pairs_in_window=0, phase_consistent=0, valid_heading=0)
        coverage[run] = counts
        if not imu:
            continue
        times, wrapped = np.array(imu).T
        if np.any(np.diff(times) < 0):
            raise ValueError(f"Non-monotonic IMU time in {folder}")
        heading = np.rad2deg(np.unwrap(np.deg2rad(wrapped)))
        for z, following in zip(zeros, zeros[1:]):
            t, end = z["zero_cross_time_ms"], following["zero_cross_time_ms"]
            if t < 6000 or end > 24000:
                continue
            counts["ordinary_pairs_in_window"] += 1
            peak, side = following["previous_peak_time_ms"], z["physical_next_peak_side"]
            if (peaks.get(peak) != side or following["physical_next_peak_side"] != -side
                    or not 50 <= peak-t <= 520 or not 50 <= end-peak <= 520):
                continue
            counts["phase_consistent"] += 1
            lo, hi = np.searchsorted(times, t, side="right")-1, np.searchsorted(times, end, side="left")
            if lo < 0 or hi == len(times) or np.max(np.diff(times[lo:hi+1])) > 25:
                continue
            counts["valid_heading"] += 1
            for inset in (0, 20):
                a, b, c, d = np.interp([t+inset, peak-inset, peak+inset, end-inset], times, heading)
                duration = np.array([peak-t, end-peak, end-t]) - 2*inset
                rows.append((run, side, inset, [b-a, d-c, d-a], duration))
    def summarize(selected):
        summary = {}
        for side, leg in [(1, "left"), (-1, "right")]:
            summary[leg] = {}
            for inset in (0, 20):
                group = [r for r in selected if r[1] == side and r[2] == inset]
                data = np.array([r[3] for r in group])
                section = {"n": len(data)}
                if len(data):
                    duration = np.array([r[4] for r in group])
                    for j, phase in enumerate(("outward", "returning", "start_to_end")):
                        section[phase] = dict(deg_p10_p50_p90=np.percentile(data[:, j], [10, 50, 90]).tolist(),
                                              duration_ms_p50=float(np.median(duration[:, j])),
                                              rate_dps_p50=float(np.median(1000*data[:, j]/duration[:, j])),
                                              leftward=int(sum(data[:, j] > 0)))
                summary[leg][f"inset_{inset}ms"] = section
        return summary
    return dict(window_ms=[6000, 24000], coverage=coverage, all_runs=summarize(rows),
                by_run={run: summarize([r for r in rows if r[0] == run]) for run in folders})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", type=Path, nargs="+", required=True)
    parser.add_argument("--holdout", type=Path, nargs="+", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    train, held = (dict(events(folder) for folder in folders) for folders in (args.train, args.holdout))
    if len(train) != len(args.train) or len(held) != len(args.holdout):
        raise ValueError("Duplicate run IDs in the supplied data")
    retained_train, retained_test = retained_rows(train), retained_rows(held)
    retained = compare(retained_train, retained_test)
    # Conditioning on a later pulse is solely an offline sensitivity check.
    no_aid_train, no_aid_test = retained_rows(train, True), retained_rows(held, True)
    no_aid = None
    if (sum(any(r["side"] == -1 for r in rows) for rows in no_aid_train.values()) >= 2
            and any(r["side"] == -1 for rows in no_aid_test.values() for r in rows)):
        no_aid = compare(no_aid_train, no_aid_test, ((-1, "right"),))["right"]
    folders = dict(zip(list(train) + list(held), args.train + args.holdout))
    video = {r: reference_window(folders[r], r) for r in folders if r in WINDOWS}
    settings = {"left": ("speed_and_work_change", 1., 2.5, 0.2), "right": ("persistence", 2.9, 5., 0.5)}
    dose = {}
    for side, leg in [(1, "left"), (-1, "right")]:
        name, target, ceiling, band = settings[leg]
        limits = retained[leg]["training_ranges"]
        dose[leg] = {}
        for label, series in [("older_leave_one_run_out", retained_train), ("held", retained_test)]:
            predictions = predicted_rows(retained_train, series, side, name, label != "held")
            dose[leg][label] = {
                "no_band": check_dose(predictions, limits, target, ceiling, 0., False),
                "soft_band": check_dose(predictions, limits, target, ceiling, band, False),
                "selected": check_dose(predictions, limits, target, ceiling, band, side == -1),
            }
    result = dict(training=list(train), held_out=list(held), apex=compare(train, held), return_zero=retained,
                  right_return_without_later_aid=no_aid, video_positive_reference=video,
                  retained_model_and_target_ceiling_band=settings, retained_dose=dose,
                  held_gyro_heading=heading_by_phase({r: folders[r] for r in held}),
                  right_overswing_conflict=dict(older=overswing_conflict(train), held=overswing_conflict(held)))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf8")


if __name__ == "__main__":
    main()
