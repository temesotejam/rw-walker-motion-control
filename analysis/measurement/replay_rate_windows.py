"""Offline 83 ms lateral-rate forecasting from walking logs, tested on video events.

--trials and --history take decoded directories from convert_rwlog_to_csv.py.
The observations table is heldout.csv from fit_transfer_proxy.py --hold-out-runs.
--search selects hyperparameters using only whole trials inside each training fold.
Default fixed replay uses the same-build archives and 75-neighbour local regression.
--extra takes an independently labelled video-event table and its LED anchors.
"""
import argparse
import csv
import json
from bisect import bisect_left, bisect_right
from functools import lru_cache
from itertools import product
from pathlib import Path

import numpy as np

from fit_transfer_proxy import POST_MS, PRE_MS, Trial, fit, predict, read_csv
from measure_transfer_speeds import CausalFootFeatures, gyro_samples

HORIZON_MS = PRE_MS + POST_MS
KINEMATICS = ("rate", "angle", "direction")
FEET = ("receiving_foot", "other_foot")
RATE_HISTORY = ("rate_25", "rate_60", "rate_110", "rate_175", "rate_290", "angle_150")
MOTOR = ("rpm", "current", "command", "command_35", "since_change", "changed_command")
IMU = ("ax", "ay", "az", "gx", "gz", "fore_aft_angle")
FEATURES = KINEMATICS + FEET + RATE_HISTORY + IMU + MOTOR
DEFAULT_FIELDS = KINEMATICS + FEET + RATE_HISTORY + MOTOR
SMALL_MODEL = ("entry_dps", "body_deg", "receiving_deg", "other_deg")


class Trace:
    def __init__(self, folder):
        metadata = json.loads((folder / "metadata.json").read_text(encoding="utf8"))
        header = json.loads((folder / "header.json").read_text(encoding="utf8"))
        self.run = int(header["run_start_us"])
        self.build = metadata.get("diagnostic_build_id")
        self.profile = (metadata.get("measurement_mode"), float(metadata["work_target_deg"]),
                        float(metadata["mekf_gyro_y_scale"]))
        if not self.build or not self.profile[0] or not np.all(np.isfinite(self.profile[1:])):
            raise ValueError(f"Missing drive profile or IMU calibration: {folder}")
        rows = read_csv(folder / "timeseries.csv")
        self.camera = CausalFootFeatures(metadata)
        epoch = self.camera.epoch_us
        self.ts, self.rate, self.angle = gyro_samples(metadata, rows, epoch)
        stamps = {round(t * 1000) for t in self.ts}
        self.ready, self.imu = [], []
        self.motor_time, self.motor = [], []
        self.change_time, self.changed = [], []
        last_command = None
        for row in rows:
            if row["state_id"] != "3":
                continue
            tick = float(row["t_test_ms"]) + 1
            stamp = (int(row["body_rate_sample_time_us"] or 0) - epoch) & 0xffffffff
            if stamp in stamps:
                stamps.remove(stamp)
                self.ready.append(max(tick, stamp / 1000))
                self.imu.append(tuple(float(row[k]) for k in
                                      ("ax_g", "ay_g", "az_g", "gx_dps", "gz_dps", "roll_mekf_abs_deg")))
            clocks = [int(row[k] or 0) for k in ("roller_speed_read_end_us",
                      "roller_current_sample_time_us", "roller_applied_command_time_us")]
            if not all(clocks) or row["roller_speed_valid"] != "1" or row["roller_current_valid"] != "1":
                continue
            ready = max(tick, *((((c-epoch+2**31) % 2**32) - 2**31)/1000 for c in clocks))
            if self.motor_time and ready < self.motor_time[-1]:
                continue
            motor = tuple(float(row[k]) for k in
                          ("roller_speed_rpm", "roller_actual_current_mA", "roller_applied_current_mA"))
            self.motor_time.append(ready)
            self.motor.append(motor)
            if motor[2] != last_command:
                self.change_time.append(ready)
                self.changed.append(motor[2] or last_command or 0)
                last_command = motor[2]
        if stamps or len(self.imu) != len(self.ts) or self.ready != sorted(self.ready):
            raise ValueError(f"Could not reconstruct monotone IMU receipts: {folder}")

    def features_at(self, cutoff, direction=None):
        """Read only sensors received by cutoff; a post-event IMU value is unnecessary."""
        i = bisect_right(self.ready, cutoff) - 1
        if i < 0 or cutoff-self.ts[i] > 16:
            return None
        d = direction if direction is not None else (1 if self.rate[i] >= 0 else -1)
        angle, rate = d*self.angle[i], d*self.rate[i]
        if direction is None and (not -10 <= angle <= 5 or not 3 <= rate <= 95):
            return None
        foot = self.camera.foot_at_us(self.camera.epoch_us + cutoff*1000)
        left, right = foot["left_deg"], foot["right_deg"]
        if left is None or right is None:
            return None
        receiving, other = (right, left) if d == 1 else (left, right)
        past = [max(0, bisect_right(self.ready, cutoff-gap)-1) for gap in (25, 60, 110, 175, 290, 150)]
        history = [d*self.rate[j] for j in past[:5]] + [d*self.angle[past[-1]]]
        ax, ay, az, gx, gz, roll = self.imu[i]
        m = bisect_right(self.motor_time, cutoff)-1
        prev = bisect_right(self.motor_time, cutoff-35)-1
        change = bisect_right(self.change_time, cutoff)-1
        rpm, amps, command = self.motor[m] if m >= 0 else (0, 0, 0)
        previous_command = self.motor[prev][2] if prev >= 0 else 0
        elapsed = min(500., cutoff-self.change_time[change]) if change >= 0 else 500.
        changed_command = self.changed[change] if change >= 0 else 0
        return [rate, angle, d, receiving, other, *history, d*ax, ay, az, gx, d*gz, roll,
                d*rpm, d*amps, d*command, d*previous_command, elapsed, d*changed_command]

    def target_at(self, cutoff, direction):
        after = cutoff + HORIZON_MS
        j = bisect_left(self.ts, after)
        if j >= len(self.ts) or self.ts[j]-after > 10:
            return None
        return direction*self.rate[j]

    def windows(self):
        inputs, targets = [], []
        for cutoff in np.arange(80, self.ready[-1]-HORIZON_MS, 10):
            x = self.features_at(cutoff)
            if x is not None:
                y = self.target_at(cutoff, x[2])
                if y is not None:
                    inputs.append(x)
                    targets.append(y)
        if not targets:
            raise ValueError(f"No usable training windows in {self.run}")
        return np.asarray(inputs), np.asarray(targets)

    def event_features(self, events):
        inputs = []
        for e in events:
            side = {"L":-1, "R":1}[e["side"]]
            x = self.features_at(e["entry_cutoff_ms"], side)
            y = self.target_at(e["entry_cutoff_ms"], side)
            if x is None or y is None or not np.isclose(y, e["post_dps"], atol=1e-7, rtol=0):
                raise ValueError(f"Video target does not agree with IMU samples: {self.run} frame {e['frame']}")
            if not np.isclose(x[0], e["entry_dps"], atol=1e-7, rtol=0):
                raise ValueError("Video table and IMU entry times differ")
            inputs.append(x)
        return np.asarray(inputs)


def forecast(train, target, columns, method, regularity):
    indices = [FEATURES.index(k) for k in columns]
    x = np.concatenate([v[0] for v in train])[:, indices]
    y = np.concatenate([v[1] for v in train])
    # Scaling, neighbours and regression all come exclusively from training runs.
    mu = x.mean(axis=0)
    scale = np.maximum(x.std(axis=0), 1e-6)
    x = (x-mu)/scale
    target = (target[:, indices]-mu)/scale
    if method == "ridge":
        gram = x.T@x + np.eye(len(columns))*regularity*len(y)
        coef = np.linalg.solve(gram, x.T@(y-y.mean()))
        return y.mean() + target@coef
    result = []
    k = min(int(regularity), len(y))
    for point in target:
        delta = x-point
        dist = (delta**2).mean(axis=1)
        near = np.argpartition(dist, k-1)[:k]
        weights = np.exp(-2*dist[near]/max(1e-6, dist[near].max()))
        dy = y[near]
        mean = np.average(dy, weights=weights)
        vectors = delta[near]
        offset = np.average(vectors, axis=0, weights=weights)
        centered = vectors-offset
        gram = (centered.T*weights)@centered + np.eye(len(columns))*.25*weights.sum()
        coef = np.linalg.solve(gram, (centered.T*weights)@(dy-mean))
        result.append(mean-offset@coef)
    return np.asarray(result)


def summary(rows):
    errors = np.array([abs(r["dense_dps"]-r["post_dps"]) for r in rows])
    if not len(errors):
        return {"n":0}
    return {"n":len(errors), "mae_dps":float(errors.mean()), "p90_abs_dps":float(np.quantile(errors,.9))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", nargs="+", type=Path, required=True)
    parser.add_argument("--history", nargs="+", type=Path, default=[])
    parser.add_argument("--observations", type=Path, required=True)
    parser.add_argument("--extra", nargs=2, type=Path, metavar=("VIDEO_EVENTS","LED_ANCHORS"))
    parser.add_argument("--search", action="store_true")
    parser.add_argument("--neighbors", type=int, default=75)
    parser.add_argument("--use-history", action="store_true")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.neighbors < 1 or ((args.search or args.use_history) and not args.history):
        parser.error("Use a positive neighbour count; --search and --use-history require --history")
    if args.search and (args.extra or args.use_history or args.neighbors != 75):
        parser.error("Run the nested search separately from the frozen model")
    traces, paths, primary, archive = {}, {}, [], []
    for dirs, ids in ((args.trials, primary), (args.history, archive)):
        for folder in dirs:
            trace = Trace(folder)
            if trace.run in traces:
                parser.error(f"Training/test run duplicated: {trace.run}")
            traces[trace.run], paths[trace.run] = trace, folder
            ids.append(trace.run)
        ids.sort()
    if len(primary) < (3 if args.search else 2):
        parser.error("Need at least three primary trials for a nested search and two for fixed replay")
    if len({traces[r].build for r in primary}) != 1:
        parser.error("Primary trials must have the same firmware build")
    if len({trace.profile for trace in traces.values()}) != 1:
        parser.error("Use matching measurement modes, target angles and gyro scales across archives")

    observed = {run:[] for run in primary}
    for r in read_csv(args.observations):
        run = int(r["run"])
        if run not in observed:
            parser.error(f"Missing primary run {run} referenced by --observations")
        observed[run].append({**r, **{k:float(r[k]) for k in (*SMALL_MODEL, "post_dps", "entry_cutoff_ms")}})
    if not all(observed.values()):
        parser.error("Each primary trial must have reference observations")
    if any(len({int(r["frame"]) for r in rows}) != len(rows) for rows in observed.values()):
        parser.error("Repeated observations of the same video frame in a trial")
    evaluation = dict(observed)
    if args.extra:
        labels = read_csv(args.extra[0])
        ids = {int(r["run_start_us"]) for r in labels}
        if len(ids) != 1 or not ids.issubset(primary):
            parser.error("Extra video labels must belong to one supplied primary trial")
        run = ids.pop()
        extra = Trial(paths[run], *args.extra).rows()
        if not extra or {int(r["frame"]) for r in extra} & {int(r["frame"]) for r in observed[run]}:
            parser.error("Need separately labelled, usable, distinct extra frames")
        evaluation = {run:extra}
    windows = {run:traces[run].windows() for run in traces}
    x_test = {run:traces[run].event_features(rows) for run,rows in evaluation.items()}
    if args.search:
        columns = [KINEMATICS, KINEMATICS+FEET, KINEMATICS+RATE_HISTORY, KINEMATICS+FEET+RATE_HISTORY,
                   DEFAULT_FIELDS, DEFAULT_FIELDS+IMU]
        arms = list(product(columns, ("primary","all","archive"),
                            (("ridge",.05),("local",75),("local",200))))
    else:
        arms = [(DEFAULT_FIELDS, "all" if args.use_history else "primary", ("local", args.neighbors))]

    @lru_cache(None)
    def estimate(j, train, test):
        columns, corpus, (method, param) = arms[j]
        runs = (list(train) if corpus != "archive" else []) + (archive if corpus != "primary" else [])
        if test in runs:
            raise ValueError(f"Held-out trial {test} in training set")
        return forecast([windows[r] for r in runs], x_test[test], columns, method, param)

    def select(runs):
        scores = []
        for j in range(len(arms)):
            per_run = []
            for valid in runs:
                training = tuple(r for r in runs if r != valid)
                pred = estimate(j, training, valid)
                actual = np.asarray([v["post_dps"] for v in evaluation[valid]])
                per_run.append(float(np.mean(abs(pred-actual))))
            scores.append(np.mean(per_run))
        return int(np.argmin(scores)), list(map(float,scores))

    output, selections = [], {}
    for test, rows in evaluation.items():
        train = tuple(n for n in primary if n != test)
        which, scores = select(train) if args.search else (0, [])
        selections[test] = {"settings":arms[which], "inner_mae_dps":min(scores) if scores else None}
        pred = estimate(which, train, test)
        baseline = fit([r for n in train for r in observed[n]], SMALL_MODEL)
        for row, value in zip(rows, pred):
            output.append({"run":test, "frame":int(row["frame"]), "side":row["side"], "post_dps":row["post_dps"],
                           "dense_dps":float(value), "original_dps":predict(baseline,row)})
    report = {"window_count_by_run":{n:len(v[1]) for n,v in windows.items()},
              "build_by_run":{n:t.build for n,t in traces.items()}, "settings_count":len(arms),
              "outer_choices":selections, "pooled":summary(output),
              "by_run":{r:summary([p for p in output if p["run"]==r]) for r in evaluation},
              "by_side":{s:summary([p for p in output if p["side"]==s]) for s in ("L","R")},
              "below_25_dps":summary([p for p in output if p["post_dps"]<25])}
    if args.search:
        which, scores = select(tuple(primary))
        report.update(full_selection=arms[which], equal_run_cv=[{"settings":a, "mae_dps":e}
                                                                  for a,e in zip(arms,scores)])
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out/"summary.json").write_text(json.dumps(report,indent=2)+"\n", encoding="utf8")
    with (args.out/"predictions.csv").open("w",newline="",encoding="utf8") as fp:
        writer = csv.DictWriter(fp,fieldnames=output[0])
        writer.writeheader()
        writer.writerows(output)
    print(json.dumps(report["pooled"]))


if __name__ == "__main__":
    main()
