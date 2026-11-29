"""Fixed linear forecast of the lateral body rate about 83 ms after entry.

Use --predict for one evaluation. With --trials, calibrate on decoded walk logs
and video-labelled events and evaluate with each complete walk held out.
"""
import argparse
import csv
import json
import math
from bisect import bisect_left, bisect_right
from pathlib import Path
from typing import NamedTuple

COEFFICIENT_NAMES = ("intercept_dps", "entry_dps", "foot_difference_deg", "directional_current_ma")
COEFFICIENTS = (2.1359636482780657, 1.0772008011935545, 1.1628954080148717, -0.11123218155241958)


def transfer_rate(entry_dps, receiving_deg, other_deg, current_ma):
    """Predict deg/s toward the receiving foot. Entry and measured current use that direction."""
    if not all(map(math.isfinite, (entry_dps, receiving_deg, other_deg, current_ma))):
        raise ValueError("Prediction requires finite body rate, foot angles and measured current")
    bias, speed, feet, current = COEFFICIENTS
    return bias + speed * entry_dps + feet * (receiving_deg - other_deg) + current * current_ma


class Sample(NamedTuple):
    entry_dps: float
    receiving_deg: float
    other_deg: float
    directional_current_ma: float
    post_dps: float

    def design(self):
        return (1., self.entry_dps, self.receiving_deg - self.other_deg, self.directional_current_ma)


class Trace:
    def __init__(self, folder):
        from fit_transfer_proxy import POST_MS, PRE_MS, read_csv
        from measure_transfer_speeds import CausalFootFeatures, gyro_samples

        self.horizon_ms = PRE_MS + POST_MS
        self.folder = folder
        header = json.loads((folder / "header.json").read_text(encoding="utf8"))
        meta = json.loads((folder / "metadata.json").read_text(encoding="utf8"))
        self.run = int(header["run_start_us"])
        self.profile = (meta["diagnostic_build_id"], meta["measurement_mode"],
                        float(meta["work_target_deg"]), float(meta["mekf_gyro_y_scale"]))
        if not all(self.profile[:2]) or not all(map(math.isfinite, self.profile[2:])):
            raise ValueError(f"Missing build, drive profile or gyro scale in {folder}")
        rows = read_csv(folder / "timeseries.csv")
        self.camera = CausalFootFeatures(meta)
        epoch = self.camera.epoch_us
        self.ts, self.rate, self.angle = gyro_samples(meta, rows, epoch)
        first_ticks = {}
        self.tick, self.current = [], []
        for row in rows:
            if row["state_id"] != "3":
                continue
            # The recorded control tick is rounded down to an integer millisecond.
            tick = float(row["t_test_ms"]) + 1
            raw_gyro = int(row["body_rate_sample_time_us"] or 0)
            if raw_gyro:
                first_ticks.setdefault((raw_gyro - epoch) & 0xffffffff, tick)
            stamp = int(row["roller_current_sample_time_us"] or 0)
            value = row["roller_actual_current_mA"]
            current = None
            if row["roller_current_valid"] == "1" and stamp and value != "":
                stamp_ms = ((stamp - epoch + 2**31) % 2**32 - 2**31) / 1000
                if math.isfinite(float(value)):
                    current = (stamp_ms, float(value))
            self.tick.append(tick)
            self.current.append(current)
        self.ready = [max(t, first_ticks[round(t * 1000)]) for t in self.ts]
        if not self.ready or self.ready != sorted(self.ready) or self.tick != sorted(self.tick):
            raise ValueError(f"Missing or unordered control receipts in {folder}")

    def sample(self, cutoff, direction=None):
        """Read only inputs known at cutoff; the later gyro sample is the training label."""
        i = bisect_right(self.ready, cutoff) - 1
        k = bisect_right(self.tick, cutoff) - 1
        if i < 0 or cutoff - self.ts[i] > 16 or k < 0:
            return None
        measured = self.current[k]
        if measured is None or measured[0] > cutoff:
            return None
        if direction is None:
            direction = 1 if self.rate[i] >= 0 else -1
            if (self.angle[i] is None or not -10 <= direction * self.angle[i] <= 5
                    or not 3 <= direction * self.rate[i] <= 95):
                return None
        elif direction not in (-1, 1):
            raise ValueError("Receiving side must be +1 (right) or -1 (left)")
        foot = self.camera.foot_at_us(self.camera.epoch_us + 1000 * cutoff)
        left, right = foot["left_deg"], foot["right_deg"]
        if left is None or right is None:
            return None
        after = cutoff + self.horizon_ms
        j = bisect_left(self.ts, after)
        if j == len(self.ts) or self.ts[j] - after > 10:
            return None
        receiving, other = (right, left) if direction == 1 else (left, right)
        return Sample(direction * self.rate[i], receiving, other, direction * measured[1],
                      direction * self.rate[j])

    def windows(self):
        cuts = range(80, math.ceil(self.ready[-1] - self.horizon_ms), 10)
        return [observation for t in cuts if (observation := self.sample(t)) is not None]

    def event_samples(self, rows):
        samples, omitted = [], []
        for row in rows:
            side = row["side"]
            direction = {"L": -1, "R": 1}[side]
            cutoff = float(row["entry_cutoff_ms"])
            sample = self.sample(cutoff, direction)
            info = dict(run=self.run, frame=int(row["frame"]), side=side, entry_cutoff_ms=cutoff)
            if sample is None:
                omitted.append(info)
                continue
            for key in ("entry_dps", "receiving_deg", "other_deg", "post_dps"):
                if not math.isclose(getattr(sample, key), float(row[key]), abs_tol=1e-7, rel_tol=0):
                    raise ValueError(f"{key} disagrees with the synchronized label at {info}")
            samples.append((info, sample))
        return samples, omitted


def fit_linear(windows, events):
    """Give the mean squared error of the windows and of the events equal weight."""
    import numpy as np

    blocks = []
    for samples in (windows, events):
        if not samples:
            raise ValueError("Need both walking windows and video events to fit")
        block = np.asarray([(*s.design(), s.post_dps) for s in samples])
        blocks.append(block / math.sqrt(len(samples)))
    data = np.vstack(blocks)
    coef, _, rank, _ = np.linalg.lstsq(data[:, :-1], data[:, -1], rcond=None)
    if rank != len(COEFFICIENT_NAMES):
        raise ValueError("Calibration data cannot identify all four coefficients")
    return coef


def errors(predictions):
    def summary(rows):
        errors = [abs(r["predicted_dps"] - r["post_dps"]) for r in rows]
        return dict(n=len(errors), mae_dps=sum(errors) / len(errors) if errors else None)

    return dict(all=summary(predictions),
                left=summary([r for r in predictions if r["side"] == "L"]),
                right=summary([r for r in predictions if r["side"] == "R"]),
                below_25_dps=summary([r for r in predictions if r["post_dps"] < 25]))


def calibrate(folders, observation_path, extra, out):
    from fit_transfer_proxy import Trial, read_csv

    traces = [Trace(folder) for folder in folders]
    runs = [trace.run for trace in traces]
    if len(runs) < 2 or len(set(runs)) != len(runs) or len(set(t.profile for t in traces)) != 1:
        raise ValueError("Supply distinct walks from the same build, mode, target and gyro calibration")
    labels = read_csv(observation_path)
    keys = {(int(r["run"]), int(r["frame"])) for r in labels}
    if {r for r, _ in keys} != set(runs) or len(keys) != len(labels):
        raise ValueError("Provide distinct video events for every supplied walking trial")
    windows, events, omitted = {}, {}, []
    for trace in traces:
        windows[trace.run] = trace.windows()
        group = [row for row in labels if int(row["run"]) == trace.run]
        events[trace.run], missed = trace.event_samples(group)
        omitted.extend(missed)
        if not windows[trace.run] or not events[trace.run]:
            raise ValueError(f"No usable windows or video events in trial {trace.run}")

    def fit(runs):
        return fit_linear([s for r in runs for s in windows[r]],
                          [s for r in runs for _, s in events[r]])

    folds = {r: fit([other for other in runs if other != r]) for r in runs}
    result = dict(coefficients=dict(zip(COEFFICIENT_NAMES, fit(runs))),
                  window_count_by_run={r: len(s) for r, s in windows.items()},
                  held_out_coefficients_by_run={r: dict(zip(COEFFICIENT_NAMES, c)) for r, c in folds.items()},
                  omitted_events=omitted)

    def predict_rows(group, partition):
        return [dict(partition=partition, **info, **s._asdict(),
                     predicted_dps=float(folds[info["run"]] @ s.design()))
                for info, s in group]

    predictions = predict_rows([e for group in events.values() for e in group], "held_out")
    result["held_out"] = errors(predictions)
    if extra:
        extra_keys = [(int(r["run_start_us"]), int(r["frame_lo"])) for r in read_csv(extra[0])]
        source = {r for r, _ in extra_keys}
        if (len(source) != 1 or not source.issubset(runs) or keys.intersection(extra_keys)
                or len(set(extra_keys)) != len(extra_keys)):
            raise ValueError("Extra events must be new frames from one of the supplied trials")
        trace = next(t for t in traces if t.run in source)
        extra_rows = Trial(trace.folder, *extra).rows()
        group, missed = trace.event_samples(extra_rows)
        available = {int(r["frame"]) for r in extra_rows}
        missed.extend(dict(run=r, frame=f) for r, f in extra_keys if f not in available)
        extra_predictions = predict_rows(group, "extra")
        result["extra"] = errors(extra_predictions)
        result["extra_label_count"] = len(extra_keys)
        result["omitted_extra_events"] = missed
        predictions.extend(extra_predictions)
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf8")
    with (out / "predictions.csv").open("w", newline="", encoding="utf8") as stream:
        writer = csv.DictWriter(stream, fieldnames=predictions[0])
        writer.writeheader()
        writer.writerows(predictions)
    print(json.dumps(result, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--predict", nargs=4, type=float, metavar=("ENTRY", "RECEIVING", "OTHER", "DIRECTIONAL_CURRENT"))
    mode.add_argument("--trials", nargs="+", type=Path, metavar="DECODED")
    parser.add_argument("--observations", type=Path, help="heldout.csv from fit_transfer_proxy.py --hold-out-runs")
    parser.add_argument("--extra", nargs=2, type=Path, metavar=("VIDEO_EVENTS", "LED_ANCHORS"))
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.predict is not None:
        if args.observations or args.extra or args.out:
            parser.error("Use --predict by itself")
        print(transfer_rate(*args.predict))
    else:
        if args.observations is None or args.out is None:
            parser.error("--trials requires --observations and --out")
        calibrate(args.trials, args.observations, args.extra, args.out)


if __name__ == "__main__":
    main()
