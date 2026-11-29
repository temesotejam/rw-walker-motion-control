"""Can completed-cycle wheel work identify a direction correction at constant mean work?

Compare four November 27 walks against the two held-out November 29 walks. Positive
D means right minus left passive leg excursion. W is the firmware's estimate in
units of 100 µJ for completed pulses. These are observational checks of one cycle.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


HISTORICAL = (64352791, 72996579, 105712643, 302756926)
RECENT = (79914972, 196563077)


def table(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def read_walk(local, run):
    folder = local / str(run) / "decoded"
    pulses = [p for p in table(folder / "walking_energy.csv")
              if p["executed"] == p["completion_work_valid"] == "True"]
    zero = {int(e["previous_peak_time_ms"]): int(e["zero_cross_time_ms"])
            for e in table(folder / "energy_control_autonomous_zero_cross_events.csv")
            if e["event_kind"] == "energy_control_zero_cross"}
    for p in pulses:
        crossing = zero.get(int(p["peak_ms"]))
        p["ordinary"] = (crossing is not None and crossing <= int(p["output_start_ms"])
                         and p["return_event"] == p["optional"] == p["rescue"] == "False"
                         and p["charge_supported"] == p["work_rate_supported"] == "True")
    cycles = []
    for row in table(folder / "gait_turn.csv"):
        if not row["right_swing_deg"] or not row["left_swing_deg"] or not row["yaw_delta_deg"]:
            continue
        start, end = int(row["start_ms"]), int(row["end_ms"])
        commands = [p for p in pulses if start < int(p["output_end_ms"]) <= end]
        def side_work(side, ordinary=False):
            return sum(float(p["elapsed_work_pred_j"])*1e4 for p in commands
                       if int(p["side"]) == side and (not ordinary or p["ordinary"]))
        cycles.append(dict(start=start, end=end, pulses=commands, right=side_work(1), left=side_work(-1),
                           postzero=side_work(1, True)-side_work(-1, True), yaw=float(row["yaw_delta_deg"]),
                           gap=float(row["right_swing_deg"])-float(row["left_swing_deg"])))
    return cycles


def transitions(walks):
    return np.array([[a["gap"], b["gap"], a["right"], a["left"], a["postzero"], b["right"]-b["left"]]
                     for cycles in walks for a,b in zip(cycles, cycles[1:]) if a["end"] == b["start"]])


def features(data, model):
    gap, _, right, left, postzero, receiving = data.T
    inputs = {"baseline": [], "prior_all": [right-left], "prior_separate_sides": [right,left],
              "prior_ordinary_postzero": [postzero], "receiving_all": [receiving]}
    return np.column_stack([np.ones_like(gap), gap, *inputs[model]])


def compare(train, test):
    results = {}
    for model in ("baseline","prior_all","prior_separate_sides","prior_ordinary_postzero","receiving_all"):
        coef = np.linalg.lstsq(features(train, model), train[:,1], rcond=None)[0]
        errors = test[:,1] - features(test, model) @ coef
        results[model] = dict(coefficients=coef.tolist(), test_mae_deg=float(abs(errors).mean()))
    return results


def charge(width, p):
    tau = float(p["start_tau_s"])*1000
    initial, goal = float(p["start_i0_ma"]), float(p["start_goal_ma"])
    return goal*width + (goal-initial)*tau*math.expm1(-width/tau)


def possible_changes(pulse, sign, cover_donor_target):
    # Retain actual starting current, selected guard and one-ms command quantization.
    width = int(pulse["guarded_ms"])
    if width <= 0 or charge(width, pulse) <= 0:
        return []
    work = float(pulse["output_work_pred_j"])*1e6
    available = float(pulse["available_j"])*1e6
    target = float(pulse["target_j"])*1e6
    changes = []
    for step in range(1, min(width//10, 5)+1):
        change_ms = sign*step
        new_width = width+change_ms
        if not 0 < new_width <= int(pulse["envelope_before_ms"]):
            continue
        delta = work*(charge(new_width, pulse)/charge(width, pulse) - 1)
        if sign*delta > 0 and (sign > 0 or not cover_donor_target or available+work+delta >= target):
            changes.append((change_ms,delta))
    return changes


def feasible_pairs(cycles, cover_donor_target):
    """Optimistic retrospective pairing. At decision time only the last completed gap is known."""
    pending = None
    eligible = donors = receivers = 0
    pairs = []
    for prev, current in zip(cycles, cycles[1:]):
        if current["start"] != prev["end"] or abs(prev["gap"]) < 1:
            pending = None
            continue
        strong = int(np.sign(prev["gap"]))
        for p in current["pulses"]:
            ms = int(p["output_start_ms"])
            if not p["ordinary"] or ms < current["start"]:
                continue
            eligible += 1
            if pending and (pending["side"] != strong or ms-pending["ms"] > prev["end"]-prev["start"]):
                pending = None
            if int(p["side"]) == strong:
                changes = possible_changes(p, -1, cover_donor_target)
                donors += bool(changes)
                pending = dict(ms=ms, side=strong, changes=changes) if changes else None
                continue
            can_add = possible_changes(p, 1, cover_donor_target)
            receivers += bool(can_add)
            if not pending or not can_add:
                continue
            # The donor precedes its receiver; compare only near-energy-neutral integer pairs.
            matches = [(abs(released), dt1, released, dt2, spent)
                       for dt1,released in pending["changes"] for dt2,spent in can_add
                       if abs(released+spent) <= min(1., .2*abs(released))]
            if matches:
                _,dt1,released,dt2,spent = max(matches)
                pairs.append(dict(donor_ms=pending["ms"], receiver_ms=ms, donor_side=strong,
                                  donor_change_ms=dt1, receiver_change_ms=dt2,
                                  donor_change_uj=released, receiver_change_uj=spent))
            pending = None
    return dict(ordinary_candidates=eligible, usable_donors=donors, usable_receivers=receivers, pairs=pairs)


def run_audit(local):
    walks = {r: read_walk(local,r) for r in (*HISTORICAL, *RECENT)}
    past = transitions([walks[r] for r in HISTORICAL])
    new = transitions([walks[r] for r in RECENT])
    forward = compare(past, new)
    report = dict(historical_transitions=len(past), recent_transitions=len(new),
                  old_fit_new_evaluation=forward, new_fit_old_evaluation=compare(new, past), walks={})
    for run, cycles in walks.items():
        one_walk = transitions([cycles])
        gap, yaw = np.array([(c["gap"], c["yaw"]) for c in cycles]).T
        gain = float(gap@yaw / (gap@gap))
        actual = sum(bool(float(p["turn_command_adjustment_j"] or 0)) for c in cycles for p in c["pulses"])
        info = dict(test_transitions=len(one_walk), previously_applied_steering=actual,
                    slope_yaw_per_gap=gain, fitted_within_this_walk=compare(one_walk, one_walk))
        for name, cover in (("cover_donor_target",True), ("disregard_donor_target",False)):
            result = feasible_pairs(cycles, cover)
            change = sum(p["donor_side"]*(p["donor_change_uj"]-p["receiver_change_uj"])
                         for p in result["pairs"])/100
            result["one_step_lagged_yaw_sum_deg"] = gain*change*forward["prior_all"]["coefficients"][-1]
            result["one_step_receiving_yaw_sum_deg"] = gain*change*forward["receiving_all"]["coefficients"][-1]
            info[name] = result
        report["walks"][run] = info
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--local", type=Path, default=Path("analysis/local"))
    parser.add_argument("--output", type=Path, default=Path("analysis/local/20261129-ground/steering-work.json"))
    args = parser.parse_args()
    report = run_audit(args.local)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")
