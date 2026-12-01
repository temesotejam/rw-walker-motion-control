"""Rightward support transfer: effective floor losses and an energy-bounded pulse.

Analyse the two November 29 recordings. A leave-one-walk-out predictor and a
retrospective perturbation about the measured path answer different questions.
Angles are degrees, times are ms, currents are mA and energies are microjoules.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from transfer_rollout import Walk, physical_gain, gyro_samples, measurement_epoch


RUNS = (79914972, 196563077)
K_RIGHT = .1019214
MASS_KG = .1997
# Independently identified on six November 25 walks, see transfer_rollout.fit.
GAIN = .29808969
STIFFNESS = 78.79856778
DAMPING = .60894576
GOAL_RATE = 5.
MOTOR_WORK = .5978255936  # uJ/(degree/s * mC)
RIGHT_ACCEL = float(physical_gain(1))


def table(path):
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def measured_approaches(local, run):
    folder = local / str(run) / "decoded"
    meta = json.loads((folder / "metadata.json").read_bytes())
    if meta["walking_energy"]["truncated"] or meta["energy_control_autonomous_event_overflow"]:
        raise ValueError(f"Truncated events in {run}")
    walk = Walk(folder, run)
    zero = {r["previous_peak_time_ms"]: r for r in meta["energy_control_autonomous_zero_cross_events"]
            if r["event_kind"] == "energy_control_zero_cross" and r["physical_next_peak_side"] == 1}
    rescue = {(r["previous_peak_time_ms"],r["zero_cross_time_ms"]):r
              for r in meta["energy_control_autonomous_zero_cross_events"]
              if r["event_kind"]=="inward_stall_rescue" and r["physical_next_peak_side"]==1}
    packets = {int(p["slot_us"])//25000:p for p in table(folder/"foot_periodic.csv")}
    episodes = []
    for command in walk.records:
        if not command["return_event"] or command["side"] != 1:
            continue
        start = command["output_start_ms"]
        reached = zero.get(command["peak_ms"])
        if reached:
            end = reached["zero_cross_time_ms"]
        else:
            # Mechanical return point in recorded angle, before any restart.
            window = np.flatnonzero((walk.t >= start) & (walk.t <= start+430))
            end = int(walk.t[window[np.argmax(walk.yx[window])]])
        if end <= start:
            raise ValueError("Invalid optical/IMU event ordering")
        time = np.arange(start, end+1.)
        angle = np.interp(time, walk.t, walk.yx)
        rate = np.interp(time, walk.t, walk.yv)
        entry = command["start_rate_dps"]
        exit_rate = reached["zero_cross_abs_rate_dps"] if reached else 0.
        path = (0. if reached else angle[-1])-angle[0]
        mid = time[:-1]+.5
        current = walk.waveform(mid)
        # One mA for one ms supplies 0.001 mC.
        work = GAIN*MOTOR_WORK*np.sum(np.interp(mid,time,rate)*current)*1e-3
        loss = (K_RIGHT*(entry**2-exit_rate**2)+work)/path
        event = rescue[command["peak_ms"],command["time_ms"]]
        packet = packets[command["periodic_foot_packet"]]
        if int(packet["publish_us"])>=(start+1)*1000:
            raise ValueError("Foot packet was not available at the actual output edge")
        forecast_angle = event["detector_angle_after_deg"] + entry*(start-command["time_ms"])*.001
        episodes.append(dict(run=run, peak=command["peak_ms"], start=start, end=end,
                             zero=bool(reached), start_angle=float(angle[0]), stop_angle=float(angle[-1]),
                             forecast_angle=float(forecast_angle),
                             entry_dps=entry, end_dps=exit_rate,
                             foot_gap_deg=float(packet["right_observed_deg"])-float(packet["left_observed_deg"]),
                             initial_current_ma=command["start_i0_ma"], goal_ma=command["start_goal_ma"],
                             width=command["actual_elapsed_ms"], work_uj=float(work),
                             effective_loss_uj_per_deg=float(loss)))
    return walk, episodes


def input_mean(current, target):
    # One ms of a first-order measured rise or decay; signed tail is retained.
    tau = 31.652216 if target else 70.
    rise = -math.expm1(-1/tau)
    return target+(current-target)*tau*rise, current+(target-current)*rise


def programme(t, episode, extra_ms=None, width=0, replace_width=None, first_ms=None):
    first_width = episode["width"] if replace_width is None else replace_width
    first_start = episode["start"] if first_ms is None else first_ms
    first = first_start <= t < first_start+first_width
    second = extra_ms is not None and extra_ms <= t < extra_ms+width
    if second:
        return episode["recheck_goal_ma"]
    return episode["goal_ma"] if first else 0.


def forward(episode, resistance, extra=None, width=0, gain=GAIN, replace=None):
    """Prospective constant-loss forecast, stop at the first reversal or ZERO."""
    x, v = episode["forecast_angle"], episode["entry_dps"]
    i = episode["initial_current_ma"]
    for t in range(episode["start"],episode["start"]+500):
        avg,i = input_mean(i,programme(t,episode,extra,width,replace))
        a = RIGHT_ACCEL*gain*avg - resistance/(2*K_RIGHT)
        xn = x+v*.001+.5*a*1e-6
        vn = v+a*.001
        if xn >= 0 or vn <= 0:
            return dict(reach=bool(xn>=0),rate=float(max(0.,vn)) if xn>=0 else 0.,
                        closest=float(min(0.,xn)), elapsed=t+1-episode["start"])
        x,v = xn,vn
    return dict(reach=False,rate=0.,closest=float(min(0.,x)),elapsed=500)


def prospective(episodes):
    """Fit resistance only on the other walk. Entry foot angles are causal.

    Incremental slope is bounded to be nonnegative; do not infer a material
    coefficient from this combined shape, collision, and contact-loss fit.
    """
    predictions = {}
    for run in RUNS:
        other = [e for e in episodes if e["run"] != run]
        gap = np.array([e["foot_gap_deg"] for e in other])
        loss = np.array([e["effective_loss_uj_per_deg"] for e in other])
        slope = max(0.,float(np.sum((gap-gap.mean())*(loss-loss.mean()))/np.sum((gap-gap.mean())**2)))
        intercept = float(loss.mean()-slope*gap.mean())
        this = [e for e in episodes if e["run"] == run]
        rows = []
        for e in this:
            options = dict(mean=float(loss.mean()), foot=float(intercept+slope*e["foot_gap_deg"]))
            rows.append(dict(peak=e["peak"], actual=e["zero"],targets=e["end_dps"],
                             **{k:forward(e,v) for k,v in options.items()}))
        predictions[run] = dict(training_n=len(other), intercept=intercept,slope=slope,rows=rows)
    return predictions


def perturbed(walk,e,extra,width,gain,loss_change,replace=None, first_ms=None, entry_boost=0.,
              initial_ma=None):
    """Retrospective comparison, identical measured disturbance on the reference.

    Up to the old turning point only. Integrate a change FROM the recorded path,
    including incremental elasticity, damping, wheel current, and specified
    additional resistive work per degree. No assumption about later steps.
    """
    start = e["start"] if replace is not None or entry_boost else extra
    if first_ms is not None:
        start = min(start, first_ms)
    if start is None or start < e["peak"] or start >= e["end"]:
        raise ValueError("Pulse outside measured approach")
    if replace is None and extra is not None and extra < e["start"]+e["width"]:
        raise ValueError("Second pulse overlaps original pulse")
    now = np.arange(start,e["end"]+1)
    x = np.interp(now,walk.t,walk.yx)
    v = np.interp(now,walk.t,walk.yv)
    dv,dx = entry_boost,0.
    # Use actual command-edge history for the reference initial current.
    running = float(walk.waveform(np.array([start]))[0]) if initial_ma is None else initial_ma
    reference_i = running
    path = [float(x[0])]
    first_cross = None
    for j,t in enumerate(now[:-1]):
        new_i,running = input_mean(running,programme(t,e,extra,width,replace,first_ms))
        old_i,reference_i = input_mean(reference_i,programme(t,e))
        di = new_i-old_i
        floor = loss_change if t>=e["start"] else 0.
        da = -STIFFNESS*dx-DAMPING*dv+RIGHT_ACCEL*gain*di-floor/(2*K_RIGHT)
        dx += .001*dv+.5e-6*da
        dv += .001*da
        nxt = float(x[j+1]+dx)
        if nxt >= 0 and first_cross is None:
            f = np.clip(-path[-1]/(nxt-path[-1]),0.,1.) if nxt!=path[-1] else 1.
            first_cross = dict(t_ms=float(t+f),rate=float(v[j]+f*(v[j+1]-v[j])+dv-(1-f)*.001*da))
        path.append(nxt)
        if first_cross is not None:
            break
    return dict(cross=first_cross,best_deg=max(path),trace=path,t0=int(start))


def optical_friction(e, projected_mm):
    """Work sensitivity relative to the recorded surface, not a fit of mu.

    Contact state, normal load and projection of sliding work onto body roll
    are unobserved. Here p includes all three and the ratio between actual
    loaded sliding distance and the apparent endpoint displacement. The latter
    is a scale for scenarios, not an upper bound on the sliding path.
    """
    distance_deg = abs(e["stop_angle"]-e["start_angle"])
    rows = []
    for fraction in (0., .01, .10):
        for delta_mu in (-.20, 0., .20):
            work_uj = delta_mu*fraction*MASS_KG*9.80665*projected_mm*1000.
            rows.append(dict(fraction=fraction, delta_mu=delta_mu,
                             change_uj=work_uj, resistance_change=work_uj/distance_deg))
    return rows


def blind_recheck(walk, e, at, width):
    """Free rollout with the Nov 25 fit. Only state received by the decision is used."""
    idx=int(np.searchsorted(walk.t,at,side="right")-1)
    if not walk.good[idx] or not np.isfinite(walk.foot[idx]):
        return None
    # Use the last available causal 5 ms tick; replay from exactly that tick.
    start=int(walk.t[idx])
    x,v,gap=walk.x[idx],walk.v[idx],walk.foot[idx]
    current=float(walk.waveform(np.array([start]))[0])
    closest=float(x)
    for t in range(start,e["end"]):
        avg,current=input_mean(current,programme(t,e,at,width))
        a=129.97349841-STIFFNESS*x-DAMPING*v-57.25317976*gap+float(physical_gain(v))*GAIN*avg
        x+=.001*v+.5e-6*a
        v+=.001*a
        closest=max(closest,float(x))
        if x>=0 or v<=0:
            return dict(t0=start,elapsed=t+1-start,closest=closest,passed=bool(x>=0))
    return dict(t0=start,elapsed=e["end"]-start,closest=closest,passed=False)


def audit_recovery(walk,e,command,ground,body):
    # Scenarios are sensitivities, not estimated probabilities. Perturbation
    # acts from branch time, preserving the state that triggered the new input.
    extra,width=command["time_ms"],command["width_at_recorded_cap_ms"]
    e=dict(e,recheck_goal_ma=command["goal_current_ma"])
    measured_i = command["aligned_current_ma"] * math.exp(-command["current_age_us"]/70000.)
    reference=perturbed(walk,e,extra,0,GAIN,0)
    grid=[]
    final = ground["windows"][1]
    if abs(final["start_s"]-e["start"]/1000.)>.010:
        raise ValueError("Synchronized floor window does not match terminal approach")
    front_mm = (next(v["norm_cells"] for v in final["corner_threshold_results"] if v["threshold"]==25)
                *ground["scale_mm_per_major_square_and_rms_in_cells"][1][0])
    heel_mm = ground["rear_corner_windows"][1]["nominal_net_mm"]
    if heel_mm is None:
        model = body["hidden_right_inner_rear_model"]["clock_earlier_nominal_later"][1]
        projected_mm = model["motion_mm"]
        floor_source = "CAD reconstruction of occluded rear corner"
    else:
        projected_mm = heel_mm
        floor_source = "rear corner registered to visible marker"
    floor = optical_friction(e, projected_mm)
    for gain in (0.,GAIN/2,GAIN,2*GAIN,1.):
        for scenario in floor:
            loss = scenario["resistance_change"]
            old=perturbed(walk,e,extra,0,gain,loss)
            new=perturbed(walk,e,extra,width,gain,loss)
            grid.append(dict(gain=gain, **scenario,
                             old={k:old[k] for k in ("cross","best_deg")},
                             new={k:new[k] for k in ("cross","best_deg")}))
    full=max(0,80-e["width"])
    # This sweep is an offline bound on what earlier redistribution of the SAME
    # 80 ms half-cycle budget might buy. No later foot observation selects a
    # branch. Sorting by actual outcome would be retrospective policy selection.
    options=[]
    ticks = np.where((walk.t>e["peak"]) & (walk.t<e["start"]) & walk.good &
                     np.isfinite(walk.foot) & (walk.v>=GOAL_RATE) & (walk.x<0))[0]
    for k in ticks:
        when=int(walk.t[k])
        for first_width in (20,40,60,80):
            out=perturbed(walk,e,None,0,GAIN,0,replace=first_width,first_ms=when)
            options.append(dict(start_ms=when,width=first_width, angle=float(walk.x[k]),
                                speed=float(walk.v[k]),gap=float(walk.foot[k]),
                                cross=out["cross"],best_deg=out["best_deg"]))
    delayed={}
    for delay in (3,5,10):
        out=perturbed(walk,e,extra+delay,width,GAIN,0)
        delayed[delay]={k:out[k] for k in ("cross","best_deg")}
    boosts=[]
    for delta in np.arange(0.,40.1,.5):
        response=perturbed(walk,e,extra,width,GAIN,0,entry_boost=delta)
        if response["cross"] and response["cross"]["rate"]>=GOAL_RATE:
            boosts.append(dict(extra_entry_dps=delta,extra_entry_uj=K_RIGHT*((e["entry_dps"]+delta)**2-e["entry_dps"]**2),
                               crossing=response["cross"]))
            break
    return dict(t_ms=extra,width=width,measured=reference,projected_endpoint_mm=projected_mm,
                floor_distance_source=floor_source, visible_front_endpoint_mm=front_mm,
                current_at_decision_ma=measured_i,
                observed_current_start=perturbed(walk,e,extra,width,GAIN,0,initial_ma=measured_i),
                blind_original=blind_recheck(walk,e,extra,0),blind_new=blind_recheck(walk,e,extra,width),
                selected=perturbed(walk,e,extra,width,GAIN,0),
                all_remaining=perturbed(walk,e,extra,full,GAIN,0),
                uninterrupted80=perturbed(walk,e,None,0,GAIN,0,replace=80),
                dispatch_delay_ms=delayed, earlier_first_pulse=options,
                entry_boost_with_fixed_recheck=boosts,grid=grid)


def cycle_heading(local):
    """An outcome association. Left/right are measured passive leg excursions."""
    by_run = {}
    for run in RUNS:
        rows = table(local / str(run) / "decoded/gait_turn.csv")
        cycles = [(float(r["right_swing_deg"])-float(r["left_swing_deg"]),float(r["yaw_delta_deg"]))
                  for r in rows if r["right_swing_deg"] and r["yaw_delta_deg"]]
        by_run[run] = np.asarray(cycles).T
    result = {}
    for run in RUNS:
        gap, yaw = by_run[run]
        train_gap, train_yaw = by_run[next(r for r in RUNS if r!=run)]
        slope = float(train_gap@train_yaw/(train_gap@train_gap))
        result[run] = dict(cycles=len(gap),swing_gap=gap.tolist(),yaw_delta=yaw.tolist(),
                           correlation=float(np.corrcoef(gap,yaw)[0,1]),
                           other_run_slope=slope,other_run_mae_deg=float(np.mean(abs(yaw-slope*gap))),
                           observed_total=float(yaw.sum()),predicted_total=float(slope*gap.sum()),
                           if_swing_gap_limited_to_1deg=float(slope*np.clip(gap,-1,1).sum()))
    return result


def plot(results, walks, path):
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(10,6.8),layout="constrained")
    for col,run in enumerate(RUNS):
        a=results["alternatives"][run]
        e=next(e for e in results["episodes"] if e["run"]==run and not e["zero"])
        w=walks[run]
        ax=axes[0,col]
        t=np.arange(e["start"],e["end"]+1)
        ax.plot(t/1000,np.interp(t,w.t,w.yx),color="black",label="Measured")
        for key,label in (("selected","Extra pulse at recheck"),("uninterrupted80","80 ms at first pulse")):
            s=a[key]
            ax.plot((s["t0"]+np.arange(len(s["trace"])))/1000,s["trace"],label=label,ls="--")
        ax.axhline(0,linewidth=.8,color=".45")
        ax.axvspan(a["t_ms"]/1000,(a["t_ms"]+a["width"])/1000,color="#83b2a5",alpha=.2)
        ax.set(xlabel="Time since measurement start (s)",ylabel="Body roll (deg)",title=f"Trial {col+1}  |  last rightward approach")
        ax.legend(fontsize=8)
        h=results["heading"][run]
        ax=axes[1,col]
        ax.scatter(h["swing_gap"],h["yaw_delta"],c=np.arange(h["cycles"]),cmap="viridis",s=35)
        gap=np.array([min(h["swing_gap"]),max(h["swing_gap"])])
        ax.plot(gap,h["other_run_slope"]*gap,color=".4",ls="--",label="Slope fitted on other trial")
        ax.set(xlabel="Right minus left leg excursion per cycle (deg)",
               ylabel="IMU heading change per cycle (deg)",title="Passive foot asymmetry and turning")
        ax.legend(fontsize=8)
    fig.savefig(path,dpi=170)
    plt.close(fig)


def audit_moving_return(folder, command, fit_start, gains, delay_ms=3):
    """Retrospective pulse perturbation through its own first crossing or reversal.

    Identify local restoring acceleration and damping on a later, unpowered
    interval. These are plant parameters for sensitivity, never controller inputs.
    Preserve the measured disturbance and change only the proposed pulse.
    """
    from transfer_rollout import gyro_samples, measurement_epoch

    meta = json.loads((folder / "metadata.json").read_bytes())
    if json.loads((folder / "header.json").read_bytes())["run_start_us"] != command["run"]:
        raise ValueError("Decoded run does not match the replay command")
    ti, vi, xi = map(np.asarray, gyro_samples(meta, table(folder / "timeseries.csv"), measurement_epoch(meta)))
    start = int(command["at"]) + delay_ms
    if start < ti[0] or fit_start + 1650 > ti[-1]:
        raise ValueError("Requested motion interval falls outside the IMU record")
    if any(r.get("executed") and start <= r["output_start_ms"] < fit_start + 1650
           for r in meta["walking_energy"]["records"]) or any(
            int(r["start_ms"]) in range(start, fit_start + 1650)
            for r in table(folder / "walking_restart.csv") if r["queued"].lower() in ("true", "1")):
        raise ValueError("Baseline includes another commanded pulse")
    clock = np.arange(start, fit_start + 1651)
    x, v = np.interp(clock, ti, xi), np.interp(clock, ti, vi)
    heldout = fit_start - start + 850
    indices = np.arange(fit_start - start + 10, heldout - 9, 10)
    design = np.column_stack((np.ones(len(indices)), -(x[indices+10]+x[indices-10])/2,
                              -(v[indices+10]+v[indices-10])/2))
    intercept, k, d = np.linalg.lstsq(design, (v[indices+10]-v[indices-10])/.020, rcond=None)[0]
    if not (k > 0 and d > 0):
        raise ValueError("Local fit did not identify a damped restoring response")
    predicted, rate = x[heldout], v[heldout]
    errors = []
    for j in range(heldout, heldout + 800):
        errors.append(predicted-x[j])
        acceleration = intercept-k*predicted-d*rate
        predicted += .001*rate+.5e-6*acceleration
        rate += .001*acceleration
    result = dict(neutral_deg=float(intercept/k), stiffness_per_s2=float(k), damping_per_s=float(d),
                  heldout_rms_deg=float(np.sqrt(np.mean(np.square(errors)))), start_ms=start,
                  width_ms=command["width"], measured_deg=x[:501].tolist(), scenarios=[])
    for gain in gains:
        dx = dv = 0.
        ref_i = changed_i = command["i0"]
        angle, speed, trace = x[0], v[0], [float(x[0])]
        if angle >= 0 or speed <= 0:
            raise ValueError("This comparison requires a positive-going return from negative tilt")
        crossing = None
        ended = "window"
        for j in range(min(len(x)-1, 500)):
            ref_mean, ref_i = input_mean(ref_i, 0.)
            drive = command["goal"] if j < command["width"] else 0.
            changed_mean, changed_i = input_mean(changed_i, drive)
            acceleration = -k*dx-d*dv+gain*(changed_mean-ref_mean)
            dx += .001*dv+.5e-6*acceleration
            dv += .001*acceleration
            next_angle, next_speed = x[j+1]+dx, v[j+1]+dv
            trace.append(float(next_angle))
            if angle < 0 <= next_angle:
                f = -angle/(next_angle-angle)
                crossing = dict(time_ms=float(clock[j]+f), rate_dps=float(speed+f*(next_speed-speed)))
                ended = "mechanical_zero"
                break
            if next_speed <= 0:
                ended = "reversal"
                break
            angle, speed = next_angle, next_speed
        result["scenarios"].append(dict(gain=float(gain), start_ms=start, end=ended, crossing=crossing,
                                        best_deg=max(trace), trace_deg=trace))
    return result


def plot_moving_return(results, path):
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1,2,figsize=(10,4.2),constrained_layout=True)
    for ax,(run,data) in zip(axes,sorted(results.items())):
        base = data["start_ms"] / 1000
        ax.plot(base+np.arange(len(data["measured_deg"]))/1000, data["measured_deg"],
                color="#333333",label="Recorded, original input")
        for scenario,color in zip(data["scenarios"],["#006a71","#b16900","#855d91"]):
            trace = scenario["trace_deg"]
            ax.plot(base+np.arange(len(trace))/1000,trace,"--",color=color,
                    label=f'Model, gain {scenario["gain"]:.2f}')
        ax.axhline(0,color="#535353",lw=.8)
        ax.axvspan(base,base+data["width_ms"]/1000,color="#789f92",alpha=.2,label="Proposed pulse")
        ax.set(title=f'Run {run}',xlabel="Measurement time (s)",ylabel="Body roll (degrees)")
        ax.grid(alpha=.2)
        ax.legend(fontsize=8)
    fig.savefig(path,dpi=160)
    plt.close(fig)


def stride_pair_response(ticks, angle, recorded, proposed, current, transfer, end, peaks, carry):
    """Integrate a deviation from the recorded motion; current survives the support change."""
    observed_current = proposed_current = current
    delta_angle = delta_rate = 0.
    changed = np.empty_like(angle)
    negative_accel = float(physical_gain(-1))
    for i, t in enumerate(ticks):
        if t == transfer:
            delta_angle *= carry
            delta_rate *= carry
        changed[i] = angle[i] + delta_angle
        old_mean, observed_current = input_mean(observed_current, recorded[i])
        new_mean, proposed_current = input_mean(proposed_current, proposed[i])
        accel_per_ma = negative_accel if t < transfer else RIGHT_ACCEL
        accel = GAIN * accel_per_ma * (new_mean - old_mean) - STIFFNESS * delta_angle - DAMPING * delta_rate
        delta_angle += .001 * delta_rate + .5e-6 * accel
        delta_rate += .001 * accel

    right = ticks < transfer
    left = (ticks >= transfer) & (ticks <= end)
    entry = np.flatnonzero((changed[1:] >= 0) & (changed[:-1] < 0) &
                           (ticks[1:] > peaks[0]) & (ticks[1:] < peaks[1]))
    exit_ = np.flatnonzero((changed[1:] <= 0) & (changed[:-1] > 0) & (ticks[1:] > peaks[1]))
    # A missing crossing gets an explicitly flagged, bounded dwell estimate.
    start_left = ticks[entry[0] + 1] if len(entry) else transfer
    end_left = ticks[exit_[0] + 1] if len(exit_) else end
    predicted_left = (ticks >= start_left) & (ticks <= end_left)
    return dict(carry_fraction=carry,
                right_peak_deg=float(-np.min(changed[right])), left_peak_deg=float(np.max(changed[left])),
                left_dwell_ms=int(np.count_nonzero(changed[predicted_left] >= 3.9)),
                observed_right_peak_deg=float(-np.min(angle[right])), observed_left_peak_deg=float(np.max(angle[left])),
                observed_left_dwell_ms=int(np.count_nonzero(angle[left] >= 3.9)),
                both_crossings=bool(len(entry) and len(exit_)))


def available_rightward_samples(rows, epoch):
    """First control row carrying each fresh roll/rate observation; ms from measurement start."""
    samples = []
    previous = -1
    for row in rows:
        if not row.get('body_rate_sample_time_us') or not row.get('t_test_ms'):
            continue
        source = ((int(row['body_rate_sample_time_us']) - epoch) & 0xffffffff) / 1000
        # Integer control timestamps round down. By the following millisecond the
        # row is known to be available, without interpolating from a later IMU sample.
        ready = int(row['t_test_ms']) + 1
        if source <= previous or not 0 <= ready - source <= 10:
            continue
        previous = source
        if (row.get('pulse_active') != '0' or row.get('motor_cmd_mA') != '0' or
                row.get('roller_applied_current_mA') != '0' or
                not row.get('pitch_mekf_detector_relative_deg') or not row.get('physical_roll_rate_dps')):
            continue
        angle = float(row['pitch_mekf_detector_relative_deg'])
        rate = float(row['physical_roll_rate_dps'])
        if angle < 0 and rate > 0:
            samples.append((ready, source, -1000 * angle / rate))
    return samples


def earlier_stride_pulse(samples, earliest, zero, command, width, others, threshold_ms):
    """Try one trigger per outward positive pulse, using recorded ZERO width for sensitivity only."""
    fallback = dict(status='no_eligible_sample', recorded_start_ms=command['output_start_ms'])
    if not earliest or width <= 0:
        return dict(fallback, status='no_peak_receipt_or_no_pulse')
    # A fixed 3 ms dispatch delay is assumed, independent of this pulse's recorded latency.
    for ready, source, time_to_zero in samples:
        if ready >= zero:
            break
        if source < earliest or time_to_zero > threshold_ms or any(on <= ready < off for on, off in others):
            continue
        new_start = ready + 3
        if new_start >= zero:
            break
        audit = dict(fallback, source_ms=source, available_ms=ready, source_time_to_zero_ms=time_to_zero,
                     proposed_start_ms=new_start, width_ms=width)
        # A later intervening command cannot be known at the trigger. Exclude that
        # counterfactual rather than cancelling it or choosing a better tick in hindsight.
        if any(on < new_start + width and off > ready for on, off in others):
            return dict(audit, status='other_pulse_overlap')
        return dict(audit, status='advanced')
    return fallback


def stride_response_pairs(folder, selections, window, advance_ms=None):
    """Pair a completed right swing with the subsequent left swing in the requested time window."""
    run = selections['run']
    if json.loads((folder / 'header.json').read_bytes())['run_start_us'] != run:
        raise ValueError(f'Command replay does not match decoded run in {folder}')
    meta = json.loads((folder / 'metadata.json').read_bytes())
    audit = meta['walking_energy']
    if (audit['truncated'] or audit['total'] != len(audit['records']) or
            meta.get('metadata_event_detail_truncated') or meta.get('energy_control_autonomous_event_overflow')):
        raise ValueError(f'Incomplete motion events in {folder}')
    commands = [r for r in audit['records'] if r['executed']]
    mains = {r['peak_ms']: r for r in commands if not any(r[k] for k in ('rescue', 'optional', 'return_event'))}
    main_at = {r['time_ms']: r for r in mains.values()}
    width_change = {}
    for row in selections['events']:
        ms = row['ms']
        command = main_at.get(ms)
        if (ms in width_change or command is None or command['side'] != row['side'] or
                row['archived_ms'] != command['guarded_ms'] or not 0 <= row['selected_ms'] <= 80):
            raise ValueError(f'Inconsistent ordinary command at {ms} ms in run {run}')
        # Preserve the recorded difference between requested and actually delivered time.
        width_change[ms] = row['selected_ms'] - row['archived_ms']
    rows = [r for r in table(folder / 'timeseries.csv') if r['state_id'] == '3']
    epoch = measurement_epoch(meta)
    imu_ms, _, angles = gyro_samples(meta, rows, epoch)
    if not imu_ms or not np.all(np.isfinite(np.asarray(angles, dtype=float))):
        raise ValueError(f'No complete timestamped roll in {folder}')
    currents = {}
    for row in rows:
        if row['roller_current_valid'] == '1':
            elapsed_us = (int(row['roller_current_sample_time_us']) - epoch) & 0xffffffff
            if elapsed_us <= imu_ms[-1] * 1000 + 10000:
                currents[elapsed_us * .001] = float(row['roller_actual_current_mA'])
    if not currents:
        raise ValueError(f'No timestamped wheel current in {folder}')
    current_ms, current_ma = zip(*sorted(currents.items()))
    zero = [z for z in meta['energy_control_autonomous_zero_cross_events'] if z['event_kind'] == 'energy_control_zero_cross']
    restart = meta['walking_restart']
    restarts = [r[restart['columns'].index('start_ms')] for r in restart['rows']]
    if advance_ms is not None:
        observations = available_rightward_samples(rows, epoch)
        peak_receipts = {p['peak_time_ms']: p.get('peak_telemetry_capture_time_ms')
                         for p in meta['energy_control_autonomous_peak_events']}
    pairs = []
    for previous, transfer, following in zip(zero, zero[1:], zero[2:]):
        t0, t1, t2 = [z['zero_cross_time_ms'] for z in (previous, transfer, following)]
        if (not window[0] <= t1 < t2 <= window[1] or
                [z['physical_next_peak_side'] for z in (previous, transfer, following)] != [-1, 1, -1] or
                not (150 <= t1 - t0 <= 750 and 150 <= t2 - t1 <= 750) or any(t0 < t < t2 for t in restarts)):
            continue
        r = mains.get(previous['previous_peak_time_ms'])
        l = mains.get(transfer['previous_peak_time_ms'])
        if not r or not l or r['side'] != -1 or l['side'] != 1:
            continue
        start = r['output_start_ms']
        # Keep 100 ms after the recorded return to test whether the model still crosses.
        ticks = np.arange(start, t2 + 101)
        if imu_ms[0] > t0 or imu_ms[-1] < ticks[-1] or not current_ms[0] <= start <= current_ms[-1]:
            continue
        ref = np.zeros(len(ticks))
        new = np.zeros(len(ticks))
        new_start = l['output_start_ms']
        if advance_ms is not None:
            others = [(cmd['output_start_ms'], cmd['output_start_ms'] + cmd['actual_elapsed_ms'] +
                       (width_change.get(cmd['time_ms'], 0) if cmd is r else 0))
                      for cmd in commands if cmd is not l]
            width = max(0, l['actual_elapsed_ms'] + width_change.get(l['time_ms'], 0))
            timing = earlier_stride_pulse(observations, peak_receipts.get(l['peak_ms']), t1, l,
                                          width, others, advance_ms)
            if timing['status'] == 'advanced':
                new_start = timing['proposed_start_ms']
        for cmd in commands:
            on = cmd['output_start_ms']
            if cmd['output_end_ms'] <= start or on > ticks[-1]:
                continue
            width = cmd['actual_elapsed_ms']
            delta = width_change.get(cmd['time_ms'], 0) if cmd is r or cmd is l else 0
            goal = cmd['side'] * abs(cmd['start_goal_ma'])
            ref[(ticks >= on) & (ticks < on + width)] = goal
            changed_on = new_start if cmd is l else on
            new[(ticks >= changed_on) & (ticks < changed_on + max(0, width + delta))] = goal
        angle = np.interp(ticks, imu_ms, angles)
        right_ticks, left_ticks = np.arange(t0, t1 + 1), np.arange(t1, t2 + 1)
        right_peak = right_ticks[np.argmin(np.interp(right_ticks, imu_ms, angles))]
        left_peak = left_ticks[np.argmax(np.interp(left_ticks, imu_ms, angles))]
        initial_current = np.interp(start, current_ms, current_ma)
        scores = [stride_pair_response(ticks, angle, ref, new, initial_current, t1, t2, (right_peak, left_peak), carry)
                  for carry in (0., .5, 1.)]
        pairs.append(dict(run=run, right_zero_ms=t0, left_zero_ms=t1, return_zero_ms=t2, response=scores))
        if advance_ms is not None:
            pairs[-1]['timing'] = timing
    return pairs


def stride_response(local, replay, window, advance_ms=None):
    pairs = []
    runs = set()
    for selection in json.loads(replay.read_bytes()).values():
        run = selection['run']
        if run in runs:
            raise ValueError(f'Duplicate replay for run {run}')
        runs.add(run)
        pairs.extend(stride_response_pairs(local / str(run) / 'decoded', selection, window, advance_ms))
    summary = []
    for i, carry in enumerate((0., .5, 1.)):
        rows = [p['response'][i] for p in pairs]
        if rows:
            mean = {k: float(np.mean([r[k] for r in rows])) for k in
                    ('left_peak_deg', 'right_peak_deg', 'observed_left_peak_deg', 'observed_right_peak_deg')}
            summary.append(dict(carry_fraction=carry, pairs=len(rows), **mean,
                                left_dwell_ms=sum(r['left_dwell_ms'] for r in rows),
                                observed_left_dwell_ms=sum(r['observed_left_dwell_ms'] for r in rows),
                                both_crossings=sum(r['both_crossings'] for r in rows)))
    result = dict(window_ms=window, dwell_threshold_deg=3.9, summary=summary, pairs=pairs,
                scope='Matched right-left roll perturbations around measured paths. Other pulses and event times stay fixed. '
                      'The window contains the left swing; its preceding right swing can start earlier. '
                      'Carry fractions scale mechanical perturbations at transfer. Dwell is a proxy for possible foot release.')
    if advance_ms is not None:
        result['timing_sensitivity'] = dict(
            threshold_ms=advance_ms, dispatch_delay_ms=3,
            advanced=sum(p['timing']['status'] == 'advanced' for p in pairs),
            scope='Relocates one right-tilt command. The width and motor goal are known only at recorded ZERO. '
                  'This is an offline timing comparison; unavailable or conflicting triggers retain the baseline.')
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--local",type=Path,default=Path("analysis/local"))
    parser.add_argument("--rechecks",type=Path,help="JSON lines from replay_walk7.py --bilateral --after-first")
    parser.add_argument("--ground",type=Path,help="ground-summary.json from measure_ground_contact.py")
    parser.add_argument("--body",type=Path,help="body-summary.json from recover_floor_body_pose.py")
    parser.add_argument("--plot",type=Path)
    parser.add_argument("--stride-response",type=Path,metavar="COMMANDS_JSON",
                        help="Compare roll peaks and dwell against placement_replay.py --stride-work commands")
    parser.add_argument("--window-ms",type=int,nargs=2,metavar=("START","END"),
                        help="Left swing window for --stride-response (default 6000 14000)")
    parser.add_argument("--stride-advance-ms", type=int, metavar="MS",
                        help="Offline only: move the right-tilt pulse to a pre-ZERO roll/rate trigger; hold its ZERO width")
    parser.add_argument("--reentry-audit",type=Path,nargs="?",const=Path("-"),
                        help="Compare November 29 moving returns; optionally read an alternative command audit")
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    if args.window_ms and not args.stride_response:
        parser.error("--window-ms requires --stride-response")
    if args.stride_advance_ms is not None and (not args.stride_response or args.stride_advance_ms <= 0):
        parser.error("--stride-advance-ms requires --stride-response and a positive threshold")
    if args.stride_response:
        if any((args.reentry_audit, args.rechecks, args.ground, args.body, args.plot)):
            parser.error("--stride-response only accepts --local, --window-ms, --stride-advance-ms and --output")
        window = args.window_ms or [6000, 14000]
        if not 0 <= window[0] < window[1]:
            parser.error("--window-ms requires 0 <= START < END")
        result = stride_response(args.local, args.stride_response, window, args.stride_advance_ms)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n', encoding='utf8')
        return
    if args.reentry_audit:
        # Fit windows start after the observed foot has settled in each trial.
        windows = {58540203:14412, 168252285:12200}
        # On the recorded states, these are the accepted controller replay widths,
        # currents and estimated motor goals. Width is ms and current is mA.
        entries = ([
            dict(run=58540203, at=14257, width=62, i0=7., goal=352.7842089),
            dict(run=168252285, at=11667, width=41, i0=5., goal=351.4119515),
        ] if args.reentry_audit == Path("-") else json.loads(args.reentry_audit.read_bytes()))
        gains = [RIGHT_ACCEL*GAIN, 1.668, 1.794]  # walking fit and range of three independent restarts
        results = {r["run"]:audit_moving_return(args.local/str(r["run"])/"decoded",r,windows[r["run"]],gains)
                   for r in entries if r["run"] in windows}
        if set(results) != set(windows):
            parser.error("Missing guarded moving-return command for a November 29 trial")
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(results,indent=2,allow_nan=False),encoding="utf8")
        if args.plot:
            plot_moving_return(results,args.plot)
        return
    walks={}
    episodes=[]
    for run in RUNS:
        w, e=measured_approaches(args.local,run)
        walks[run]=w
        episodes.extend(e)
    results=dict(episodes=episodes,forward=prospective(episodes),heading=cycle_heading(args.local),alternatives={})
    if args.rechecks:
        if not args.ground or not args.body:
            parser.error("--rechecks requires the floor and body reconstructions (--ground, --body)")
        ground=json.loads(args.ground.read_bytes())
        body=json.loads(args.body.read_bytes())
        for line in args.rechecks.read_text(encoding="utf-8-sig").splitlines():
            if not line.strip():
                continue
            replay=json.loads(line)
            run=replay["run_start_us"]
            if run not in RUNS or replay["stage"]!="first":
                raise ValueError("Unexpected run or recheck stage")
            for row in replay["cases"]:
                command=row["recheck"]
                if not command or not command["admitted"] or row["recorded_next_zero_ms"] is not None:
                    continue
                e=next(e for e in episodes if (e["run"],e["peak"])==(run,row["peak_ms"]))
                if e["zero"] or not command["wheel_cap_matched"]:
                    raise ValueError("Cannot reconstruct guarded pulse")
                results["alternatives"][run]=audit_recovery(walks[run],e,command,ground[str(run)],body[str(run)])
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(results,indent=2,allow_nan=False),encoding="utf8")
    if args.plot:
        if set(results["alternatives"])!=set(RUNS):
            parser.error("Plot requires the two terminal rechecks")
        plot(results, walks, args.plot)


if __name__=="__main__":
    main()
