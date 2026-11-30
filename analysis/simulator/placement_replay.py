"""Replay one left placement decision at a time on decoded walking RWLOGs.

    python analysis/simulator/placement_replay.py analysis/local/67404713/decoded --left-arrival --output result.json

Compile the firmware work, inverse and wheel guard with a C++17 compiler. All
decisions start from the recorded body command, earlier camera forecast and
wheel history. A change extends the projected left elapsed time by its width
difference. The next right main is checked against the resulting time budget.
A local right peak estimate holds the observed disturbance fixed. Later
commands, contact, travel and heading are not simulated. The right pulse clip is
the maximum permitted by the changed budget while holding all other requests
fixed. Actual wheel and body feedback could require a shorter pulse.

With --left-arrival, the dwell estimate holds the observed roll waveform
and timing fixed and rescales its amplitude by the modeled peak change.
"""
import argparse
import csv
import json
import math
import subprocess
import tempfile
from bisect import bisect_left, bisect_right
from collections import defaultdict
from pathlib import Path

import numpy as np

from arrival_calibration import angle, potential
from foot_placement import aligned_start, events as placement_events
from foot_release_phase import CAMERA_FLAGS, RELEASE_DEG, events as release_events, read_samples
from foot_work_balance import PEAK_GAIN


# Keep plant work and width selection in the same C++ implementation as the device.
CPP = r"""
#define WALKING_TURN_OBSERVER 1
#define WALKING_EVENT_ENERGY 1
#define SUPPORT_TRANSFER_CARRY2 1
#define SUPPORT_TRANSFER_V39 1
#define WALKING_RETURN_HISTORY 1
#include "walking/wheel_input.h"
#include <iostream>
#include <iomanip>
using namespace walking_return_energy;

int main() {
  lateral_energy::Geometry geometry;
  lateral_energy::CurrentTable current;
  wheel_cycle_guard::Controller wheel;
  std::cout << std::setprecision(10);
  char op;
  while (std::cin >> op) {
    int side, ms, width, matched;
    float rpm, amp;
    if (op=='P') {
      std::cin>>side>>ms>>amp>>matched; wheel.peak(side,amp,ms,matched); continue;
    }
    if (op=='U') {
      std::cin>>side>>ms>>rpm>>width; wheel.limit(side,rpm,true,ms,width); continue;
    }
    Input in;
    float tau;
    if (op=='W') {
      std::cin>>side>>width>>in.rate_dps>>in.initial_current_ma>>in.goal_current_ma>>tau>>in.pulse_residual_j;
      current.prepare(tau);
      const auto c=lateral_energy::workCoefficients(side,true);
      const float q=lateral_energy::charge(current,width,in.initial_current_ma,in.goal_current_ma);
      const float raw=lateral_energy::work(c,in.rate_dps*lateral_energy::kRadPerDeg,q);
      std::cout<<walking_energy_policy::correctedPulseWork(raw,in.pulse_residual_j)*1e6f<<' '
               <<lateral_energy::chargeSupported(c,q,true)<<'\n';
      continue;
    }
    int base,observed,remaining,timing,surplus,assisted,zero,opposite_peak;
    gait_turn_energy::FootAtReturnZero::Sample previous_right;
    float foot_forecast,prior_boost,old_request,available,target,previous_work;
    std::cin>>ms>>base>>observed>>remaining>>timing>>surplus>>assisted>>rpm
            >>in.rate_dps>>in.body_angle_deg>>in.target_deg>>in.previous_peak_deg>>in.same_side_peak_deg
            >>in.initial_current_ma>>in.goal_current_ma>>tau>>in.pulse_residual_j
            >>foot_forecast>>old_request>>prior_boost>>available>>target>>previous_work
            >>zero>>opposite_peak>>previous_right.command_ms>>previous_right.width_ms
            >>previous_right.work_j>>previous_right.end_ms;
    previous_right.ms=zero;
    previous_right.peak_ms=opposite_peak;
    in.side=1; in.event_energy=true; in.cap_ms=std::max(base,std::min(remaining,timing));
    current.prepare(tau);
    auto nominal=decide(geometry,current,in);
    nominal.available_j=available;
    const auto workAt=[&](int w){return walking_energy_policy_v15::detail::atWidth(nominal,current,in,w);};
    const auto baseline=workAt(base);
    const float w0=baseline.predicted_work_j;
    const float request=gait_turn_energy::leftPlacementWork(foot_forecast,w0,target-available-w0);
    const float peak=gait_turn_energy::leftPeakArrival(geometry,in.same_side_peak_deg,previous_work,w0);
    const bool matched_peak=std::isfinite(peak);
    const float peak_request=matched_peak?gait_turn_energy::leftPlacementWork(foot_forecast,w0,
        (target-peak)/gait_turn_energy::kLeftPeakGain,1.f/gait_turn_energy::kLeftReturnDegPerJ):request;
    const auto command=[&](float delta,bool placement,bool anchored=false) {
      if (!(delta>0 && baseline.valid && baseline.work_rate_supported && baseline.q_mas>0))return base;
      auto adjusted=in;
      const int credit=assisted && baseline.charge_supported?(placement?surplus:std::min(20,surplus)):0;
      int delivery_cap=in.cap_ms;
      if (placement || assisted)
        delivery_cap=half_cycle_energy_budget::supportedMainWidth(base,baseline.q_mas,
            in.initial_current_ma,in.goal_current_ma,std::min(timing,remaining+credit));
      adjusted.cap_ms=anchored?timing:delivery_cap;
      adjusted.foot_pulse_work_j=w0+delta;
      const auto trial=decide(geometry,current,adjusted);
      auto guard=wheel;
      const int wheel_width=guard.limit(1,rpm,true,ms,trial.width_ms);
      int guarded=anchored?std::min(wheel_width,delivery_cap):wheel_width;
      auto result=evaluateWidth(geometry,current,adjusted,guarded);
      if (anchored && result.valid && guarded>std::max(base,remaining) &&
          peak+gait_turn_energy::kLeftPeakGain*(result.predicted_work_j-w0)<
              lateral_energy::potential(geometry,gait_turn_energy::kLeftSwingReferenceDeg)) {
        const int safe=gait_turn_energy::rightSurplusCredit(geometry,previous_right,zero,opposite_peak,
                                                          in.previous_peak_deg,credit);
        const int limit=std::max(base,remaining+safe);
        if (guarded>limit) {
          guarded=limit;
          result=evaluateWidth(geometry,current,adjusted,guarded);
        }
      }
      const float change=result.predicted_work_j-w0;
      if (!trial.valid || trial.coast || !guarded || !result.valid || !result.charge_supported ||
          !(change>0 && std::fabs(delta-change)<delta)) return base;
      const float arrival=anchored?peak+gait_turn_energy::kLeftPeakGain*change:available+result.predicted_work_j;
      if (placement && (result.predicted_work_j>gait_turn_energy::kLeftPlacementMaxJ ||
          arrival>target+walking_energy_policy_v15::kEnergyRoundoffJ))return base;
      if (anchored && foot_forecast+gait_turn_energy::kLeftReturnDegPerJ*change>
          gait_turn_energy::returnFootTarget(1)+.2f)return base;
      return guarded;
    };
    const int old=prior_boost>0?base:command(old_request,false);
    const int phase1=command(request,true);
    const int phase2=matched_peak?command(peak_request,true,true):phase1;
    std::cout<<ms<<' '<<old<<' '<<phase1<<' '<<phase2<<' '<<w0*1e6f<<' '<<workAt(observed).predicted_work_j*1e6f
             <<' '<<workAt(phase1).predicted_work_j*1e6f<<' '<<workAt(phase2).predicted_work_j*1e6f
             <<' '<<request*1e6f<<' '<<peak_request*1e6f<<' '<<peak*1e6f<<'\n';
  }
}
"""


def line(op, values):
    return op + ' ' + ' '.join(str(v) for v in values)


def evaluate(exe, messages):
    return subprocess.run([exe], input='\n'.join(messages)+'\n', capture_output=True,
                          text=True, check=True).stdout.splitlines()


def ordinary(row):
    return not any(row[k] for k in ('return_event', 'optional', 'rescue'))


def finished_before_peak(row,command_ms,peak_ms):
    start,end,width=row.get('output_start_ms'),row.get('output_end_ms'),row['guarded_ms']
    return (row['executed'] and row['completion_work_valid'] and row['planned_duration_completed'] and width>0 and
            start is not None and end is not None and command_ms<=start and end-start>=width and end<peak_ms)


def peak_forecasts(folder):
    """Score the firmware and previous-peak estimates on the same observed commands."""
    meta=json.loads((folder/'metadata.json').read_bytes())
    block=meta['walking_energy']
    if (block['truncated'] or len(block['records'])!=block['total'] or
            meta.get('metadata_event_detail_truncated') or meta.get('energy_control_autonomous_event_overflow')):
        raise ValueError(f'Incomplete event history in {folder}')
    records=block['records']
    peaks=meta['energy_control_autonomous_peak_events']
    zeros={z['previous_peak_time_ms']:z['zero_cross_time_ms'] for z in meta['energy_control_autonomous_zero_cross_events']
           if z['event_kind']=='energy_control_zero_cross'}
    restart=meta['walking_restart']
    restart_times=[r[restart['columns'].index('start_ms')] for r in restart['rows']]
    history={}
    rows=[]
    for pulse in records:
        t,side=pulse['time_ms'],pulse['side']
        if not (ordinary(pulse) and pulse['executed'] and pulse['completion_work_valid'] and
                pulse['peak_ms'] in zeros and abs(zeros[pulse['peak_ms']]-t)<=8):
            continue
        peak=next((p for p in peaks if p['peak_time_ms']>t),None)
        if not peak or peak['physical_peak_side']!=side or peak['peak_time_ms']-t>520:
            continue
        end=peak['peak_time_ms']
        if (not finished_before_peak(pulse,zeros[pulse['peak_ms']],end) or any(t<r<=end for r in restart_times) or
                any(p['executed'] and t<p['time_ms']<end for p in records)):
            continue
        pwork=pulse['output_work_pred_j']
        measured=peak['peak_amplitude_deg']
        row=dict(time_ms=t,side=side,measured_deg=measured,firmware_deg=angle(pulse['predicted_arrival_j']))
        prior=history.get(side)
        if prior:
            prior_t,prior_end,prior_peak,prior_work=prior
            if prior_end<t<=prior_t+1500 and not any(prior_t<r<=t for r in restart_times):
                next_energy=potential(prior_peak)+PEAK_GAIN[side]*(pwork-prior_work)
                row.update(previous_deg=prior_peak,predicted_from_work_change_deg=angle(next_energy))
        if 6000<=t<14000:
            rows.append(row)
        history[side]=(t,end,measured,pwork)
    return rows


def completed_time(actions):
    return sum(a['actual_elapsed_ms'] for a in actions if a['executed'])


def confirmed_short(cycle, time_ms, reference):
    if not cycle or not 0 <= time_ms-cycle['end_ms'] <= cycle['end_ms']-cycle['start_ms']:
        return False
    if not (cycle['reason']=='confirmed' and cycle['turn_sign']==1 and cycle['weak_side']==-1):
        return False
    return (cycle['right_deg']-cycle['left_deg']-reference >= 2 and
            cycle['right_swing_deg']-cycle['left_swing_deg'] >= 1.5)


def measured_left(frames, times, t):
    index=bisect_left(times,t)
    if not 0<index<len(times): return None
    a,b=frames[index-1:index+1]
    lo,hi=times[index-1:index+1]
    if not 0<hi-lo<=75 or not all(a[key] and b[key] for key in CAMERA_FLAGS):
        return None
    return a['left_deg']+(b['left_deg']-a['left_deg'])*(t-lo)/(hi-lo)


def add_left_dwell(folder, metadata, decisions, zeros, mains, restart_times):
    """Local sensitivity of time above the release angle on complete, unassisted excursions."""
    changed=[r for r in decisions if r['added_left_uJ']>0]
    if not changed:
        return
    try:
        _,excursions=release_events(folder)
    except ValueError as err:
        if str(err).startswith('No eligible rightward excursions in '):
            return
        raise
    trace={e['zero_ms']:e for e in excursions}
    by_time={w['time_ms']:zeros[key]['zero_cross_time_ms'] for key,w in mains.items() if key in zeros}
    returns=sorted(z['zero_cross_time_ms'] for z in zeros.values() if z['physical_next_peak_side']==-1)
    pulses=sorted(w['time_ms'] for w in metadata['walking_energy']['records'] if w['executed'])
    _,(times,roll,*_)=read_samples(folder,metadata)
    for r in changed:
        t=r['time_ms']; z=by_time[t]; e=trace.get(z)
        if not e:
            continue
        apex=e['body_peak_ms']
        pos=bisect_right(returns,z)
        if (pos==len(returns) or not 0<returns[pos]-apex<=520 or
                any(z<=j<returns[pos] for j in restart_times) or bisect_right(pulses,t)<bisect_left(pulses,apex)):
            continue
        observed=e['body_peak_deg']
        estimate=angle(potential(observed)+PEAK_GAIN[1]*r['added_left_uJ']*1e-6)
        grid=np.arange(z,e['body_window_end_ms'],5.)
        wave=np.interp(grid,times,roll)
        r['left_dwell']=dict(observed_peak_deg=observed,estimated_peak_deg=estimate,
                             observed_ms=round(e['dwell_s']*1000),
                             estimated_ms=5*int(np.count_nonzero(wave*estimate/observed>=RELEASE_DEG)))


def matched_work_pairs(folder):
    """Pair observed left swings within one recording, without reusing outcomes."""
    metadata=json.loads((folder/'metadata.json').read_bytes())
    peaks={z['zero_cross_time_ms']:abs(z['previous_peak_amplitude_deg'])
           for z in metadata['energy_control_autonomous_zero_cross_events']
           if z['event_kind']=='energy_control_zero_cross'}
    _, placements=placement_events(folder)
    _, excursions=release_events(folder)
    release={r['zero_ms']:r for r in excursions}
    swings=[r for r in placements if r['side']==1 and r['zero'] in release and r.get('retained') is not None]
    candidates=[]
    for i,a in enumerate(swings):
        for b in swings[i+1:]:
            ta,tb=a['zero'],b['zero']
            if a['assisted']!=b['assisted'] or abs(ta-tb)>6500 or (ta>6000)!=(tb>6000):
                continue
            distance=(abs(a['speed']-b['speed'])/5, abs(peaks[ta]-peaks[tb])/1.4,
                      abs(release[ta]['entry_right_deg']-release[tb]['entry_right_deg'])/2,
                      abs(a['current_foot']-b['current_foot'])/.8)
            if max(distance)<=1 and abs(a['work']-b['work'])>=30:
                low,high=sorted((a,b),key=lambda r:r['work'])
                candidates.append((sum(x*x for x in distance),low,high))
    used=set()
    pairs=[]
    for _,low,high in sorted(candidates,key=lambda item:item[0]):
        if low['zero'] in used or high['zero'] in used:
            continue
        used.update((low['zero'],high['zero']))
        pairs.append(dict(lower_work_ms=low['zero'],higher_work_ms=high['zero'],
                          work_difference_uJ=high['work']-low['work'],
                          left_at_body_peak_difference_deg=high['y']-low['y'],
                          left_at_next_zero_difference_deg=high['retained']-low['retained']))
    return pairs


def replay(folder, exe, compare_peak_arrival=False):
    metadata=json.loads((folder/'metadata.json').read_bytes())
    energy=metadata['walking_energy']
    if (energy['truncated'] or len(energy['records'])!=energy['total'] or
            metadata.get('metadata_event_detail_truncated') or metadata.get('energy_control_autonomous_event_overflow')):
        raise ValueError(f'Incomplete event history in {folder}')
    ref=aligned_start(folder)
    if not ref['valid']:
        raise ValueError(f'No valid paired stationary start in {folder}')
    peaks=metadata['energy_control_autonomous_peak_events']
    gait=metadata['gait_turn']
    cycles=[dict(zip(gait['columns'],values)) for values in gait['rows']]
    ends=[r['end_ms'] for r in cycles]
    zeros={z['previous_peak_time_ms']:z for z in metadata['energy_control_autonomous_zero_cross_events']
           if z['event_kind']=='energy_control_zero_cross'}
    by_peak=defaultdict(list)
    for row in energy['records']:
        by_peak[row['peak_ms']].append(row)
    mains={key:r for key,rows in by_peak.items() for r in rows if ordinary(r)}
    with (folder/'timeseries.csv').open(encoding='utf-8-sig',newline='') as f:
        imu=[(float(r['t_test_ms']),r['gyro_heading_valid']=='1') for r in csv.DictReader(f) if r['state_id']=='3']
    imu_times=[r[0] for r in imu]
    restarts=metadata['walking_restart']
    restart_times=[v[restarts['columns'].index('start_ms')] for v in restarts['rows']]
    stream=[]; decisions={}; last_peak={}; last_timing={}
    for i,p in enumerate(peaks):
        pt=p['peak_time_ms']; side=p['physical_peak_side']; matched=p['pending_command_matched']
        stream.append(line('P',[side,pt,p['peak_amplitude_deg'],int(matched)]))
        prev=peaks[i-1] if i else None
        prev_pt=prev['peak_time_ms'] if prev else None
        prev_z=zeros.get(prev_pt); prev_main=mains.get(prev_pt)
        paired=(prev and matched and prev['physical_peak_side']==-side and pt-prev_pt<=1500)
        elapsed=completed_time(by_peak.get(prev_pt,[]))
        credit=(80-elapsed if paired and side==-1 and 0<elapsed<80 and prev_main and
                (prev_main['executed'] or prev_main['coast']) else 0)
        timing=80
        if paired and prev_z and prev_z['physical_next_peak_side']==side:
            timing=min(80,max(0,pt-prev_z['zero_cross_time_ms']-30))
        last_timing[side]=(pt,timing); last_peak[side]=p['peak_amplitude_deg']
        w=mains.get(pt); z=zeros.get(pt)
        if not w or not z: continue
        side=z['physical_next_peak_side']; t=w['time_ms']; rpm=z['pre_input_wheel_speed_rpm']
        target=z['startup_target_deg']; beta=w.get('foot_predicted_deg'); apex=w.get('foot_apex_deg')
        idx=bisect_right(ends,t)-1; ix=bisect_right(imu_times,t)-1
        early=(0<target<8 and ix>=0 and imu[ix][1] and idx>=0 and
               confirmed_short(cycles[idx],t,ref['right_minus_left_deg']))
        # The logged forecast exists only following the original sensor, side, rate and work guards.
        if (side==1 and (target==8 or early) and beta is not None and beta<.8 and apex is not None and apex<=2.5
                and w['foot_base_ms'] and w['valid'] and w['executed'] and w['fore_aft_allowed']
                and 0<w['foot_measure_ms']<pt):
            ts,cap=last_timing[side]
            if t-ts>1500: cap=80
            old=w['guarded_ms']; base=w['foot_base_ms']
            ref_work=(w['output_work_pred_j']-w['foot_commanded_j'])*1e6
            if w['foot_final_ms']!=old or w.get('yaw_commanded_j'):
                raise ValueError(f'Unexpected concurrent yaw action at {t} in {folder}')
            # The camera return at the previous negative ZERO belongs to the matched
            # left main two peaks back; its positive peak must have occurred before that ZERO.
            source=peaks[i-2]['peak_time_ms'] if i>=2 else None
            earlier=mains.get(source)
            earlier_zero=zeros.get(source)
            previous_work=-1.
            if (earlier and earlier_zero and prev_z and prev and prev['physical_peak_side']==1 and
                    earlier['side']==1 and finished_before_peak(earlier,earlier_zero['zero_cross_time_ms'],prev_pt) and
                    w['foot_measure_ms']==prev_z['zero_cross_time_ms']):
                previous_t=earlier_zero['zero_cross_time_ms']
                if (0<prev_pt-previous_t<=520 and prev_pt<w['foot_measure_ms']<t<=previous_t+1500 and
                        not any(previous_t<r<=t for r in restart_times)):
                    previous_work=earlier['output_work_pred_j']
            # Only the completed right main in the adjacent half can lend time.
            right_t=right_width=right_end=0
            right_work=0.
            if (prev_main and prev_z and prev_main['side']==-1 and
                    finished_before_peak(prev_main,prev_z['zero_cross_time_ms'],pt) and
                    not any(prev_z['zero_cross_time_ms']<r<=t for r in restart_times)):
                right_t=prev_z['zero_cross_time_ms']
                right_width=prev_main['guarded_ms']
                right_work=prev_main['output_work_pred_j']
                right_end=prev_main['output_end_ms']
            args=[t,base,old,w['envelope_before_ms'],cap,credit,int(w['assisted_cycle']),rpm,
                  z['zero_cross_abs_rate_dps'],z['detector_angle_after_deg'],target,p['peak_amplitude_deg'],
                  last_peak[side],z['aligned_initial_current_mA'],z['predicted_current_goal_mA'],
                  z['predicted_current_rise_tau_s'],w['arrival_bias_j'] or 0,beta,w['foot_requested_j'],
                  w['turn_adjustment_j'] or 0,w['available_j'],w['target_j'],previous_work,
                  z['zero_cross_time_ms'],pt,right_t,right_width,right_work,right_end]
            stream.append(line('Z',args))
            decisions[t]=dict(time_ms=t,stage_deg=target,base_ms=base,old_ms=old,peak_index=i,
                              assisted=w['assisted_cycle'],predicted_left_deg=beta,prior_left_apex_deg=apex,
                              observed_base_uJ=ref_work,observed_work_uJ=w['output_work_pred_j']*1e6)
        if w['executed'] and rpm is not None:
            stream.append(line('U',[side,t,rpm,w['requested_ms']]))
    frames=[f for f in metadata['foot_frames'] if f['state_id']==3 and f['measurement_time_us']>=0 and f['control_observed_us']]
    frame_times=[f['measurement_time_us']/1000 for f in frames]
    results=evaluate(exe,stream)
    if len(results)!=len(decisions): raise ValueError('Incomplete replay')
    for result in results:
        ms,legacy,phase1,phase2,bw,ow,p1work,p2work,p1request,p2request,peak=map(float,result.split())
        r=decisions[int(ms)]
        revision=energy['control_math_revision']
        if revision>16:
            raise ValueError(f'Unknown control revision {revision}')
        old=phase2 if revision==16 else phase1 if revision==15 else legacy
        new,nw,demand=(phase2,p2work,p2request) if compare_peak_arrival else (phase1,p1work,p1request)
        if (int(old)!=r['old_ms'] or abs(bw-r['observed_base_uJ'])>.1 or abs(ow-r['observed_work_uJ'])>.1):
            raise ValueError(f"Baseline mismatch {folder} at {ms} ms: {result}")
        r.update(replayed_old_ms=int(old),new_ms=int(new),added_left_uJ=nw-ow,requested_uJ=demand,
                 replayed_old_uJ=ow)
        if compare_peak_arrival:
            r.update(phase1_ms=int(phase1),phase1_uJ=p1work,phase2_minus_phase1_uJ=p2work-p1work,
                     anchored_base_peak_uJ=peak if math.isfinite(peak) else None)
        i=r.pop('peak_index')
        if int(new)==int(old) or i+1>=len(peaks): continue
        source=peaks[i+1]
        outgoing=zeros[peaks[i]['peak_time_ms']]['zero_cross_time_ms']
        following=zeros.get(source['peak_time_ms'])
        if following and source['physical_peak_side']==1 and following['physical_next_peak_side']==-1:
            apex=source['peak_time_ms']; leave=following['zero_cross_time_ms']
            if 50<=apex-outgoing<=520 and 50<=leave-apex<=520 and not any(outgoing<=j<leave for j in restart_times):
                r['observed_left_at_return_deg']=measured_left(frames,frame_times,leave)
        left=completed_time(by_peak[peaks[i]['peak_time_ms']])+int(new-old)
        right=by_peak[peaks[i+1]['peak_time_ms']]
        limit=min(80,max(0,160-left)); r['following_right_limit_ms']=limit
        pulse=next((a for a in right if ordinary(a) and a['executed']),None)
        if pulse is None: continue
        cap=limit-completed_time([a for a in right if a['time_ms']<pulse['time_ms']])
        new_width=max(0,min(pulse['guarded_ms'],cap)); z=zeros[pulse['peak_ms']]
        params=[z['zero_cross_abs_rate_dps'],z['aligned_initial_current_mA'],z['predicted_current_goal_mA'],
                z['predicted_current_rise_tau_s'],pulse['arrival_bias_j'] or 0]
        energy_rows=evaluate(exe,[line('W',[-1,w,*params]) for w in (pulse['guarded_ms'], new_width)])
        (base,_),(reduced,supported)=[list(map(float,v.split())) for v in energy_rows]
        if abs(base-pulse['output_work_pred_j']*1e6)>.1: raise ValueError('Right pulse work mismatch')
        loss=base-reduced
        r['right']=dict(old_ms=pulse['guarded_ms'],max_ms=new_width,work_removed_uJ=loss,
                        rate_supported=bool(pulse['work_rate_supported']),new_charge_supported=bool(supported))
        if i+2<len(peaks) and peaks[i+2]['physical_peak_side']==-1:
            amp=peaks[i+2]['peak_amplitude_deg']
            r['right'].update(observed_peak_deg=amp,
                              local_peak_estimate_deg=angle(max(0,potential(amp)-1.0961082e-6*loss)))
    if compare_peak_arrival:
        add_left_dwell(folder,metadata,decisions.values(),zeros,mains,restart_times)
    left_zeros=[z for z in zeros.values() if z['physical_next_peak_side']==1]
    return dict(alignment=ref,ordinary_left=len(left_zeros),
                ordinary_left_before_6s=sum(z['zero_cross_time_ms']<6000 for z in left_zeros),
                eligible=len(decisions),events=list(decisions.values()))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('decoded',nargs='+',type=Path)
    p.add_argument('--compiler', default='g++')
    p.add_argument('--output',type=Path)
    comparisons=p.add_mutually_exclusive_group()
    comparisons.add_argument('--match-work',action='store_true',
                   help='Compare observed left swings with similar entry states in each recording')
    comparisons.add_argument('--peak-forecasts',action='store_true',
                   help='Score body peak estimates on ordinary commands between seconds 6 and 14')
    comparisons.add_argument('--left-arrival',action='store_true',
                   help='Replay phase2 and compare against both the recorded width and phase1')
    args=p.parse_args()
    root=Path(__file__).resolve().parents[2]
    if args.match_work:
        result={str(folder):matched_work_pairs(folder) for folder in args.decoded}
    elif args.peak_forecasts:
        result={str(folder):peak_forecasts(folder) for folder in args.decoded}
    else:
        with tempfile.TemporaryDirectory(prefix='placement-replay-') as temp:
            temp=Path(temp); source=temp/'replay.cpp'; exe=temp/'replay.exe'
            source.write_text(CPP,encoding='utf8')
            subprocess.run([args.compiler,'-std=c++17','-O2','-I'+str(root/'src'),str(source),'-o',str(exe)],check=True)
            result={str(folder):replay(folder,exe,args.left_arrival) for folder in args.decoded}
    content=json.dumps(result,indent=2,allow_nan=False)+'\n'
    if args.output: args.output.write_text(content,encoding='utf8')
    else: print(content,end='')


if __name__=='__main__':
    main()
