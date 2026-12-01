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
With --right-transfer, the input must precede phase3. The replay limits a
recorded right pulse, projects its time credit into the next left decision
and evaluates the latter with the phase2 policy. It keeps the other recorded
pulses and guard histories fixed. The change in right peak is a local
sensitivity, not an observed change in the next mechanical crossing.

With --stride-work, replay the bilateral foot-excursion targets against the
physical ZERO main commands on decoded phase3 recordings. Use the recorded
motion and completed pulses to reconstruct the information available at each
decision. Elapsed-time differences affect the immediately following half's
allowance. Results give outgoing widths, not a gait trajectory.
The latest left-foot excursion lower bound uses only images already received
when the right command was selected, even when its closing image arrives later.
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
from foot_release_phase import CAMERA_FLAGS, RELEASE_DEG, events as release_events, read_samples, relative_ms
from foot_work_balance import PEAK_GAIN


# Keep plant work and width selection in the same C++ implementation as the device.
CPP = r"""
#define WALKING_TURN_OBSERVER 1
#define WALKING_EVENT_ENERGY 1
#define SUPPORT_TRANSFER_CARRY2 1
#define SUPPORT_TRANSFER_V39 1
#define WALKING_RETURN_HISTORY 1
#include "walking/wheel_input.h"
#include "control_trials/tilt_priority.h"
#include <iostream>
#include <iomanip>
using namespace walking_return_energy;

int main() {
  lateral_energy::Geometry geometry;
  lateral_energy::CurrentTable current;
  wheel_cycle_guard::Controller wheel;
  tilt_priority::Controller recorded_stage, candidate_stage;
  float last_peak[2]={NAN,NAN};
  std::cout << std::setprecision(10);
  char op;
  while (std::cin >> op) {
    int side, ms, width, matched;
    float rpm, amp;
    if (op=='S') {
      std::cin>>side>>ms>>amp;
      recorded_stage.peak(side,ms,amp);
      candidate_stage.peak(side,ms,amp,tilt_priority::Controller::kPitchWalkingStageCeilingDeg);
      last_peak[side>0]=amp;
      continue;
    }
    if (op=='C') {
      std::cin>>side>>ms>>width;
      for (auto* controller : {&recorded_stage, &candidate_stage}) {
        tilt_priority::Choice c;
        c.selected=true; c.coast=width==0; c.width_ms=width;
        c.current_ma=width ? 1200 : 0; c.direction=side; c.target_deg=controller->target();
        controller->crossing(side,ms);
        controller->confirm(side,ms,c,true,true,false);
      }
      continue;
    }
    if (op=='Q') {
      std::cin>>ms;
      std::cout<<ms<<' '<<recorded_stage.target()<<' '<<candidate_stage.target()<<'\n';
      continue;
    }
    if (op=='J') {
      Input in;
      int aid,room;
      float tau;
      std::cin>>side>>ms>>aid>>room>>in.rate_dps>>in.body_angle_deg>>in.previous_peak_deg
              >>in.initial_current_ma>>in.goal_current_ma>>tau>>in.pulse_residual_j>>in.return_work_j;
      in.side=side; in.event_energy=true; in.same_side_peak_deg=last_peak[side>0];
      if (!current.prepare(tau)) continue;
      std::cout<<"work "<<ms;
      for (auto* controller : {&recorded_stage,&candidate_stage}) {
        in.target_deg=controller->target();
        in.cap_ms=std::min<int>(controller->timingCap(side,ms,80),room);
        const auto d=aid?half_cycle_energy_budget::decideReturnAid(geometry,current,in):decide(geometry,current,in);
        std::cout<<' '<<d.valid<<' '<<d.width_ms<<' '<<(d.valid?1e6f*d.request_j:0);
      }
      std::cout<<'\n';
      continue;
    }
    if (op=='P') {
      std::cin>>side>>ms>>amp>>matched; wheel.peak(side,amp,ms,matched); continue;
    }
    if (op=='U') {
      std::cin>>side>>ms>>rpm>>width; wheel.limit(side,rpm,true,ms,width); continue;
    }
    Input in;
    float tau;
    if (op=='F' || op=='G') {
      gait_turn::Result cycle;
      gait_turn_energy::FootAtReturnZero::Sample history[2]; // own, opposite
      static int last_ms=0,last_saving=0;
      int reason,weak,turn,previous_ms,spent,remaining,timing,borrow,observed,inputs_valid;
      float own_peak,observed_work,latest_left,latest_left_charge;
      std::cin>>side>>ms>>rpm>>in.rate_dps>>in.body_angle_deg>>in.target_deg>>in.previous_peak_deg>>own_peak
              >>in.initial_current_ma>>in.goal_current_ma>>tau>>in.pulse_residual_j>>previous_ms
              >>spent>>remaining>>timing>>borrow>>observed>>observed_work>>inputs_valid
              >>cycle.start_ms>>cycle.end_ms>>reason>>weak>>turn>>cycle.aligned_reach_right_minus_left_deg
              >>cycle.left_swing_deg>>cycle.right_swing_deg>>latest_left>>latest_left_charge;
      const int archived_width=observed;
      int normal_start=0;
      if (op=='G') std::cin>>observed>>normal_start;
      for (auto& h:history) {
        float charge;
        std::cin>>h.command_ms>>h.width_ms>>h.end_ms>>h.peak_ms>>h.ms>>h.excursion_deg>>h.rate_dps>>h.elapsed_work_j>>charge;
        if (!lateral_energy::chargeSupported(lateral_energy::workCoefficients(side,true),charge,true)) h.elapsed_work_j=NAN;
        if (!h.command_ms) h.excursion_deg=h.elapsed_work_j=NAN;
      }
      auto& own=history[0];auto& other=history[1];
      cycle.weak_side=weak;cycle.turn_sign=turn;cycle.reason=static_cast<gait_turn::Reason>(reason);
      // Keep the observed aids and lateness. Change only the preceding main's duration.
      const int new_spent=std::max(0,spent-(last_ms==previous_ms?last_saving:0));
      auto allowance=[](int used){return std::clamp(160-used,0,80);};
      remaining=std::max(0,remaining+allowance(new_spent)-allowance(spent));
      const int credit=borrow && new_spent>0 && new_spent<80?80-new_spent:0;
      const int available=remaining+credit;
      in.side=side;in.event_energy=true;in.same_side_peak_deg=own_peak;
      in.cap_ms=std::min(timing,remaining);
      if (!current.prepare(tau)) continue;
      auto record=[&](int applied,int base_ms,float base_uJ,int width,float work_uJ,float target_uJ,float body,int cap){
        last_ms=ms;last_saving=archived_width-width;
        std::cout<<ms<<' '<<applied<<' '<<base_ms<<' '<<base_uJ<<' '<<width<<' '<<work_uJ<<' '
                 <<target_uJ<<' '<<body<<' '<<cap<<' '<<credit<<' '<<available<<'\n';
      };
      auto fallback=[&](int reason=0,float want=0,float body=0){
        const int width=std::min(observed,available);
        auto old=in;old.cap_ms=std::max(1,available);
        const auto held=evaluateWidth(geometry,current,old,width);
        record(reason,observed,observed_work,width,width==archived_width?observed_work:held.predicted_work_j*1e6f,want,body,available);
      };
      if (!inputs_valid || !own.matchesPeak(own.peak_ms,ms) || own.peak_ms-own.command_ms<50 ||
          own.ms-own.peak_ms<50 || own.ms-own.peak_ms>520 ||
          !gait_turn_energy::excursionCycle(cycle,ms,in.target_deg,own,other,side)) {fallback();continue;}
      const auto ordinary=decide(geometry,current,in);
      auto original_guard=wheel;
      const auto old_width=original_guard.limit(side,rpm,true,ms,ordinary.width_ms);
      const auto base=evaluateWidth(geometry,current,in,old_width);
      if (!in.cap_ms || !old_width || !base.valid || !base.work_rate_supported || !base.charge_supported) {fallback();continue;}
      auto target=gait_turn_energy::excursionTarget(geometry,side,own,own_peak,in.target_deg,in.rate_dps,base.predicted_work_j);
      if (!std::isfinite(target.work_j)) {fallback();continue;}
      const float carry=normal_start && side==-1 && in.target_deg>=5.5f && in.target_deg<8.f ?
          gait_turn_energy::returnCarryWork(own,other,own.peak_ms,ms,in.previous_peak_deg,own_peak,in.rate_dps):NAN;
      auto held_input=in;held_input.cap_ms=std::max(1,available);
      const float held_work=evaluateWidth(geometry,current,held_input,std::min(observed,available)).predicted_work_j;
      const bool protect=std::isfinite(carry) && carry>held_work;
      if (carry>0) target.work_j=protect?carry:std::max(carry,target.work_j);
      if (side==-1 && !protect && !(in.previous_peak_deg>=4.f && other.ms==own.command_ms && other.matchesPeak(other.peak_ms,ms) &&
                       other.excursion_deg>=1.f && latest_left>=1.f &&
                       lateral_energy::chargeSupported(lateral_energy::workCoefficients(1,true),latest_left_charge,true))) {
        fallback(4,target.work_j*1e6f,target.body_deg);continue;
      }
      auto guard=wheel;
      in.cap_ms=timing;in.foot_pulse_work_j=target.work_j;
      const auto proposal=decide(geometry,current,in);
      const auto guarded=guard.limit(side,rpm,true,ms,proposal.width_ms);
      in.cap_ms=half_cycle_energy_budget::supportedMainWidth(old_width,base.q_mas,in.initial_current_ma,
          in.goal_current_ma,std::min(timing,available));
      const auto after=evaluateWidth(geometry,current,in,std::min(guarded,in.cap_ms));
      if (!proposal.valid || !after.width_ms || !after.valid || !after.work_rate_supported || !after.charge_supported) {
        fallback();continue;
      }
      const bool weak_left=side==1 && own.excursion_deg<1.4f && own_peak<std::min(in.target_deg,gait_turn_energy::excursionBody(1));
      const int old_feasible=std::min(observed,available);
      if (carry>0 && !protect && after.predicted_work_j<carry) fallback(4,target.work_j*1e6f,target.body_deg);
      else if (weak_left && after.width_ms<old_feasible) fallback(2,target.work_j*1e6f,target.body_deg);
      else if (side<0 && (protect?after.width_ms<=old_feasible:after.width_ms>=old_feasible)) fallback(3,target.work_j*1e6f,target.body_deg);
      else record(protect?5:1,old_width,base.predicted_work_j*1e6f,after.width_ms,after.predicted_work_j*1e6f,
                  target.work_j*1e6f,target.body_deg,in.cap_ms);
      continue;
    }
    if (op=='B') {
      // Run the release's right-work controller on successive measured cycles.
      static gait_turn_energy::RightWorkTransfer memory;
      gait_turn_energy::FootAtReturnZero::Sample prior;
      gait_turn::Result cycle;
      int eligible;
      std::cin>>eligible>>cycle.start_ms>>cycle.end_ms;
      if (!eligible) {memory.completed(cycle.end_ms,0); continue;}
      cycle.reason=gait_turn::Reason::Confirmed;cycle.turn_sign=1;cycle.weak_side=-1;
      float peak_deg,removed_before_j;
      std::cin>>ms>>prior.command_ms>>prior.width_ms>>prior.end_ms>>prior.ms>>prior.peak_ms
              >>prior.work_j>>prior.apex_deg>>cycle.left_swing_deg>>cycle.right_swing_deg
              >>cycle.aligned_reach_right_minus_left_deg>>peak_deg>>removed_before_j>>width
              >>in.rate_dps>>in.initial_current_ma>>in.goal_current_ma>>tau>>in.pulse_residual_j;
      current.prepare(tau);in.side=-1;in.event_energy=true;in.cap_ms=width;
      const auto work=[&](int w){
        const auto c=lateral_energy::workCoefficients(-1,true);
        const float q=lateral_energy::charge(current,w,in.initial_current_ma,in.goal_current_ma);
        const float nominal=lateral_energy::work(c,in.rate_dps*lateral_energy::kRadPerDeg,q);
        return std::pair<float,bool>{walking_energy_policy::correctedPulseWork(nominal,in.pulse_residual_j),
                                     lateral_energy::chargeSupported(c,q,true)};
      };
      const float base=work(width).first, original=base+removed_before_j;
      const float demand=memory.request(geometry,cycle,prior,prior.peak_ms,ms,peak_deg,original,base);
      const float cut=demand-(original-base);
      int sent=width;float removed=0;
      if(cut>walking_energy_policy_v15::kEnergyRoundoffJ) {
        uint16_t evaluations=0;
        const int next=wheel_input::widthForWork(current,in,base-cut,evaluations);
        const auto after=work(next);
        const float saved=base-after.first;
        if(next>0 && next<width && after.second && after.first>0 && saved>0 &&
            saved<=cut+walking_energy_policy_v15::kEnergyRoundoffJ){sent=next;removed=saved;}
      }
      memory.completed(cycle.end_ms,std::min(demand,std::fmax(0.f,original-base+removed)));
      std::cout<<ms<<' '<<width<<' '<<sent<<' '<<base*1e6f<<' '<<removed*1e6f<<' '<<demand*1e6f<<'\n';
      continue;
    }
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


def right_work_transfer(folder,exe,m,cycles,ends,ref,imu,imu_times,zeros,mains,by_peak,restart_times,left_stream):
    """Keep recorded disturbances and prior guard states; change a right pulse and the immediately following left allowance."""
    peaks={p['peak_time_ms']:p for p in m['energy_control_autonomous_peak_events']}
    mains_by_time={w['time_ms']:w for w in mains.values()}
    ordered=sorted(zeros.values(),key=lambda z:z['zero_cross_time_ms'])
    with (folder/'foot_periodic.csv').open(encoding='utf-8-sig',newline='') as f:
        packets=list(csv.DictReader(f))
    commands=[]; events={}; next_left={}
    right_count=sum(z['physical_next_peak_side']==-1 and z['zero_cross_time_ms']>=6000 for z in ordered)
    for i,z in enumerate(ordered):
        if z['physical_next_peak_side']!=-1:continue
        key=z['previous_peak_time_ms'];w=mains.get(key);zero=z['zero_cross_time_ms']
        t=w['time_ms'] if w else zero
        j=bisect_right(ends,t)-1
        c=cycles[j] if j>=0 else None
        commands.append(line('B',[0,c['start_ms'] if c else 0,c['end_ms'] if c else 0]))
        ix=bisect_right(imu_times,t)-1
        if (i<2 or t<6000 or not(6.5<z['startup_target_deg']<=8 and ix>=0 and imu[ix][1] and
                ref['valid'] and confirmed_short(c,t,ref['right_minus_left_deg']) and w and w['executed'] and
                w['valid'] and not w['assisted_cycle'] and w['fore_aft_allowed'] and w['work_rate_supported'] and
                w['charge_supported'] and (w.get('foot_guarded_j') or 0)<=0 and (w.get('turn_adjustment_j') or 0)<=0)):
            continue
        count=w.get('periodic_foot_packet',0)
        if not 0<count<=len(packets):continue
        p=packets[count-1]
        if not(p['left_est_deg'] and p['right_est_deg'] and p['left_observed_deg'] and p['right_observed_deg'] and
               p['left_sequence']==p['right_sequence'] and p['left_age_us'] and
               0<=t*1000-int(p['publish_us'])+int(p['left_age_us'])<=75000):continue
        prev,mid=ordered[i-2:i]
        prior=mains.get(prev['previous_peak_time_ms']);last=peaks[mid['previous_peak_time_ms']]
        prior_t=prev['zero_cross_time_ms']; last_peak=last['peak_time_ms'];mid_t=mid['zero_cross_time_ms']
        apex=w.get('foot_apex_deg')
        if not(prior and prev['physical_next_peak_side']==-1 and mid['physical_next_peak_side']==1 and
               last['physical_peak_side']==-1 and finished_before_peak(prior,prior_t,last_peak) and
               0<last_peak-prior_t<=520 and last_peak<mid_t<key<t<=prior_t+1500 and
               w.get('foot_measure_ms')==mid_t and apex is not None and apex>5 and
               not any(prior_t<=r<=t for r in restart_times)):continue
        reach=c.get('aligned_reach_right_minus_left_deg')
        if reach is None:reach=c['right_deg']-c['left_deg']-ref['right_minus_left_deg']
        # Undo only the right corrections between the firmware's original and final predictions.
        removed=(w.get('right_phase_work_cut_j') or 0)-sum(w.get(k) or 0 for k in
                 ('turn_command_adjustment_j','foot_commanded_j','yaw_commanded_j'))
        args=[1,c['start_ms'],c['end_ms'],t,prior_t,prior['guarded_ms'],prior['output_end_ms'],mid_t,last_peak,
              prior['output_work_pred_j'],apex,c['left_swing_deg'],c['right_swing_deg'],reach,last['peak_amplitude_deg'],
              removed,w['guarded_ms'],z['zero_cross_abs_rate_dps'],z['aligned_initial_current_mA'],
              z['predicted_current_goal_mA'],z['predicted_current_rise_tau_s'],w['arrival_bias_j'] or 0]
        commands[-1]=line('B',args)
        row=events[t]=dict(time_ms=t,logged_right_ms=w['guarded_ms'],logged_work_uJ=w['output_work_pred_j']*1e6)
        if i+1>=len(ordered):continue
        n=ordered[i+1];pk=peaks[n['previous_peak_time_ms']];nt=n['zero_cross_time_ms']
        if (pk['physical_peak_side']==-1 and 50<=pk['peak_time_ms']-zero<=520 and 50<=nt-pk['peak_time_ms']<=520 and
                not any(zero<=r<=nt for r in restart_times)):
            row.update(right_peak_deg=pk['peak_amplitude_deg'],next_zero_dps=n['zero_cross_abs_rate_dps'])
            following=mains.get(pk['peak_time_ms'])
            if following and pk['pending_command_matched'] and finished_before_peak(w,zero,pk['peak_time_ms']):
                next_left[following['time_ms']]=(row,completed_time(by_peak[key]))
    for answer in evaluate(exe,commands):
        t,old,new,base,lost,demand=map(float,answer.split());r=events[int(t)]
        if int(old)!=r['logged_right_ms'] or abs(base-r['logged_work_uJ'])>.1:
            raise ValueError(f'Right baseline mismatch in {folder} at {t}')
        r.update(right_ms=int(new),right_cut_uJ=lost,request_uJ=demand)
        if 'right_peak_deg' in r and lost>0:
            r['local_right_peak_deg']=angle(max(0.,potential(r['right_peak_deg'])-PEAK_GAIN[-1]*lost*1e-6))
    # Run the same phase2 width selection with the precommitted time adjusted
    # by the actual width difference; the subsequent measured body state is held fixed.
    adjusted=[]
    for msg in left_stream:
        if msg.startswith('Z '):
            fields=msg.split(); t=int(fields[1])
            if t in next_left:
                r,spent=next_left[t];saved=r['logged_right_ms']-r['right_ms']
                if saved:
                    new_spent=spent-saved
                    cap=lambda elapsed:min(80,max(0,160-elapsed))
                    credit=lambda elapsed:80-elapsed if 0<elapsed<80 else 0
                    if int(fields[6])!=credit(spent):raise ValueError(f'Adjacent credit mismatch at {t} in {folder}')
                    fields[4]=str(int(fields[4])+cap(new_spent)-cap(spent));fields[6]=str(credit(new_spent))
                    if int(fields[-3]):
                        fields[-3]=str(r['right_ms']);fields[-2]=str(float(fields[-2])-r['right_cut_uJ']*1e-6)
                        fields[-1]=str(int(fields[-1])-saved)
                    msg=' '.join(fields)
        adjusted.append(msg)
    original_rows=evaluate(exe,left_stream); revised_rows=evaluate(exe,adjusted)
    if len(original_rows)!=len(revised_rows):raise ValueError('Incomplete adjacent-left replay')
    revision=m['walking_energy']['control_math_revision']
    for old,new in zip(original_rows,revised_rows):
        a=list(map(float,old.split()));b=list(map(float,new.split()));t=int(a[0])
        base=mains_by_time[t]
        measured_width=a[3] if revision==16 else a[2] if revision==15 else a[1]
        if (t!=int(b[0]) or int(measured_width)!=base['guarded_ms'] or
                abs(a[5]-base['output_work_pred_j']*1e6)>.1):
            raise ValueError(f'Original left command mismatch at {t} in {folder}')
        if t in next_left:
            r,_=next_left[t]
            if r['right_cut_uJ']>0:r.update(next_left_ms=t,phase2_left_width_ms=int(a[3]),
                                           new_left_width_ms=int(b[3]),extra_left_uJ=b[7]-a[7])
    return dict(ordinary_right_after_6s=right_count,evaluable=len(events),
                positive_request=sum(r['request_uJ']>0 for r in events.values()),
                changed=[r for r in events.values() if r['right_ms']<r['logged_right_ms']])


def replay(folder, exe, compare_peak_arrival=False, compare_right_transfer=False):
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
    if compare_right_transfer:
        if energy['control_math_revision']>16:
            raise ValueError('This counterfactual expects an archive from before right-work transfer.')
        return right_work_transfer(folder,exe,metadata,cycles,ends,ref,imu,imu_times,zeros,mains,by_peak,restart_times,stream)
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


def startup_stage_replay(folder, exe):
    """Replay pair admission in both firmware controllers on the same logged gait."""
    meta=json.loads((folder/'metadata.json').read_bytes())
    header=json.loads((folder/'header.json').read_bytes())
    kick=next(z for z in meta['energy_control_autonomous_zero_cross_events'] if z['event_kind']=='strong_start_kick')
    normal=int(kick['physical_next_peak_side']==1)
    audit=meta['walking_energy']
    if (audit['truncated'] or len(audit['records'])!=audit['total'] or
            meta.get('metadata_event_detail_truncated') or meta.get('energy_control_autonomous_event_overflow')):
        raise ValueError(f'Incomplete events in {folder}')
    events=[]
    def emit(time, order, op, *values):
        events.append((time,order,line(op,values)))
    zeros={z['previous_peak_time_ms']:z for z in meta['energy_control_autonomous_zero_cross_events']
           if z['event_kind']=='energy_control_zero_cross'}
    by_peak=defaultdict(list)
    for z in meta['energy_control_autonomous_zero_cross_events']:
        by_peak[z.get('previous_peak_time_ms')].append(z)
    archived={}
    for source,z in zeros.items():
        t=z['zero_cross_time_ms']
        if z['startup_target_deg'] is not None:
            archived[t]=z['startup_target_deg']
            emit(t,1,'Q',t)
    decisions={}
    for w in audit['records']:
        at=w['time_ms']
        options=[z for z in by_peak[w['peak_ms']] if z['physical_next_peak_side']==w['side'] and
                 (z['event_kind']=='energy_control_zero_cross')==ordinary(w)]
        z=min(options,key=lambda z:abs(z['zero_cross_time_ms']-at),default=None)
        if z and abs(at-z['zero_cross_time_ms'])<=8 and w['valid'] and (ordinary(w) or w['return_event']):
            aid=w['return_event']
            raw=[z['zero_cross_abs_rate_dps'],z['detector_angle_after_deg'],z['previous_peak_amplitude_deg'],
                 z['i0_estimated_mA'],z['predicted_current_goal_mA'],z['predicted_current_rise_tau_s']]
            if all(x is not None and math.isfinite(x) for x in raw):
                raw[3]*=w['side']
                emit(at,2,'J',w['side'],at,int(aid),w['envelope_before_ms'],*raw,
                     w['arrival_bias_j'] or 0,w['return_work_j'] or 0)
                decisions[at]=dict(ms=at,side=w['side'],return_aid=bool(aid))
        if w['return_event'] or not (w['executed'] or w['coast']):
            continue
        side,at,width=w['side'],w['time_ms'],w['guarded_ms']
        emit(at,3,'C',side,at,width)
    for p in meta['energy_control_autonomous_peak_events']:
        stamp=p['peak_time_ms']
        at=p.get('peak_telemetry_capture_time_ms') or stamp
        emit(at,5,'S',p['physical_peak_side'],stamp,p['peak_amplitude_deg'])
    stages={}
    for row in evaluate(exe,[record for _,_,record in sorted(events)]):
        if row.startswith('work '):
            _,at,valid,w0,j0,valid2,w1,j1=row.split()
            if int(valid) and int(valid2):
                decisions[int(at)].update(original_ms=int(w0),candidate_ms=int(w1),
                                          original_request_uJ=float(j0),candidate_request_uJ=float(j1))
            continue
        at,old,new=map(float,row.split())
        if old!=archived[int(at)]:
            raise ValueError(f'{folder} at {at}: reconstructed legacy stage {old}, recorded {archived[int(at)]}')
        stages[int(at)]=new
    if len(stages)!=len(archived):
        raise ValueError(f'Missing reconstructed stages in {folder}')
    return dict(run=header['run_start_us'],normal_start=bool(normal),
                crossings=[dict(ms=t,recorded_deg=old,candidate_deg=stages[t]) for t,old in archived.items()],
                base_work=[r for r in decisions.values() if 'candidate_ms' in r],
                base_scope='Common energy-to-width selector with measured entry and the recorded time budget. '
                           'Return work requests stay at their recorded values. Subsequent foot, yaw, return allocation '
                           'and wheel corrections and their effects on motion are not replayed here.')


def stride_work_replay(folder, exe, stages=None):
    header = json.loads((folder/'header.json').read_bytes())
    stage_at={r['ms']:r['candidate_deg'] for r in stages['crossings']} if stages else {}
    base_at={r['ms']:r['candidate_ms']-r['original_ms'] for r in stages['base_work']} if stages else {}
    run = header['run_start_us']
    meta = json.loads((folder/'metadata.json').read_bytes())
    audit = meta['walking_energy']
    if (audit['truncated'] or audit['total'] != len(audit['records']) or
            meta.get('metadata_event_detail_truncated') or meta.get('energy_control_autonomous_event_overflow')):
        raise ValueError(f'Incomplete motion events in {folder}')
    records = audit['records']
    mains = {w['peak_ms']: w for w in records if ordinary(w)}
    zeros = {z['previous_peak_time_ms']: z for z in meta['energy_control_autonomous_zero_cross_events']
             if z['event_kind'] == 'energy_control_zero_cross'}
    peaks = meta['energy_control_autonomous_peak_events']
    # Only a previous *complete* window can construct its sample. The fixture
    # reconstructs the last required exposure's delivery before any use at ZERO.
    (exposure, received, left, right), _ = read_samples(folder,meta)
    raw = [f for f in meta['foot_frames'] if f['state_id']==3 and f['measurement_time_us']>0 and f['control_observed_us']]
    raw_times = [f['measurement_time_us']/1000 for f in raw]
    restart = meta['walking_restart']
    restarts = [r[restart['columns'].index('start_ms')] for r in restart['rows']]
    epoch_frame = next(f for f in meta['foot_frames'] if f['measurement_time_us'] > 0)
    epoch = epoch_frame['frame_us'] - epoch_frame['measurement_time_us']
    # The return-ZERO camera frame may still be in flight. The on-device
    # buffer uses whole capture milliseconds; availability uses actual receipt.
    frame_ms = np.asarray([f['measurement_time_us']//1000 for f in raw])
    receipt_ms = [relative_ms(f['control_observed_us'],epoch) for f in raw]
    if np.any(np.diff(receipt_ms)<0) or np.any(np.diff(frame_ms)<0):
        raise ValueError(f'Unordered camera records in {folder}')
    valid = np.array([f['run_id']==header['run_id'] and all(f[k] for k in CAMERA_FLAGS) and 0<=int(ready)-at<=75 and
                      all(math.isfinite(f[k]) for k in ('left_deg','right_deg'))
                      for f,at,ready in zip(raw,frame_ms,receipt_ms)])
    def left_lower_bound(start,end,now):
        available=bisect_right(receipt_ms,now)
        if not available or not valid[available-1] or now-frame_ms[available-1]>75: return None
        stop=min(available,np.searchsorted(frame_ms,end,'right'))
        first=np.searchsorted(frame_ms,start)
        if first==0 or stop<=first or available-first>=64: return None
        if frame_ms[first]==start:
            if not valid[first]: return None
            origin=raw[first]['left_deg']
        else:
            if frame_ms[first]-frame_ms[first-1]>75 or not all(valid[first-1:first+1]): return None
            origin=np.interp(start,frame_ms[first-1:first+1],[f['left_deg'] for f in raw[first-1:first+1]])
        indices=np.flatnonzero(valid[first:stop])+first
        if len(indices)<6 or np.any(np.diff(np.r_[start,frame_ms[indices],end])>75): return None
        return float(np.partition([raw[i]['left_deg'] for i in indices],-2)[-2]-origin)

    def sample(index, now, partial=False):
        if index < 0: return None
        departure, apex = peaks[index:index+2]
        action = mains.get(departure['peak_time_ms'])
        zero = zeros.get(departure['peak_time_ms'])
        finish = zeros.get(apex['peak_time_ms'])
        if not zero or not action or not finish: return None
        start,end,peak = zero['zero_cross_time_ms'],finish['zero_cross_time_ms'],apex['peak_time_ms']
        if (zero['physical_next_peak_side']!=apex['physical_peak_side'] or
                finish['physical_next_peak_side']!=-apex['physical_peak_side'] or
                not start<peak<end<=now or now-start>1500 or any(start<=t<=now for t in restarts) or
                not finished_before_peak(action,start,peak) or action['completion_reason'] != 1 or
                action['elapsed_q_pred_mas'] is None or action['elapsed_work_pred_j'] is None): return None
        if partial:
            if action['side']!=1 or not (50<=peak-start<=520 and 50<=end-peak<=520): return None
            lower=left_lower_bound(start,end,now)
            return (lower,action['elapsed_q_pred_mas']) if lower is not None else None
        for stamp in (start,end):
            j=bisect_left(raw_times,stamp)
            if (not 0<j<len(raw) or raw_times[j]-raw_times[j-1]>75 or
                    not all(f[k] for f in raw[j-1:j+1] for k in CAMERA_FLAGS)): return None
        lo,hi = np.searchsorted(exposure,start), np.searchsorted(exposure,end,'right')
        if (not 0<lo<hi<len(exposure) or hi-lo<6 or received[hi]>now or
                max(np.diff(exposure[lo-1:hi+1]))>75): return None
        foot=left if action['side']==1 else right
        excursion=float(np.partition(foot[lo:hi],-2)[-2]-np.interp(start,exposure,foot))
        return [start,action['guarded_ms'],action['output_end_ms'],peak,end,excursion,
                action['start_rate_dps'],action['elapsed_work_pred_j'],action['elapsed_q_pred_mas']]

    gait = meta['gait_turn']
    cycles = [dict(zip(gait['columns'],row)) for row in gait['rows']]
    ends = [c['end_ms'] for c in cycles]
    ref = aligned_start(folder)
    reasons = ['waiting','coverage','gyro_unavailable','below_asymmetry_gate','below_yaw_gate',
               'pending','confirmed','phase','no_aligned_start']
    with (folder/'timeseries.csv').open(encoding='utf-8-sig',newline='') as source:
        imu = [(int(r['t_test_ms']),r['gyro_heading_valid']=='1',int(r['body_rate_sample_time_us']))
               for r in csv.DictReader(source) if r['state_id']=='3' and r['body_rate_sample_time_us']]
    ticks = [r[0] for r in imu]
    with (folder/'foot_periodic.csv').open(encoding='utf-8-sig',newline='') as source:
        packets = list(csv.DictReader(source))
    confirmed = ref['valid'] and np.isfinite(ref['right_minus_left_deg'])
    stream, candidates = [], []
    for i,p in enumerate(peaks):
        pk, side = p['peak_time_ms'], -p['physical_peak_side']
        stream.append((pk,0,line('P',[-side,pk,p['peak_amplitude_deg'],int(p['pending_command_matched'])])))
        z, w = zeros.get(pk), mains.get(pk)
        if not z or not w: continue
        t, rpm = w['time_ms'], z['pre_input_wheel_speed_rpm']
        if rpm is not None and (w['executed'] or w['coast']):
            stream.append((t,2,line('U',[side,t,rpm,w['requested_ms']])))
        # Score historically issued ordinary commands; the completion of the
        # current action and its ensuing peak never enter the controller input.
        ci, gi = bisect_right(ends,t)-1, bisect_right(ticks,t)-1
        slot = w['periodic_foot_packet']
        if i < 2 or min(ci,gi) < 0 or not w['executed'] or w['side']!=side or rpm is None: continue
        cycle = cycles[ci]
        packet = packets[slot-1] if 0<slot<=len(packets) else None
        sensor_ok = (confirmed and w['fore_aft_allowed'] and not z['side_mismatch_diagnostic'] and imu[gi][1] and
            0 <= t*1000-((imu[gi][2]-epoch)&0xffffffff) <= 10000 and packet and
            packet['left_sequence']==packet['right_sequence'] and int(packet['left_sequence']) and
            all(packet[k] and math.isfinite(float(packet[k])) for k in
                ('left_est_deg','right_est_deg','left_observed_deg','right_observed_deg')) and
            0 <= t*1000-int(packet['publish_us']) <= 25000 and
            0 <= t*1000-int(packet['publish_us'])+int(packet['left_age_us']) <= 75000)
        own, other = sample(i-2,t), sample(i-3,t)
        latest_left = sample(i-1,t,partial=True) if side<0 else None
        if cycle['reason'] not in reasons: continue
        opposite = mains.get(peaks[i-1]['peak_time_ms'])
        previous_zero = zeros.get(peaks[i-2]['peak_time_ms'])
        if not opposite or not previous_zero: continue
        spent = sum(r['actual_elapsed_ms'] for r in records if r['peak_ms']==opposite['peak_ms'] and r['executed'])
        stage = stage_at.get(z['zero_cross_time_ms'],z['startup_target_deg'])
        timing = min(80,max(0,peaks[i-1]['peak_time_ms']-previous_zero['zero_cross_time_ms']-30))
        fields = [side,t,rpm,z['zero_cross_abs_rate_dps'],z['detector_angle_after_deg'],stage,
                  p['peak_amplitude_deg'],peaks[i-1]['peak_amplitude_deg'],z['aligned_initial_current_mA'],
                  z['predicted_current_goal_mA'],z['predicted_current_rise_tau_s'],w['arrival_bias_j'] or 0]
        reach = cycle['right_deg']-cycle['left_deg']-ref['right_minus_left_deg']
        phase = [cycle['start_ms'],cycle['end_ms'],reasons.index(cycle['reason']),cycle['weak_side'],
                 cycle['turn_sign'],reach,cycle['left_swing_deg'],cycle['right_swing_deg']]
        old_work = w['output_work_pred_j']*1e6
        borrow = side==1 and p['pending_command_matched'] and opposite['executed']
        limits = [opposite['time_ms'],spent,w['envelope_before_ms'],timing,int(borrow),w['guarded_ms'],old_work,
                  int(bool(sensor_ok and own and own[4] < pk))]
        gated=stages is not None
        inherited=[max(0,min(80,w['guarded_ms']+base_at.get(t,0))),int(stages['normal_start'])] if gated else []
        stream.append((t,1,line('G' if gated else 'F',fields+limits+phase+list(latest_left or [-999,0])+
                                inherited+(own or [0]*9)+(other or [0]*9))))
        candidates.append(dict(ms=t,side=side,archived_ms=w['guarded_ms'],archived_uJ=old_work,
                               previous_excursion_deg=own[5] if own else None,
                               received_left_lower_bound_deg=latest_left[0] if latest_left else None))
        if gated:
            candidates[-1].update(stage_deg=stage,preceding_peak_deg=p['peak_amplitude_deg'],
                                  same_side_peak_deg=peaks[i-1]['peak_amplitude_deg'],entry_dps=z['zero_cross_abs_rate_dps'],
                                  preceding_foot_deg=other[5] if other else None,
                                  previous_entry_dps=own[6] if own else None,
                                  previous_work_uJ=own[7]*1e6 if own else None,
                                  previous_command_ms=own[0] if own else None,
                                  preceding_foot_end_ms=other[4] if other else None,
                                  inherited_width_ms=inherited[0])

    selected = []
    rows = {r['ms']:r for r in candidates}
    for response in evaluate(exe,[msg for _,_,msg in sorted(stream)]):
        t,choice,b,base,width,work,target,body,limit,credit,available = map(float,response.split())
        r = rows[int(t)]
        selected.append(dict(**r,applied=choice in (1,5),choice=int(choice),base_ms=int(b),base_uJ=base,selected_ms=int(width),
            selected_uJ=work if math.isfinite(work) else None,target_uJ=target if choice else None,target_body_deg=body if choice else None,
            available_ms=int(available),time_credit_ms=int(credit),effective_cap_ms=int(limit)))
    return dict(run=run,scope='Recorded physical ZERO commands; observed motion fixed; propagate preceding issued time only.',
                selection='Causal camera and IMU checks. Choices 0 inherited, 1 stride model, 2 keep weak left, 3 keep existing right, 4 missing left recovery.',
                fallback='Uses the archived alternative clipped to the new adjacent time allowance. Future body and contact remain unmodeled.',
                events=selected)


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
    comparisons.add_argument('--right-transfer',action='store_true',
                   help='Replay the right-work reduction and following left allowance on pre-phase3 recorded states')
    comparisons.add_argument('--stride-work',action='store_true',help='Replay bilateral stride-work commands on phase3 logs')
    comparisons.add_argument('--startup-stage',action='store_true',
                             help='Compare staged pitch-walking targets with original measured peaks and command admissions')
    comparisons.add_argument('--stage-work',action='store_true',
                             help='Replay stage/stride work holding other corrections fixed at their recorded contribution')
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
            if args.startup_stage:
                result={str(folder):startup_stage_replay(folder,exe) for folder in args.decoded}
            elif args.stage_work:
                result={}
                for folder in args.decoded:
                    stages=startup_stage_replay(folder,exe)
                    row=stride_work_replay(folder,exe,stages)
                    row['fallback']='Archived width plus the common-selector width difference; other adjustments held fixed.'
                    row['selection']+=' Choice 5 preserves measured return work.'
                    result[str(folder)]=row
            else:
                result={str(folder):stride_work_replay(folder,exe) if args.stride_work else
                        replay(folder,exe,args.left_arrival,args.right_transfer) for folder in args.decoded}
    content=json.dumps(result,indent=2,allow_nan=False)+'\n'
    if args.output: args.output.write_text(content,encoding='utf8')
    else: print(content,end='')


if __name__=='__main__':
    main()
