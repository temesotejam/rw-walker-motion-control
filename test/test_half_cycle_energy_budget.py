"""Native v18 return-aid/main budget and explicit return-energy selection tests.

These verify software accounting and empirical model use, not physical walking.
"""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CPP = r'''
#include "walking/wheel_input.h"
#include <cassert>
#include <iostream>
namespace b=half_cycle_energy_budget;
bool close(float a,float c){return std::fabs(a-c)<1e-9f;}
walking_return_energy::Input input(){
 walking_return_energy::Input in;in.side=-1;in.rate_dps=15;in.body_angle_deg=9.4f;
 in.target_deg=8;in.previous_peak_deg=10.6f;in.same_side_peak_deg=7;
 in.initial_current_ma=-25;in.goal_current_ma=328;in.return_work_j=.0001f;return in;
}
int main(){
 {b::Ledger l;assert(!l.allowAid(0) && !l.allowMain(900) && l.cap(900,80)==0);
  assert(!l.sourcePeak(0));assert(!l.accepted(b::Kind::Main,0));assert(!l.complete(1));
  assert(l.sourcePeak(900));assert(l.remaining()==80 && l.allowAid(900) && l.allowMain(900));
  assert(l.cap(900,100)==80 && l.cap(901,80)==0 && l.cap(900,17)==17);
  // A rejected candidate or failed transport does not call accepted().
  assert(!l.accepted(b::Kind::ReturnAid,0));assert(!l.accepted(b::Kind::ReturnAid,81));
  assert(!l.accepted(static_cast<b::Kind>(9),1));assert(l.remaining()==80 && !l.aidUsed());
  assert(l.accepted(b::Kind::ReturnAid,43));assert(l.aidUsed() && !l.mainUsed() && l.active());
  assert(l.reservedMs()==43 && l.spentMs()==0 && l.remaining()==37);
  assert(!l.allowAid(900) && !l.allowMain(900));assert(l.sourcePeak(900));
  assert(!l.sourcePeak(901) && !l.accepted(b::Kind::Main,1));
  assert(l.complete(44));assert(l.spentMs()==44 && l.remaining()==36 && !l.active());
  assert(!l.complete(44));assert(!l.allowAid(900) && l.allowMain(900));
  assert(!l.sourcePeak(899));assert(!l.accepted(b::Kind::Main,37));
  assert(l.accepted(b::Kind::Main,36));assert(l.mainUsed() && l.remaining()==0);
  assert(l.complete(37));assert(l.spentMs()==81 && l.remaining()==0);
  assert(!l.allowAid(900) && !l.allowMain(900));assert(l.sourcePeak(901));
  assert(l.remaining()==80 && !l.aidUsed() && !l.mainUsed());}
 // Check every accepted aid width, a shortened output and a one-ms late stop.
 for(unsigned width=1;width<=80;++width)for(unsigned elapsed:{0u,width-1,width,width+1}){
  b::Ledger l;assert(l.sourcePeak(1000));assert(l.accepted(b::Kind::ReturnAid,width));
  assert(l.remaining()==80-width);assert(l.complete(elapsed));
  const unsigned rem=elapsed>=80?0:80-elapsed;assert(l.remaining()==rem);
  assert(l.allowMain(1000) && !l.allowAid(1000));
  assert(!l.accepted(b::Kind::ReturnAid,1));
  if(rem){assert(!l.accepted(b::Kind::Main,rem+1));assert(l.accepted(b::Kind::Main,rem));
   assert(l.complete(rem));assert(l.remaining()==0 && l.spentMs()==elapsed+rem);}
  else {assert(l.accepted(b::Kind::Main,0));assert(!l.active() && !l.complete(0));}
  assert(!l.allowMain(1000) && !l.allowAid(1000));}
 {b::Ledger l;assert(l.sourcePeak(100));assert(l.accepted(b::Kind::Main,0));
  assert(l.mainUsed() && !l.aidUsed() && l.remaining()==80 && !l.active());
  assert(!l.accepted(b::Kind::ReturnAid,1) && !l.accepted(b::Kind::Main,1));
  l.reset();assert(l.peakMs()==0 && !l.aidUsed() && !l.mainUsed());}
 {b::Ledger l;assert(l.sourcePeak(100));assert(l.accepted(b::Kind::ReturnAid,20));
  assert(l.complete(UINT32_MAX));assert(l.remaining()==0 && l.spentMs()==UINT32_MAX);
  assert(!l.accepted(b::Kind::Main,1));assert(l.accepted(b::Kind::Main,0));}
 lateral_energy::Geometry g;lateral_energy::CurrentTable table;assert(table.prepare(.031652216f));
 // Only a matched, alternating negative-going main can leave time for the positive ZERO.
 // The next half repays measured time even when the stop request was one ms late.
 for(bool matched:{false,true}){
  b::Ledger l;assert(l.sourcePeak(100,1));assert(l.accepted(b::Kind::Main,64));assert(l.complete(64));
  assert(l.sourcePeak(500,-1,matched));assert(l.mainCredit()==(matched?16:0));
  assert(l.accepted(b::Kind::ReturnAid,40));assert(l.complete(40));assert(l.remaining()==40);
  assert(!l.accepted(b::Kind::PostAid,50,16));
  assert(l.accepted(b::Kind::Main,56,16)==matched);
  if(matched){
    assert(l.complete(57));assert(l.spentMs()==97);
    assert(l.sourcePeak(900,1,true));assert(!l.mainCredit() && l.remaining()==63);
    assert(!l.accepted(b::Kind::Main,64) && l.accepted(b::Kind::Main,63));
  }
 }
 auto in=input();const auto aid=b::decideReturnAid(g,table,in);
 // Transfer only real unspent milliseconds after a matched adjacent half.
 {b::Ledger l;assert(l.sourcePeak(100,1));assert(l.accepted(b::Kind::Main,18));assert(l.complete(19));
  assert(l.sourcePeak(500,-1,true));assert(l.mainCredit()==20 && l.measuredFootCredit()==61);
  assert(l.accepted(b::Kind::ReturnAid,61));assert(l.complete(61));
  assert(!l.accepted(b::Kind::Main,81,61) && !l.accepted(b::Kind::Main,80,62));
  assert(l.accepted(b::Kind::Main,80,61));assert(l.complete(80));
  assert(l.sourcePeak(900,1,true) && l.remaining()==19 && l.measuredFootCredit()==0);}
 assert(aid.valid && !aid.coast && aid.extrapolated && aid.width_ms>15);
 assert(aid.available_j==0 && close(aid.request_j,in.return_work_j));
 assert(aid.predicted_work_j+1e-9f>=aid.request_j && close(aid.predicted_arrival_j,aid.predicted_work_j));
 // At exact equality, one more millisecond would lengthen the selected pulse.
 {auto x=in;
  const uint16_t width=20;
  const float q=lateral_energy::charge(table,width,x.initial_current_ma,x.goal_current_ma);
  x.return_work_j=lateral_energy::work(lateral_energy::coefficients(x.side),
                                       x.rate_dps*lateral_energy::kRadPerDeg,q);
  assert(b::decideReturnAid(g,table,x).width_ms==width);
  assert(b::evaluateReturnAidWidth(g,table,x,width).valid);
  assert(!b::evaluateReturnAidWidth(g,table,x,width+1).valid);
  x.return_work_j=std::nextafter(x.return_work_j,INFINITY);
  assert(b::decideReturnAid(g,table,x).width_ms==width+1);
  assert(b::evaluateReturnAidWidth(g,table,x,width+1).valid);}
 // Nominal U at the current angle and peak feedback never fund a return aid.
 for(float angle:{-12.f,0.f,1.f,9.4f,12.f})for(float bias:{-.0002f,0.f,.0002f}){
  auto x=in;x.body_angle_deg=angle;x.arrival_bias_j=bias;x.same_side_peak_deg=1;
  const auto a=b::decideReturnAid(g,table,x);assert(a.valid);
  assert(a.width_ms==aid.width_ms && close(a.request_j,aid.request_j));}
 for(int side:{-1,1})for(float i0:{-500.f,-25.f,0.f,100.f})for(unsigned cap=1;cap<=80;++cap){
  auto x=in;x.side=side;x.initial_current_ma=i0;x.cap_ms=cap;
  const auto a=b::decideReturnAid(g,table,x);
  if(!a.valid)continue;
  assert(a.width_ms>0 && a.width_ms<=cap);
  assert(close(a.request_j,in.return_work_j) && a.available_j==0);
  if(!a.saturated && a.width_ms>1){const auto shorter=b::evaluateReturnAidWidth(g,table,x,a.width_ms-1);
   assert(!shorter.valid || shorter.predicted_work_j<a.request_j);}
  const auto blocked=b::evaluateReturnAidWidth(g,table,x,0);assert(!blocked.valid);
  assert(!b::evaluateReturnAidWidth(g,table,x,a.width_ms+1).valid);
  assert(!b::evaluateReturnAidWidth(g,table,x,UINT16_MAX).valid);
 }
 {auto x=in;x.cap_ms=15;const auto short_aid=b::decideReturnAid(g,table,x);
  assert(short_aid.valid && short_aid.saturated && short_aid.unmet_j>0 && short_aid.width_ms==15);}
 for(float invalid:{0.f,-.0001f,NAN,INFINITY}){
  auto x=in;x.return_work_j=invalid;assert(!b::decideReturnAid(g,table,x).valid);}
 for(unsigned invalid_cap:{0u,81u,65535u}){
  auto x=in;x.cap_ms=invalid_cap;assert(!b::decideReturnAid(g,table,x).valid);}
 {auto x=in;x.return_work_j=1;auto limited=b::decideReturnAid(g,table,x);
  assert(limited.valid && close(limited.request_j,.5f*limited.target_j));}
 // Residual current retains its sign. Splitting the software allowance does
 // not create a second charge credit or turn reverse net Q into positive W.
 {energy_pulse_completion::Input x;x.side=-1;x.rate_dps=in.rate_dps;
  x.initial_current_ma=-150;x.goal_current_ma=328;x.tau_s=table.tau;
  x.available_j=0;x.request_j=.0001f;x.planned_ms=43;x.actual_elapsed_ms=17;
  const auto c=energy_pulse_completion::evaluate(x);
  assert(c.valid && c.q_mas<0 && !c.work_valid && std::isnan(c.work_j));
  assert(c.current_end_ma>0);}
 // Single walking work scale on both sides, for ordinary pulses, guarded
 // widths, approach aid and its actual-duration completion.
 {walking_return_energy::ArrivalFeedback history;
  const float target=.0005f,coast=.0002f,nominal=.0001f;
  history.observePulse(1,1000,.00055f,coast,nominal,target);
  assert(close(history.pulseResidual(1,1010),.00015f));
  assert(history.pulseResidual(-1,1010)==0 && history.pulseResidual(1,999)==0);
  assert(close(history.pulseResidual(1,4000),.00015f) && history.pulseResidual(1,4001)==0);
  history.observePulse(1,2000,.00005f,coast,.1f*target,target); // tiny pulse cannot overwrite
  history.observePulse(1,999,.00005f,coast,nominal,target); // late/doubled sample
  assert(close(history.pulseResidual(1,2001),.00015f));
  history.observePulse(-1,2100,.00005f,coast,nominal,target);
  assert(close(history.pulseResidual(-1,2101),-.00015f));
  history.observePulse(1,2100,.00032f,coast,nominal,target);
  assert(history.pulseResidual(1,2100)==0); // the last eligible matched pulse replaces the old error
  history.reset();assert(history.pulseResidual(-1,2101)==0);}
 for(int side:{-1,1}) {
  auto x=in;x.event_energy=true;x.side=side;x.body_angle_deg=0;x.rate_dps=25;
  x.initial_current_ma=0;x.target_deg=8;
  x.previous_peak_deg=NAN;x.same_side_peak_deg=20;x.arrival_bias_j=.01f;x.extra_energy_j=.01f;
  const auto main=walking_return_energy::decide(g,table,x);
  assert(main.valid && main.peak_correction_j==0 && main.extra_energy_j==0);
  const auto fit=lateral_energy::workCoefficients(side,true);
  for(float residual:{-.0004f,-.00001f,0.f,.00001f,.0004f}) {
   for(float target:{3.f,4.5f,6.f,8.f}) {
    auto corrected=x;corrected.pulse_residual_j=residual;corrected.target_deg=target;
    const auto pick=walking_return_energy::decide(g,table,corrected);
    assert(pick.valid);
    unsigned expected=0;
    for(;expected<corrected.cap_ms;++expected){
     const auto q=lateral_energy::charge(table,expected,0,corrected.goal_current_ma);
     const float raw=lateral_energy::work(fit,corrected.rate_dps*lateral_energy::kRadPerDeg,q);
     if(raw+std::fmin(.5f*raw,std::fmax(-.5f*raw,residual))>=pick.request_j)break;
    }
    assert(pick.width_ms==expected);
    if(!expected)assert(pick.predicted_work_j==0 && close(pick.predicted_arrival_j,pick.available_j));
    for(unsigned ms=1;ms<=expected;++ms){
     const auto at=walking_return_energy::evaluateWidth(g,table,corrected,ms);assert(at.valid);
     const float raw=lateral_energy::work(fit,corrected.rate_dps*lateral_energy::kRadPerDeg,at.q_mas);
     const float effective=raw+std::fmin(.5f*raw,std::fmax(-.5f*raw,residual));
     assert(close(at.predicted_work_j,effective));
     energy_pulse_completion::Input p;p.side=side;p.event_energy=true;p.pulse_residual_j=residual;
     p.goal_current_ma=corrected.goal_current_ma;p.initial_current_ma=0;p.rate_dps=corrected.rate_dps;
     p.tau_s=table.tau;p.actual_elapsed_ms=ms;p.planned_ms=expected;
     p.available_j=at.available_j;p.request_j=at.request_j;
     const auto ended=energy_pulse_completion::evaluate(p);
     assert(ended.work_valid && close(ended.arrival_j,at.predicted_arrival_j) && close(ended.unmet_j,at.unmet_j));
    }
   }
  }
  for(float rate:{7.822225571f,44.548332214f}) {
   auto edge=x;edge.rate_dps=rate;
   assert(walking_return_energy::decide(g,table,edge).work_rate_supported);
   edge.rate_dps=std::nextafter(rate,rate<10.f?0.f:INFINITY);
   assert(!walking_return_energy::decide(g,table,edge).work_rate_supported);
  }
  for(float q:{.352383703f,17.34774971f}) {
   assert(lateral_energy::chargeSupported(fit,q,true));
   assert(!lateral_energy::chargeSupported(fit,std::nextafter(q,q<1.f?0.f:INFINITY),true));
  }
  assert(close(main.available_j,main.potential_j+main.effective_kinetic_j+main.fitted_offset_j));
  assert(close(main.request_j,std::fmax(0.f,main.target_j-main.available_j)));
  for(unsigned width=1;width<=main.width_ms;++width) {
   const auto guarded=walking_return_energy::evaluateWidth(g,table,x,width);
   const float q=lateral_energy::charge(table,width,0,x.goal_current_ma);
   const float w=.0342528834f*x.rate_dps*lateral_energy::kRadPerDeg*q*.001f;
   assert(guarded.valid && close(guarded.predicted_work_j,w));
   assert(close(guarded.predicted_arrival_j,guarded.available_j+w));
   assert(close(guarded.unmet_j,std::fmax(0.f,guarded.request_j-w)));
   if (width<main.width_ms) assert(w<main.request_j);
   energy_pulse_completion::Input e;e.side=side;e.rate_dps=x.rate_dps;
   e.event_energy=true;e.initial_current_ma=0;e.goal_current_ma=x.goal_current_ma;
   e.tau_s=table.tau;e.available_j=guarded.available_j;e.request_j=guarded.request_j;
   e.planned_ms=width;e.actual_elapsed_ms=width;
   const auto done=energy_pulse_completion::evaluate(e);
   assert(done.work_valid && close(done.work_j,w) && close(done.unmet_j,guarded.unmet_j));
  }
  x.body_angle_deg=-side*1.f;x.return_work_j=.0001f;
  const auto a=b::decideReturnAid(g,table,x);
  assert(a.valid && close(a.request_j,x.return_work_j));
  assert(close(a.predicted_work_j,.0342528834f*x.rate_dps*lateral_energy::kRadPerDeg*a.q_mas*.001f));
  // A cold-start approach with no history receives a share of the time; the
  // later main also keeps a positive share when the envelope is too small.
  x.cap_ms=20;
  const auto shared=b::eventAidAllocation(g,table,x,40);
  assert(shared.aid_cap_ms==10 && shared.main_reserve_ms==10); // coast reaches ZERO
  assert(shared.aid_cap_ms+shared.main_reserve_ms==x.cap_ms);
  x.cap_ms=1;
  const auto tiny=b::eventAidAllocation(g,table,x,40);
  assert(tiny.aid_cap_ms==0 && tiny.main_reserve_ms==1);
  x.cap_ms=20;x.return_work_j=main.target_j;
  const auto limited=b::evaluateReturnAidWidth(g,table,x,10);
  assert(limited.valid && limited.saturated && close(limited.request_j,x.return_work_j));
  assert(close(limited.unmet_j,x.return_work_j-limited.predicted_work_j));
  energy_pulse_completion::Input actual;actual.side=side;actual.rate_dps=x.rate_dps;
  actual.initial_current_ma=0;actual.goal_current_ma=x.goal_current_ma;actual.tau_s=table.tau;
  actual.available_j=0;actual.request_j=x.return_work_j;actual.planned_ms=10;actual.actual_elapsed_ms=8;
  actual.event_energy=true;
  const auto short_stop=energy_pulse_completion::evaluate(actual);
  assert(short_stop.work_valid && short_stop.unmet_j>limited.unmet_j);
  assert(close(short_stop.unmet_j,x.return_work_j-short_stop.work_j));
  x.target_deg=2;x.rate_dps=32;x.return_work_j=.00001f;x.cap_ms=80;
  const auto ample=b::eventAidAllocation(g,table,x,15);
  assert(ample.aid_cap_ms==b::decideReturnAid(g,table,x).width_ms && ample.main_reserve_ms==0);
  assert(ample.aid_cap_ms+ample.main_reserve_ms<x.cap_ms);
  // Terminal approach snapshots from runs 64352791 and 72996579.
  // Both were rightward. Also exercise the mirrored sign and its own J scale.
  for(int run:{0,1}) {
   auto terminal=x;
   terminal.cap_ms=80;terminal.body_angle_deg=-side*(run?8.510f:7.430f);
   terminal.rate_dps=run?20.232f:15.570f;
   terminal.goal_current_ma=run?339.51f:342.72f;
   terminal.initial_current_ma=run?-7.714083f:-10.136116f;
   terminal.target_deg=lateral_energy::angle(g,.000733424f);
   terminal.return_work_j=run?.000378733f:.000379538f;
   const float distance=run?1.03f:.57f;
   const float loss=terminal.rate_dps*terminal.rate_dps/(2.f*distance);
   const uint16_t live_cap=run?80:68;
   const auto moment=b::eventAidAllocation(g,table,terminal,loss,live_cap);
   const uint16_t expected_aid=run?(side>0?79:78):68;
   assert(moment.aid_cap_ms==expected_aid && moment.main_reserve_ms==80-expected_aid);
   auto with_cap=terminal;with_cap.cap_ms=moment.aid_cap_ms;
   const auto sent=b::decideReturnAid(g,table,with_cap);
   const auto proportional=b::evaluateReturnAidWidth(g,table,terminal,40);
   assert(sent.valid && proportional.valid && sent.predicted_work_j>proportional.predicted_work_j && sent.unmet_j>0);
   assert(b::eventAidAllocation(g,table,terminal,loss,0).aid_cap_ms==0);
   terminal.cap_ms=1;terminal.initial_current_ma=0;
   const auto last=b::eventAidAllocation(g,table,terminal,loss,live_cap);
   assert(last.aid_cap_ms==0 && last.main_reserve_ms==1);
   terminal.rate_dps=0;
   assert(b::eventAidAllocation(g,table,terminal,loss,live_cap).aid_cap_ms==0);
   terminal.rate_dps=1;terminal.goal_current_ma=0;
   assert(!b::decideReturnAid(g,table,terminal).valid);
  }
 }
 // 36604545: the real receiving-arc request at 18.639 s. Reserving for
 // a central crossing that never came had left 34.165 microjoules unmet.
 {
   auto x=input();x.event_energy=true;x.side=1;x.body_angle_deg=-8.3156f;x.rate_dps=16.455f;
   x.previous_peak_deg=9.79153f;x.same_side_peak_deg=2.75805f;
   x.initial_current_ma=-8.1383f;x.goal_current_ma=325.2983f;x.cap_ms=80;x.return_work_j=160.058e-6f;
   const float loss=89.1666f;
   wheel_cycle_guard::Controller wheel;wheel.limit(-1,571.27f,true,18306,79);
   auto allocation=[&](uint16_t reversal,float rpm){
     return b::eventAidAllocation(g,table,x,loss,reversal,&wheel,rpm,18639);
   };
   const auto base=b::eventAidAllocation(g,table,x,loss,80);
   assert(base.aid_cap_ms==68 && base.main_reserve_ms==12);
   assert(allocation(80,-292.21f).aid_cap_ms==80 && allocation(80,-292.21f).main_reserve_ms==0);
   const auto actual=b::evaluateReturnAidWidth(g,table,x,80);
   assert(actual.valid && actual.charge_supported && actual.predicted_work_j>=x.return_work_j);
   assert(b::evaluateReturnAidWidth(g,table,x,79).predicted_work_j<x.return_work_j);
   // Preserving the independent wheel/reversal caps is more important than
   // spending the remaining 12 ms on a pulse that still cannot cover the need.
   assert(allocation(79,-292.21f).aid_cap_ms==68 && allocation(80,340.f).aid_cap_ms==68);
   x.cap_ms=79;assert(allocation(80,-292.21f).aid_cap_ms==b::eventAidAllocation(g,table,x,loss,80).aid_cap_ms);
   x.cap_ms=80;x.goal_current_ma=500;x.return_work_j=222.e-6f;
   const auto unsupported=b::decideReturnAid(g,table,x);
   assert(unsupported.predicted_work_j>=x.return_work_j && !unsupported.charge_supported);
   assert(allocation(80,-292.21f).aid_cap_ms==b::eventAidAllocation(g,table,x,loss,80).aid_cap_ms);
   x.goal_current_ma=325.2983f;x.return_work_j=160.058e-6f;
   x.cap_ms=80;x.body_angle_deg=-7.99f;
   assert(allocation(80,-292.21f).aid_cap_ms==b::eventAidAllocation(g,table,x,loss,80).aid_cap_ms);
   // 162737083: covering its smaller shortfall still reserves 15 ms.
   x.body_angle_deg=-8.22645f;x.rate_dps=18.2747f;x.previous_peak_deg=9.69507f;x.same_side_peak_deg=2.76011f;
   x.initial_current_ma=-9.7016f;x.goal_current_ma=346.3784f;x.return_work_j=135.71e-6f;
   const auto room=b::eventAidAllocation(g,table,x,81.30194f,80,&wheel,-328.27f,18639);
   assert(room.aid_cap_ms==65 && room.main_reserve_ms==15);
   x.target_deg=4.5f;
   assert(allocation(80,-328.27f).aid_cap_ms==b::eventAidAllocation(g,table,x,loss,80).aid_cap_ms);
 }
 std::cout<<"half-cycle budget, signed pulse work, event allocation and actual completion PASS\n";
}
'''

with tempfile.TemporaryDirectory(prefix='half_cycle_energy_budget_') as folder:
    temp = Path(folder)
    source = temp / 'test.cpp'
    source.write_text(CPP, encoding='utf8')
    exe = temp / 'test.exe'
    subprocess.run(['g++', '-std=c++11', '-O2', '-Wall', '-Wextra', '-Werror',
                    '-I' + str(ROOT / 'src'), str(source), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
