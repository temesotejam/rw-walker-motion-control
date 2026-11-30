"""Exercise the startup A/B, first peak, settled restart and signed pulse-stop paths."""
from pathlib import Path
import csv
import json
import subprocess
import tempfile
import _project
from convert_rwlog_to_csv import write_walking_restart

ROOT = Path(__file__).resolve().parents[1]
runner = (ROOT / "src/experiment_runner.cpp").read_text(encoding="utf-8")


def method(start, following):
    return runner[runner.index(start):runner.index(following, runner.index(start) + len(start))]


PREFIX = r'''
#define WALKING_RECOVERY_V6 1
#define SUPPORT_TRANSFER_V39 1
#define PULSE_LIFECYCLE_FIX 1
#define EARLY_ENERGY_MAIN 1
#define WALKING_ADMISSION_V19 1
#include "walking/wheel_input.h"
#define SUPPORT_TRANSFER_STALL_V3 1
#include "periodic_foot_state.h"
#include "control_setup/run_settings.h"
#include "models/peak_error_adaptation.h"
#include <cstdio>
#include <cstdlib>
using std::isfinite;
#define CHECK(x) do{if(!(x)){std::fprintf(stderr,"check failed at line %d: %s\n",__LINE__,#x);std::exit(1);}}while(0)
static uint32_t clock_ms=0;
uint32_t millis(){return clock_ms;} uint32_t micros(){return clock_ms*1000;}
uint64_t esp_timer_get_time(){return micros();}
enum class ExperimentState {RUNNING_BATCH_SWEEP,FINISHED,ESTOP,READY,START_SYNC,END_SYNC};
enum class EnergyControlAutonomousPhase {IDLE,ENERGY_CONTROL,HOLD,STRONG_START_KICK,WAIT_FIRST_PEAK,STOP};
enum class EnergyControlAutonomousHalfCycleState {WAIT_ZERO_CROSS,PULSE_ACTIVE,WAIT_PEAK};
namespace Config {
constexpr int WALKING_TARGET8_MAX_PULSE_MS=150,ENERGY_CONTROL_AUTONOMOUS_MAX_PULSE_MS=100;
constexpr int WALKING_TARGET8_MAX_CURRENT_MA=1200;
constexpr float MODEL_VBAT_REFERENCE_V=7.5f;
/* STARTUP_CONFIG */
}
struct PsramLogger {
 struct EnergyControlAutonomousZeroCrossEvent {
   int event_kind=0,phase=0,q_command_direction=0,physical_next_peak_side=0,reason=0;
   int command_current_mA=0,vbat_mV=0,pulse_width_ms=0,zero_cross_time_ms=0,pulse_start_ms=0,pulse_end_ms=0;
   float target_peak_deg=0;bool output_executed=false,valid=false;
 } last_kick;
 bool reverse_start_=false;int16_t run_current_mA_=300;
 /* STARTUP_POLARITY */
 bool energyControlAutonomousEventCapacityReached()const{return false;}
 void markEnergyControlAutonomousEventOverflow(){}
 void addEnergyControlAutonomousZeroCrossEvent(const EnergyControlAutonomousZeroCrossEvent& event){last_kick=event;}
};
struct Telemetry {
 bool current_valid=true,speed_valid=true;uint32_t current_sample_time_us=0,speed_sample_time_us=0;
 float speed_rpm=0;int consecutive_errors=0,error_raw=0,requested_current_mA=0,applied_current_mA=0,battery_mV=7540,actual_current_mA=0;
};
struct Bus {
 Telemetry tel;int writes=0,stops=0,command=0;bool ack=true;
 Telemetry telemetrySnapshot()const{return tel;}bool ok()const{return true;}
 bool setCurrentMa(int v){++writes;command=v;return ack;}void stop(){++stops;command=0;}
};
struct Imu{bool healthy=true;bool acquisitionHealthy()const{return healthy;}bool stale(uint32_t)const{return !healthy;}};
class ExperimentRunner {
 public:
 struct Status {
   ExperimentState state=ExperimentState::RUNNING_BATCH_SWEEP;bool emergency_stop=false,pulse_active=false;
   uint16_t pulse_width_ms_setting=0,input_interval_ms=0;int pulse_direction=0,pulse_id=0,motor_cmd_mA=0;
   int current_mA_setting=0,beta_model_vbat_mV=7540,roller_actual_current_mA=0;
   int roller_battery_mV=7540;float current_audit_q_target_mA_s=0,current_audit_q_pred_mA_s=0;
   const char* last_error="";
 }status_;
 Bus bus;Imu sensor;Bus* roller_=&bus;Imu* imu_=&sensor;
 PsramLogger logger;PsramLogger* logger_=&logger;
 int16_t energy_control_autonomous_input_current_mA_=300;int8_t energy_control_autonomous_pending_next_side_=0;
 bool event_energy=true;
 /* PEAK_TRACKER_STATE */
 int observed_peak=0;
 bool recordEnergyControlAutonomousPeak(uint32_t,int8_t side,float,float){observed_peak=side;return true;}
 EnergyControlAutonomousPhase energy_control_autonomous_phase_=EnergyControlAutonomousPhase::ENERGY_CONTROL;
 EnergyControlAutonomousHalfCycleState energy_control_autonomous_half_cycle_state_=EnergyControlAutonomousHalfCycleState::WAIT_ZERO_CROSS;
 bool energy_control_autonomous_mode_=true,energy_control_autonomous_last_peak_valid_=true;
 float energy_control_autonomous_target_peak_deg_=8;
 bool optional_early_event_=false,optional_early_write_uncertain_=false;
 bool energy_control_autonomous_pulse_authorized_=false,energy_control_autonomous_pending_peak_=false;
 bool walking_return_pending_=false,work_positive_pending_=false,work_negative_pending_=false,work_walking_pending_=false,work_walking_low_pending_=false;
 float energy_control_autonomous_pending_model_energy_j=NAN,energy_control_autonomous_pending_model_energy_j_=NAN;
 bool q_ident_pulse_authorized_=false,energy_control_v0_pulse_authorized_=false,zero_cross_mode_=true;
 int walking_energy_stop_reason_=2;float walking_pulse_start_i0_ma_=0,walking_pulse_goal_ma_=0,walking_pulse_tau_s_=0;
 float predicted_signed_current_end_mA_=0;uint32_t predicted_current_end_ms_=0,active_pulse_start_ms_=0,active_pulse_start_test_ms_=0;
 uint32_t run_start_ms_=0,last_pulse_end_ms_=0,next_pulse_start_test_ms_=0;
 settled_walking_restart::Detector walking_restart_;wheel_cycle_guard::Controller wheel_cycle_guard_;
 settled_walking_restart::InwardReentry walking_reentry_;float walking_reentry_deceleration_=0;
 int8_t energy_control_autonomous_last_peak_side_=-1;uint32_t energy_control_autonomous_last_peak_ms_=1050;
 bool isEventEnergyProfile() const{return event_energy;}
 struct {void reset(){}}walking_arrival_feedback_;
 periodic_foot::Packet periodic_foot_packet_;uint32_t walking_restart_checked_packet_=0;
 struct {float angle_deg=1,rate_dps=0;} walking_fore_aft_last_;
 struct {uint16_t timingCap(int,uint32_t,uint16_t n){return n;}} tilt_priority_;
 lateral_energy::CurrentTable walking_energy_current_;bool allow=true,foot_fresh=true,old_epoch=false;
 ExperimentRunner(){walking_energy_current_.prepare(.035f);}
 bool wheelWorkMode()const{return true;}bool walkingForeAftAllowsOutput()const{return allow;}
 uint32_t measurementTotalDurationMs()const{return 30000;}
 float predictCurrentGoalMa(int,float)const{return 325;}float predictRiseTauS(int)const{return .035f;}
 void updatePulseModelPrediction(){} template<class... T>void startTimingProbe(T...){}
 void resetEnergyControlAutonomousPeakTracker(bool);
 void updateEnergyControlAutonomousPeakTracker(uint32_t,float,float);
 void beginEnergyControlAutonomousStartKick(uint32_t);
 bool beginEnergyControlAutonomousStartKickPulse(uint32_t,int8_t);
 void finishWalkingEnergyPulse(uint32_t,int){}
 void stopMotor();void stopActivePulse(uint32_t);void updateEnergyControlAutonomousPulse(uint32_t);
 bool beginEnergyControlAutonomousPulse(uint32_t,uint32_t,int8_t,uint16_t,int16_t);
 bool serviceWalkingRestart(uint32_t,uint32_t,float,float,float);
 bool tick(uint32_t t,float b,float a,float rate){
   clock_ms=t;bus.tel.current_sample_time_us=bus.tel.speed_sample_time_us=micros();
   auto& p=periodic_foot_packet_;p.count=t;p.epoch_us=old_epoch?500000:100;p.published_us=micros();
   p.left.sequence=p.right.sequence=1;p.left.image_us=p.right.image_us=foot_fresh?micros()-20000:100;
   p.left.measured=p.right.measured=p.left.estimated=p.right.estimated=2;
   return serviceWalkingRestart(t,micros(),b,a,rate);
 }
 void seed(int side){tick(995,-side,-side,side*22.f);tick(1000,-.1f*side,.1f*side,side*22.f);tick(1005,.1f*side,side,side*22.f);}
 void settle(int side,uint32_t a,uint32_t b){
   for(uint32_t t=a;t<=b;t+=5){tick(t,-side*4.8f,-side*4.8f,0);updateEnergyControlAutonomousPulse(t);}
 }
};
'''

TEST = r'''
int main(){
 for(bool reverse:{false,true}) {
   ExperimentRunner r;r.logger.reverse_start_=reverse;
   int side=reverse?-1:1;
   clock_ms=0;r.beginEnergyControlAutonomousStartKick(0);
   const auto& event=r.logger.last_kick;
   CHECK(r.bus.writes==1 && r.bus.command==side*300 && r.status_.motor_cmd_mA==side*300);
   CHECK(event.output_executed && event.command_current_mA==r.bus.command && event.q_command_direction==-side);
   CHECK(r.predicted_signed_current_end_mA_*event.q_command_direction>0);
   CHECK(event.physical_next_peak_side==side && event.pulse_width_ms==100);
   clock_ms=99;r.updateEnergyControlAutonomousPulse(clock_ms);CHECK(r.bus.command==side*300);
   clock_ms=100;r.updateEnergyControlAutonomousPulse(clock_ms);CHECK(r.bus.command==0 && !r.status_.pulse_active);
   // An old-side lean returning toward zero is not the first extremum.
   for(int i=0;i<4;i++)r.updateEnergyControlAutonomousPeakTracker(101+i,(-4+i)*side,side*10);
   CHECK(!r.energy_control_autonomous_peak_tracker_started_ && !r.observed_peak);
   r.updateEnergyControlAutonomousPeakTracker(105,side,0);
   CHECK(!r.energy_control_autonomous_peak_tracker_started_);
   r.updateEnergyControlAutonomousPeakTracker(106,2*side,20*side);
   r.updateEnergyControlAutonomousPeakTracker(107,5*side,side);
   r.updateEnergyControlAutonomousPeakTracker(108,4*side,-10*side);
   r.updateEnergyControlAutonomousPeakTracker(109,3*side,-10*side);CHECK(!r.observed_peak);
   r.updateEnergyControlAutonomousPeakTracker(110,2*side,-10*side);CHECK(r.observed_peak==side);
   // A kick need not produce its intended excursion: retain the measured side.
   r.resetEnergyControlAutonomousPeakTracker(true);r.observed_peak=0;
   r.updateEnergyControlAutonomousPeakTracker(111,-4*side,-10*side);
   for(int i=1;i<=3;i++)r.updateEnergyControlAutonomousPeakTracker(111+i,(-4+i)*side,10*side);
   CHECK(r.observed_peak==-side);
   ExperimentRunner veto;veto.logger.reverse_start_=reverse;veto.status_.emergency_stop=true;
   veto.beginEnergyControlAutonomousStartKick(0);CHECK(!veto.logger.last_kick.output_executed && veto.bus.writes==0);
   ExperimentRunner fail;fail.logger.reverse_start_=reverse;fail.bus.ack=false;fail.beginEnergyControlAutonomousStartKick(0);
   CHECK(!fail.logger.last_kick.output_executed && fail.bus.command==0 && !fail.status_.pulse_active);
 }
 for(bool first:{false,true}) {
   ExperimentRunner r;r.event_energy=!first;r.resetEnergyControlAutonomousPeakTracker(true);
   r.energy_control_autonomous_half_cycle_state_=EnergyControlAutonomousHalfCycleState::WAIT_PEAK;
   r.energy_control_autonomous_phase_=first?EnergyControlAutonomousPhase::WAIT_FIRST_PEAK:EnergyControlAutonomousPhase::ENERGY_CONTROL;
   r.updateEnergyControlAutonomousPeakTracker(110,4,-10);CHECK(r.energy_control_autonomous_peak_tracker_started_);
 }
 lateral_energy::CurrentTable table;table.prepare(.035f);
 CHECK(!std::isfinite(settled_walking_restart::excitationAtWidth(table,1,-2,-40,325,2))); // shortened below current reversal
 CHECK(!std::isfinite(settled_walking_restart::excitationAtWidth(table,-1,0,0,500,80))); // above fitted charge
 CHECK(std::isfinite(settled_walking_restart::excitationAtWidth(table,-1,0,0,325,30)));
 for(int side:{-1,1}) {
   using namespace settled_walking_restart;
   const auto c=lateral_energy::coefficients(side);
   const float gain=.001f*std::sqrt(c.work_q2/c.free_omega2);
   const float ref=8.f*lateral_energy::kRadPerDeg;
   for(float entry:{-3.f,0.f,3.f}) {
     const float omega=entry*lateral_energy::kRadPerDeg;
     const auto p=plan(table,side,8.f,side*entry,-8.f,325.f,80,0,0,true);
     CHECK(p.width && p.width<80);
     const float q=lateral_energy::charge(table,p.width,-8.f,325.f);
     const float prior=lateral_energy::charge(table,p.width-1,-8.f,325.f);
     CHECK(omega+gain*prior<ref && omega+gain*q>=ref);
     CHECK(std::fabs(p.demand_j-c.free_omega2*(ref*ref-omega*omega))<1.e-10f);
     const float end=omega+gain*q;
     CHECK(std::fabs(p.predicted_j-c.free_omega2*(end*end-omega*omega))<1.e-10f);
     CHECK(p.predicted_j==excitationAtWidth(table,side,side*entry,-8.f,325.f,p.width,false,true));
     if(entry==0) {
       const auto legacy=plan(table,side,8.f,0,-8.f,325.f,80);
       CHECK(p.width==legacy.width && std::fabs(p.predicted_j-legacy.predicted_j)<1.e-10f);
     }
   }
   const auto capped=plan(table,side,95,0,0,325,80,0,0,true);
   CHECK(capped.width>0 && capped.width<80 && capped.predicted_j<capped.demand_j);
   CHECK(lateral_energy::charge(table,capped.width,0,325)<=c.charge_max_mAs);
   CHECK(lateral_energy::charge(table,capped.width+1,0,325)>c.charge_max_mAs);
   CHECK(!std::isfinite(excitationAtWidth(table,side,-side*3.f,0,325,15,false,true))); // positive Q, net kinetic energy loss
   CHECK(!plan(table,side,8,-side*3.f,0,325,15,0,0,true).width);
   CHECK(!std::isfinite(excitationAtWidth(table,side,0,-40,325,2,false,true))); // residual opposite current
   CHECK(!std::isfinite(excitationAtWidth(table,side,0,0,500,80,false,true)));
   const auto moving=plan(table,side,5,side*22.f,0,325,80,5.1f,105,true);
   const auto previous=plan(table,side,5,side*22.f,0,325,80,5.1f,105,false);
   CHECK(moving.width==previous.width && moving.predicted_j==previous.predicted_j);
 }
 ExperimentRunner history;history.seed(-1);
 history.tick(1010,-1,1,20);history.tick(1015,1,-1,-24);history.tick(1020,-1,1,20);
 history.tick(1025,1,-.1f,-9);history.tick(1030,-.1f,.1f,8);history.tick(1035,.1f,-.1f,-7);
 CHECK(history.walking_restart_.referenceSpeed(-1)==23.f); // zero chatter never reached either new excursion
 history.tick(1040,-.1f,-1,-7);CHECK(history.walking_restart_.referenceSpeed(-1)==22.f);
 for(int dir:{-1,1}){
   ExperimentRunner r;r.seed(dir);r.settle(dir,1005,2495);CHECK(r.bus.writes==0);
   r.settle(dir,2500,2500);CHECK(r.bus.writes==1&&r.bus.command==dir*1200&&r.walking_restart_.pending()==dir);
   CHECK(r.walking_restart_.records[0].queued && r.walking_restart_.records[0].predicted_j>0);
   r.tick(2510,-.1f*dir,.1f*dir,dir*8);CHECK(!r.status_.pulse_active&&r.bus.command==0&&r.walking_restart_.records[0].elapsed==10);
   CHECK(r.walking_restart_.records[0].cross==0);
   CHECK(!r.tick(2520,.1f*dir,.7f*dir,dir*8));CHECK(r.walking_restart_.pending()==0&&r.walking_restart_.records[0].cross==2520);
   r.walking_restart_.peak(2650,dir);CHECK(r.walking_restart_.records[0].opposite_peak==2650);
   CHECK(r.energy_control_autonomous_half_cycle_state_==EnergyControlAutonomousHalfCycleState::WAIT_PEAK);
 }
 ExperimentRunner stuck;stuck.seed(-1);stuck.settle(-1,1005,7000);
 CHECK(stuck.bus.writes==2 && stuck.walking_restart_.records[0].timeout && stuck.walking_restart_.records[1].timeout);
 CHECK(stuck.walking_restart_.records[0].elapsed<=stuck.walking_restart_.records[0].width+4);
 CHECK(stuck.walking_restart_.remaining()<80 && stuck.bus.command==0 && !stuck.walking_restart_.pending());
 CHECK(!stuck.tick(7100,0.1f,-.1f,-9));CHECK(!stuck.tick(7110,-.1f,-.6f,-9));
 CHECK(!stuck.walking_restart_.records[1].cross && stuck.walking_restart_.remaining()==80);
 ExperimentRunner failed;failed.bus.ack=false;failed.seed(1);failed.settle(1,1005,7000);
 CHECK(failed.bus.writes==1 && !failed.walking_restart_.records[0].queued && !failed.walking_restart_.pending());
 ExperimentRunner operated;operated.seed(1);operated.settle(1,1005,2500);CHECK(operated.status_.pulse_active);
 clock_ms=2510;operated.stopMotor();operated.status_.state=ExperimentState::ESTOP;operated.status_.emergency_stop=true;
 operated.settle(1,2515,7000);CHECK(operated.bus.writes==1&&!operated.bus.command && operated.walking_restart_.records[0].elapsed==10);
 for(auto state:{ExperimentState::FINISHED,ExperimentState::ESTOP,ExperimentState::READY,ExperimentState::START_SYNC,ExperimentState::END_SYNC}){
   ExperimentRunner r;r.seed(-1);r.status_.state=state;r.settle(-1,1005,5000);CHECK(!r.bus.writes);
 }
 for(int invalid=0;invalid<8;++invalid){
   ExperimentRunner r;r.seed(-1);
   if(!invalid)r.foot_fresh=false;if(invalid==1)r.sensor.healthy=false;if(invalid==2)r.bus.tel.current_valid=false;
   if(invalid==3)r.walking_fore_aft_last_.angle_deg=12;if(invalid==4)r.bus.tel.battery_mV=0;
   if(invalid==5)r.allow=false;
   if(invalid==6)r.bus.tel.speed_rpm=1001;
   if(invalid==7)r.old_epoch=true;
   r.settle(-1,1005,5000);CHECK(!r.bus.writes);
 }
 ExperimentRunner healthy;healthy.seed(-1);
 for(uint32_t t=1005;t<6000;t+=5){float angle=4+2*std::sin(t*.012f);healthy.tick(t,angle,angle,24*std::cos(t*.012f));}
 CHECK(healthy.bus.writes==0);
 for(int veto=0;veto<5;++veto) {
   ExperimentRunner r;r.seed(1);
   r.walking_reentry_.begin(1050,1);r.walking_reentry_deceleration_=105;
   for(uint32_t t=1100;t<1150;t+=5)r.tick(t,-5,-5,15);
   r.tick(1150,-5,-4.8f,1);r.tick(1155,-4.8f,-5.4f,-17);
   r.tick(1160,-5.4f,-5.8f,-5);
   if(veto==1)r.foot_fresh=false;
   if(veto==2)r.bus.tel.current_valid=false;
   if(veto==3)r.energy_control_autonomous_last_peak_ms_=1100;
   if(veto==4)r.walking_fore_aft_last_.angle_deg=11;
   r.tick(1165,-5.8f,-5.1f,22);
   CHECK(r.bus.writes==(veto?0:1));
   if(!veto){
     const auto& a=r.walking_restart_.records[0];
     CHECK(a.moving_return && a.reference_speed==5 && a.entry_rate_dps==22 && a.width>0 && a.width<=80);
     CHECK(std::fabs(a.demand_j-coast_motion::energyShortfall(1,5.1f,22,5,105))<1.e-9f);
     r.tick(1170,-5.1f,-4.9f,-3);CHECK(!r.status_.pulse_active && !r.bus.command);
     r.tick(1175,-4.9f,-5.6f,-9);r.tick(1180,-5.6f,-4.9f,22);CHECK(r.bus.writes==1);
   }
 }
 // Reproduce the second failed field run. A 53 ms command actually ran
 // for 54 ms. Before the old 1.6 s timeout a distinct inward swing arose.
 for(int veto=0;veto<9;++veto){
   ExperimentRunner r;r.seed(1);
   if(veto!=8) {
     r.tick(1010,1,-1,-18);r.tick(1015,-1,1,20);
     r.tick(1020,1,-1,-18);r.tick(1025,-1,1,24);
   }
   r.energy_control_autonomous_last_peak_ms_=18542;
   r.walking_reentry_.begin(18542,1);r.walking_reentry_deceleration_=veto==5?500.f:(veto==7?8.f:89.1666f);
   auto& first=r.walking_restart_.attempt(18982,1);
   first.moving_return=true;r.walking_restart_.accepted(veto==5?20:53);
   r.walking_restart_.completed(veto==1 || veto==5?20:54);
   r.walking_reentry_.watchNextRebound();
   for(uint32_t t=19040;t<19250;t+=5)r.tick(t,-4,-4,5);
   r.tick(19250,-4,-3.6f,-1);
   if(veto==2){r.tick(19255,-.1f,.1f,20);r.tick(19260,.1f,.6f,20);}
   for(uint32_t t=19265;t<19455;t+=5)r.tick(t,-4,-5.8f,-10);
   if(veto==3)r.foot_fresh=false;
   if(veto==4)r.bus.tel.error_raw=1;
   if(veto==6)r.bus.ack=false;
   r.tick(19455,-5.8f,-5.9f,0);r.tick(19460,-5.9f,-5.6f,9);
   CHECK(!r.bus.writes);
   r.tick(19465,-5.6f,-5.2f,12);
   CHECK(r.bus.writes==((!veto || veto==6)?1:0));
   if(veto==5)CHECK(r.walking_restart_.remaining()==60); // short reversal window: waiting covers more of the target
   if(veto==6){
     CHECK(first.superseded_by_reentry==19465 && !r.walking_restart_.pending());
     r.tick(19470,-.1f,.1f,12);r.tick(19475,.1f,.6f,12);
     CHECK(!r.walking_restart_.records[1].queued && !r.walking_restart_.records[1].cross);
   }
   if(!veto){
     const auto& retry=r.walking_restart_.records[1];
     CHECK(first.superseded_by_reentry==19465 && !first.cross && !first.timeout);
     CHECK(retry.moving_return && retry.direction==1 && retry.width==26 && retry.reference_speed==22);
     const auto stationary=settled_walking_restart::excitationAtWidth(r.walking_energy_current_,1,0,0,325,26,false,true);
     CHECK(retry.predicted_j>stationary && retry.demand_j>retry.predicted_j);
     CHECK(r.walking_restart_.remaining()==0 && !r.walking_restart_.canAttempt(24000));
   }
 }
 // At 17.197 s of the 18:13 run, an inward rebound still had a 52 ms allowance.
 // The 5 deg/s carry target bought too little work to compete with that entire
 // stationary allowance. The last moving attempt now aims for the usual crossing.
 {
   ExperimentRunner r;
   r.tick(995,-1,-1,20.38f);r.tick(1000,-.1f,.1f,20.38f);r.tick(1005,.1f,1,20.38f);
   r.tick(1010,1,-1,-18);r.tick(1015,-1,1,18);
   r.tick(1020,1,-1,-18);r.tick(1025,-1,1,25);
   r.walking_energy_current_.prepare(.03165f);
   r.energy_control_autonomous_last_peak_ms_=15897;
   r.walking_reentry_.begin(15897,1);r.walking_reentry_deceleration_=43.64f;
   auto& first=r.walking_restart_.attempt(16593,1);
   first.moving_return=true;r.walking_restart_.accepted(28);r.walking_restart_.completed(28);
   r.walking_reentry_.watchNextRebound();
   r.tick(17172,-4.8f,-4.8f,-9);r.tick(17177,-4.8f,-5.60f,-9);
   r.tick(17182,-5.60f,-5.65f,-6);r.tick(17187,-5.65f,-5.30f,12);
   r.tick(17197,-5.30f,-5.02f,15.124f);
   const auto& retry=r.walking_restart_.records[1];
   CHECK(r.bus.writes==1 && retry.moving_return && first.superseded_by_reentry==17197);
   CHECK(retry.reference_speed>20.37f && retry.reference_speed<20.39f);
   CHECK(retry.width>=45 && retry.width<=47 && retry.predicted_j>=retry.demand_j);
   CHECK(retry.demand_j>63.e-6f && retry.demand_j<65.e-6f);
   r.tick(17207,-5.02f,-4.96f,-1);
   CHECK(!r.status_.pulse_active && !r.bus.command && retry.elapsed==10);
 }
 ExperimentRunner end;end.seed(1);end.settle(1,29500,31000);CHECK(end.bus.writes==0);
 std::puts("startup A/B: signed commands, 100 ms cutoff, outward first peak and vetoes PASS");
 std::puts("settled walk: signed command, real crossing + peak, timer/manual stop, bounded failed attempts and vetoes PASS");
}
'''

def header_section(file, first, last, include_last=False):
    content = (ROOT / "src" / file).read_text(encoding="utf8")
    start = content.index(first)
    end = content.index(last, start)
    return content[start:end + (len(last) if include_last else 0)]


kick_constants = ["ENERGY_CONTROL_AUTONOMOUS_" + name for name in (
    "START_KICK_DIRECTION", "START_KICK_PULSE_MS", "NORMAL_OUTPUT_SIGN", "PEAK_CONFIRM_SAMPLES",
    "REASON_ESTOP_OR_STATE", "REASON_ROLLER_NOT_READY", "REASON_CURRENT_WRITE_FAILED",
    "REASON_STRONG_START_KICK_EXECUTED")] + ["MOTOR_DRIVER_POLARITY"]
config = (ROOT / "src/config.h").read_text(encoding="utf8").splitlines()
source = PREFIX.replace("/* STARTUP_CONFIG */", "\n".join(
    next(line for line in config if f" {key} =" in line) for key in kick_constants))
source = source.replace("/* STARTUP_POLARITY */", header_section(
    "psram_logger.h", "  int8_t startKickDirection()", "  void recordMeasurementStartAngle"))
source = source.replace("/* PEAK_TRACKER_STATE */", header_section(
    "experiment_runner.h", "  bool energy_control_autonomous_peak_tracker_enabled_",
    "energy_control_autonomous_candidate_peak_ms_ = 0;", include_last=True))
source += method("void ExperimentRunner::resetEnergyControlAutonomousPeakTracker(", "float ExperimentRunner::energyControlPotentialJ(")
source += method("void ExperimentRunner::updateEnergyControlAutonomousPeakTracker(", "void ExperimentRunner::selectPositiveCurrentBatch(")
source += method("bool ExperimentRunner::beginEnergyControlAutonomousPulse(", "void ExperimentRunner::updateEnergyControlAutonomousPulse(")
source += method("void ExperimentRunner::updateEnergyControlAutonomousPulse(", "#if defined(FOOT_SUPPORT_ASSIST)")
source += method("void ExperimentRunner::stopActivePulse(", "float ExperimentRunner::predictedChargeMaS")
source += method("void ExperimentRunner::stopMotor()", "void ExperimentRunner::setSyncLed")
source += "\n#define WALKING_EVENT_ENERGY 1\n" + method("bool ExperimentRunner::serviceWalkingRestart(", "void ExperimentRunner::appendWalkingRestartMetadata(") + TEST
with tempfile.TemporaryDirectory() as tmp:
    test = Path(tmp) / "restart.cpp"
    test.write_text(source, encoding="utf-8")
    binary = test.with_suffix(".exe")
    subprocess.run(["g++", "-std=c++17", "-O2", "-I", str(ROOT / "src"), str(test), "-o", str(binary)],check=True)
    subprocess.run([str(binary)],check=True,stdin=subprocess.DEVNULL)

    # Compile the production writer so a renamed or reordered column cannot
    # silently put the wrong physical event in the exported CSV.
    start = runner.index("void ExperimentRunner::appendWalkingRestartMetadata(")
    writer = runner[start:runner.index("\n}\n", start) + 3]
    test.write_text('''
#include "psram_string.h"
#include "walking/wheel_input.h"
#include <cstdio>
class ExperimentRunner {
public:
  settled_walking_restart::Detector walking_restart_;
  void appendWalkingRestartMetadata(PsramString&) const;
};
''' + writer + '''
int main() {
  ExperimentRunner runner;
  auto& row = runner.walking_restart_.attempt(23228, -1);
  row.angle=4.8f; row.reference_speed=8.635f; row.demand_j=.00002033f; row.predicted_j=.00002145f;
  row.moving_return=true;
  runner.walking_restart_.accepted(47);
  runner.walking_restart_.completed(48);
  auto& retry=runner.walking_restart_.attempt(23701,-1);
  retry.angle=4.f;retry.reference_speed=5.f;retry.demand_j=.000032f;retry.predicted_j=.000017f;
  retry.moving_return=true;runner.walking_restart_.accepted(32);
  PsramString out;
  if (!out.reserve(4096)) return 1;
  out+="{\\"schema\\":56";
  runner.appendWalkingRestartMetadata(out);
  out+="}";
  if (!out.ok()) return 1;
  std::puts(out.c_str());
}
''', encoding="utf8")
    subprocess.run(["g++", "-std=c++17", "-I", str(ROOT / "test/fixtures/arduino"), "-I",
                    str(ROOT / "src"), str(test), "-o", str(binary)], check=True)
    metadata = json.loads(subprocess.check_output([str(binary)], stdin=subprocess.DEVNULL))
    block = metadata["walking_restart"]
    assert block["revision"] == 3
    assert block["retry_policy"] == "same_goal_and_remaining_episode_compare_fraction_of_work_demand"
    assert block["reference"] == ("settled_or_rebound_retry:median_recent_crossing_speed;"
                                  "first_moving_return:carry_speed_at_mechanical_zero")
    assert write_walking_restart(metadata, Path(tmp)) == 2
    with (Path(tmp) / "walking_restart.csv").open(newline="", encoding="utf8") as stream:
        row, retry = csv.DictReader(stream)
    assert (row["side"], row["width_ms"], row["elapsed_ms"], row["opposite_cross_ms"]) == ("-1", "47", "48", "0")
    assert row["superseded_by_reentry_ms"] == retry["start_ms"] == "23701"
    for version, count in ((1, 12), (2, 15)):
        old = dict(revision=version, columns=block["columns"][:count], rows=[block["rows"][0][:count]])
        assert write_walking_restart({"walking_restart": old}, Path(tmp)) == 1
