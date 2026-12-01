"""Exercise real v19 optional support admission and retained ZERO execution.

Uses the production selector, dispatch, start, timer, stop and finalizer. The
transport and crossing-event producer remain doubles; the fore/aft guard is
given real identity-quaternion reference observations for this energy test.
"""
from pathlib import Path
import re
import subprocess
import tempfile

from _project import ROOT
from fixtures.energy.runner import build_runner_fixture, method, runner

fixture = build_runner_fixture()
# Preserve the production emergency-stop pulse path while omitting unrelated
# LEDs, capture and logger status I/O from this host double.
fixture = re.sub(r'(enum class ExperimentState\s*\{)([^}]*)(\};)',
    lambda m: m[1] + m[2].rstrip().rstrip(',') + ', ESTOP ' + m[3], fixture, count=1)
emergency_stub = 'void requestEmergencyStop(const char*){status_.emergency_stop=true;}'
assert fixture.count(emergency_stub) == 1
fixture = fixture.replace(emergency_stub,
    'void requestEmergencyStop(const char*){walking_energy_stop_reason_=3;stopMotor();'
    'status_.state=ExperimentState::ESTOP;status_.emergency_stop=true;}')
# Match the last recorded v18 positive input's Vbat-derived current goal.
fixture = fixture.replace('float predictCurrentGoalMa(int,float)const{return 329.547119f;}',
                          'float simulated_goal_ma=345.005126953f;'
                          ' float predictCurrentGoalMa(int,float)const{return simulated_goal_ma;}')
fixture = r'''
#if WALKING_RIGHT_ARRIVAL
#include "walking/transfer_speed.h"
#endif
#if WALKING_TURN_OBSERVER || SUPPORT_TRANSFER_CARRY2
#include "walking/required_work.h"
#endif
#if WALKING_TURN_OBSERVER
#include "control_trials/gyro_steering.h"
struct GaitStateFixture {
 gait_turn::Status value;
 gait_turn::AlignedStart alignment;
 const gait_turn::AlignedStart& alignedStart()const{return alignment;}
 const gait_turn::Status& status() const {return value;}
 void peak(int8_t,uint32_t,float) {}
};
#endif
#if SUPPORT_TRANSFER_CARRY2
#include "periodic_foot_state.h"
#define esp_timer_get_time micros
struct StreamDouble {
 periodic_foot::Estimator estimator;
 bool rescuePair(unsigned run,uint64_t now,uint64_t epoch,uint32_t seq,uint64_t image,uint64_t received,
                 periodic_foot::Side& left,periodic_foot::Side& right)const{
  return run==3 && estimator.rescuePair(now,epoch,seq,image,received,left,right);
 }
} periodicFeet;
#endif
''' + fixture
fixture = fixture.replace('struct Status {', 'struct Status {\n#if WALKING_TURN_OBSERVER\n'
    ' struct { bool gyro_valid = false; float yaw_deg = 0; } steering;\n#endif\n', 1)
# Compile the complete production peak handler, including command/side matching,
# actual completion checks, peak potential, and the half-cycle state transition.
peak_header = (ROOT / 'src/psram_logger.h').read_text(encoding='utf8')
peak_type = peak_header.split('  struct EnergyControlAutonomousPeakEvent {', 1)[1].split('\n  };', 1)[0]
fixture = fixture.replace('namespace PsramLogger {', 'namespace PsramLogger {\n'
    'struct EnergyControlAutonomousPeakEvent {' + peak_type + '\n};', 1)
fixture = fixture.replace('struct Logger {', '''struct Logger {
 PsramLogger::EnergyControlAutonomousPeakEvent last_peak;
 bool energyControlAutonomousEventCapacityReached() const{return false;}
 void markEnergyControlAutonomousEventOverflow(){}
 void addEnergyControlAutonomousPeakEvent(const PsramLogger::EnergyControlAutonomousPeakEvent& e){last_peak=e;}
''', 1)
fixture = fixture.replace('struct Telemetry {', 'struct Telemetry {bool current_valid=true;'
    'uint32_t current_sample_time_us=1999900;', 1)
config = (ROOT / 'src/config.h').read_text(encoding='utf8')
for key in ('TARGET_TOLERANCE_DEG', 'ENERGY_CONTROL_AUTONOMOUS_MIN_ZERO_TO_PEAK_MS'):
    setting = re.search(r'^static constexpr [^\n]+ ' + key + r' = [^;]+;', config, re.MULTILINE)[0]
    fixture = fixture.replace('namespace Config {', 'namespace Config {\n' + setting, 1)
fixture = '#include "models/lateral_cg_energy.h"\n#include "models/low_peak_energy.h"\n' + \
    '#include "control_trials/fixed_foot/one_peak_energy_inverse.h"\n' + fixture
fixture = fixture.replace('struct EnergyControlAutonomousZeroCrossEvent {',
    'struct EnergyControlAutonomousZeroCrossEvent {\n#if WALKING_TURN_OBSERVER\n'
    ' uint8_t event_kind = 0;\n#endif\n', 1)
fixture = fixture.replace('class ExperimentRunner {public:', '''class ExperimentRunner {public:
#if WALKING_SMALL_STEP_AB
 bool small_step=false;
 bool smallStepBaselineSelected()const{return small_step;}
#if WALKING_RETURN_HISTORY
 bool history_trial=false;
 bool prediction_trial=false;
 bool transfer_carry=false;
 bool transfer_priority=false;
 bool isTransferPriorityProfile()const{return transfer_priority;}
 bool continuation_priority=false;
 bool recovery_profile=false;
 bool transfer_recheck=false;
 bool event_energy=false;
 bool isEventEnergyProfile()const{return event_energy;}
 bool recordEnergyControlAutonomousPeak(uint32_t,int8_t,float,float);
 float energyControlPeakTarget(int8_t)const;
 void notifyPositiveLeftPeak(int8_t,uint32_t,float,const PsramLogger::EnergyControlAutonomousPeakEvent&);
 void recordFootPhasePeak(int8_t,uint32_t,float){} // Detached foot observer for the ZERO-only series.
 void observeWheelWorkPeak(const PsramLogger::EnergyControlAutonomousPeakEvent&){assert(false);}
 bool energyInverseMode()const{return false;}
 wheel_speed_balance::Controller wheel_speed_balance_;
 positive_left_boost::Controller positive_left_boost_;
 gradual_start::Controller gradual_start_;
 low_peak_energy::Feedback low_peak_feedback_;
 peak_error_adaptation::Model peak_error_model_;
 bool peak_adaptation_enabled_=false,negative_probe_mode_=false,energy_bridge_enabled_=true;
 float inverse_negative_residual_j_[3]={},inverse_negative_pending_bias_j_=0;
 uint8_t inverse_negative_residual_next_=0,inverse_negative_residual_count_=0,inverse_negative_extra_ms_=0;
 uint16_t inverse_negative_pending_width_ms_=0;
 float energy_control_autonomous_integral_plus_j_=0,energy_control_autonomous_integral_minus_j_=0;
 bool isRecoveryWalkingProfile()const{return recovery_profile;}
 bool isTransferRecheckProfile()const{return transfer_recheck;}
 bool isContinuationPriorityProfile()const{return continuation_priority;}
 bool isLeftTransferCarryProfile()const{return transfer_carry;}
 bool returnPredictionTrialSelected()const{return prediction_trial || transfer_carry;}
 bool carryHistoryTrialSelected()const{return returnPredictionTrialSelected() || history_trial;}
#endif
 uint32_t angle_late_blocked_peak_ms_=0,angle_last_check_ms_=0;
 void tryAngleEarlyCandidate(uint32_t,uint32_t,float,float);
 void decideAngleEarlyCandidate(uint32_t,uint32_t,float,float);
#endif
#if WALKING_TURN_OBSERVER
 GaitStateFixture gait_turn_run_;
 GyroHeadingDiagnostic gyro_heading_diagnostic_;
#endif
#if SUPPORT_TRANSFER_CARRY2
 periodic_foot::Packet periodic_foot_packet_;
 void observeSupportTransfer(uint32_t,uint32_t,float,float){}  // Detached shadow observer.
#endif
''')
angle_begin = runner.index('void ExperimentRunner::tryAngleEarlyCandidate(')
angle_end = runner.index('\n}\n#endif\n#endif', runner.index('void ExperimentRunner::decideAngleEarlyCandidate(',angle_begin)) + 2
fixture += '\n#if WALKING_SMALL_STEP_AB\n' + runner[angle_begin:angle_end] + '\n#endif\n'
# Run the production observer entry on the same profile as the archived packet pair.
observer_stub = 'bool observeInwardStallRescue(uint32_t,bool,bool,float,float){walking_return_event_=false;return false;}'
assert fixture.count(observer_stub) == 1
fixture = fixture.replace(observer_stub, '''
#if WALKING_RETURN_HISTORY
 uint32_t transfer_previous_sample_us_=0,transfer_packet_=0,stall_rescue_attempted_peak_ms_=0;
 float transfer_acceleration_dps2_=NAN;
 bool observeInwardStallRescue(uint32_t,bool,bool,float,float);
#else
''' + observer_stub + '\n#endif\n')
observer_begin = runner.index('bool ExperimentRunner::observeInwardStallRescue(')
observer_end = runner.index('#elif defined(WALKING_RETURN_ENERGY)', observer_begin)
fixture += '\n#if WALKING_RETURN_HISTORY\n' + runner[observer_begin:observer_end] + '\n#endif\n}\n#endif\n'
fixture += '\n#if WALKING_EVENT_ENERGY\n' + '\n'.join([
    method('energyControlPeakTarget', 'float'), method('notifyPositiveLeftPeak', 'void'),
    method('recordEnergyControlAutonomousPeak', 'bool')]) + '\n#endif\n'
fixture += r'''
static void refresh19(ExperimentRunner& r){
 fore_aft_motion_guard::Input in;in.valid=true;in.now_us=mock_us;in.sample_us=mock_us;
 in.quaternion.w=1;in.quaternion.x=in.quaternion.y=in.quaternion.z=0;
 assert(!r.observeWalkingForeAft(in));
 assert(r.walking_fore_aft_last_.reference_ready && r.walking_fore_aft_last_.allow_output);
}
static void ready19(ExperimentRunner& r,float same=6,float previous=8){
 ready(r,same,previous);assert(r.walking_half_cycle_budget_.sourcePeak(r.energy_control_autonomous_last_peak_ms_));
 r.energy_control_autonomous_pending_peak_=false;refresh19(r);
}
static void clock19(ExperimentRunner& r,unsigned t){clock_at(r,t);refresh19(r);}
#if WALKING_EVENT_ENERGY
// Feed actual current-rise integration and completion accounting through the
// runner. A small positive, normally completed first aid may arm observation;
// the next command still requires fresh motion and its own supported charge.
static void smallAidCompletion(){
 for(int side:{-1,1}){
  auto complete=[&](bool event,float i0,unsigned planned,unsigned elapsed,unsigned reason,
                    bool first=true){
    ExperimentRunner r;ready19(r);r.event_energy=event;
    r.walking_energy_completion_pending_=true;r.walking_energy_active_audit_=-1;
    auto& a=r.walking_energy_active_pulse_;
    a.executed=a.return_event=true;a.side=side;
    a.return_evidence=static_cast<uint8_t>(first?return_observation_policy::Evidence::PredictedArcShortfall:
                                                return_observation_policy::Evidence::ContinuationShortfall);
    a.peak_ms=1000;a.output_start_ms=1200;a.guarded_ms=planned;
    a.start_rate_dps=20;a.start_i0_ma=i0;a.start_goal_ma=345;a.start_tau_s=.04f;
    a.decision.available_j=0;a.decision.request_j=20.e-6f;a.return_deceleration_dps2=35;
    r.finishWalkingEnergyPulse(r.run_start_ms_+1200+elapsed,reason);
    assert(a.completion.actual_elapsed_ms==elapsed && !r.walking_energy_completion_pending_);
    if(event && i0==0 && elapsed==5) assert(a.completion.q_mas>0 && !a.completion.charge_supported);
    assert(r.roller_obj.writes==0);
    return r.walking_post_aid_.priorWork()>0;
  };
  assert(complete(true,0,5,5,1));
  assert(!complete(true,0,5,5,2));   // Aborted, even if minimum duration has elapsed.
  assert(!complete(true,0,6,5,1));   // Shorter than the planned pulse.
  assert(!complete(true,-300,5,5,1));
  assert(!complete(true,345,80,80,1));  // Above the event-work calibration range.
  assert(!complete(true,0,5,5,1,false)); // A second aid cannot start another.
  if(side==1) assert(!complete(false,0,5,5,1)); // Bilateral change is event-profile only.
 }
}
#endif
static void positive_bias(ExperimentRunner& r,float bias){
 const float target=lateral_energy::potential(r.lateral_energy_geometry_,r.tilt_priority_.target());
 r.walking_arrival_feedback_.observe(1,1000,.0007f+bias,.0007f,0,target,true);
 r.walking_arrival_feedback_.observe(1,1100,.0007f+bias,.0007f,0,target,true);
}
static void main19(ExperimentRunner& r,unsigned t,float rate,float angle=0){
 clock19(r,t);r.acceptMotionCrossing(false,t,rate,rate>0?-.01f:.01f,angle,1,float(t));
}
static void preserved(const ExperimentRunner& r){
 assert(!r.status_.pulse_active && !r.walking_energy_completion_pending_);
 assert(!r.energy_control_autonomous_zero_cross_consumed_for_peak_);
 assert(r.energy_control_autonomous_last_accepted_zero_cross_ms_==600);
 assert(r.energy_control_autonomous_half_cycle_state_==EnergyControlAutonomousHalfCycleState::WAIT_ZERO_CROSS);
 assert(r.walking_half_cycle_budget_.remaining()==80 && !r.walking_half_cycle_budget_.mainUsed());
 assert(!r.energy_control_autonomous_pending_peak_);
}
static void rejected_command(const Event& e){
 assert(!e.valid && !e.output_executed && e.work_control_branch==24);
 assert(e.command_current_mA==0 && e.pulse_width_ms==0 && e.pulse_start_ms==0 && e.pulse_end_ms==0);
 assert(e.q_command_mA_s==0 && e.predicted_input_work_j==0 && e.solver_selected_integer_width_ms==0);
 assert(near(e.unapplied_energy_request_j,e.commanded_energy_deficit_j));
}
static bool fore_aft(ExperimentRunner& r,unsigned t,float angle,float rate){
 clock_at(r,t);fore_aft_motion_guard::Input in;in.valid=true;in.sample_us=in.now_us=mock_us;
 in.quaternion.w=std::cos(angle*lateral_energy::kRadPerDeg*.5f);
 in.quaternion.x=std::sin(angle*lateral_energy::kRadPerDeg*.5f);
 in.quaternion.y=in.quaternion.z=0;in.gyro_rad_s.x=rate*lateral_energy::kRadPerDeg;
 return r.observeWalkingForeAft(in);
}
#if WALKING_TURN_OBSERVER
static void confirmed_right_weak(ExperimentRunner& r){
 auto& state=r.gait_turn_run_.value;
 state.enabled=true;
 auto& cycle=state.latest;
 cycle.reason=gait_turn::Reason::Confirmed;cycle.weak_side=1;cycle.turn_sign=-1;cycle.streak=2;
 cycle.start_ms=100;cycle.mid_ms=480;cycle.end_ms=900;
 cycle.left_deg=7;cycle.right_deg=1;cycle.left_swing_deg=8;cycle.right_swing_deg=1;
 cycle.aligned_reach_right_minus_left_deg=cycle.right_deg-cycle.left_deg;
 cycle.yaw_delta_deg=-4;cycle.pair_yaw_delta_deg=-7;
 state.confirmed_ms=cycle.end_ms;state.confirmed_side=cycle.weak_side;
 r.status_.steering.gyro_valid=true;
 auto& raw=r.walking_return_frame_;
 raw.run_id=r.status_.run_id;raw.sequence=11;raw.image_us=mock_us-35000;raw.received_us=mock_us-10000;
 raw.timestamp_valid=raw.frame_valid=raw.zero_ready=true;
 raw.left_detected=raw.right_detected=raw.left_range_ok=raw.right_range_ok=true;
 raw.left_deg=7.f;raw.right_deg=.4f;
}
static void turn_main_setup(ExperimentRunner& r,int side){
 ready19(r,10,side>0?7:8);confirmed_right_weak(r);
 r.energy_control_autonomous_last_peak_side_=-side;
 unsigned index=side>0?1:0;
 r.walking_energy_peaks_[index]=10;r.walking_energy_peak_ms_[index]=700;
 if(side>0)positive_bias(r,.00018f);
}
static void turn_main_response(){
 assert(gait_turn_energy::widthStep(9)==0 && gait_turn_energy::widthStep(10)==1 &&
        gait_turn_energy::widthStep(39)==3 && gait_turn_energy::widthStep(80)==5);
 for(int side:{1,-1}){
  ExperimentRunner reference;turn_main_setup(reference,side);
  reference.gait_turn_run_.value.enabled=false;
  main19(reference,1200,side*36.75f);
  const auto before=reference.walking_energy_active_pulse_;
  assert(before.executed && before.guarded_ms==(side>0?66:61));
  ExperimentRunner r;turn_main_setup(r,side);
  main19(r,1200,side*36.75f);
  const auto a=r.walking_energy_active_pulse_;
  assert(a.executed && a.turn_cycle_end_ms==900 && a.turn_base_ms==before.guarded_ms);
  assert(a.turn_candidate_ms==(side>0?63:64) && a.guarded_ms==a.turn_candidate_ms);
  assert(side*a.turn_adjustment_j<0 && near(before.decision.request_j+a.turn_adjustment_j,a.decision.request_j));
  const float work_change=a.decision.predicted_work_j-before.decision.predicted_work_j;
  const int step=gait_turn_energy::widthStep(before.guarded_ms);
  assert(work_change*a.turn_adjustment_j>0 && std::abs(int(a.guarded_ms)-int(before.guarded_ms))<=step);
  const auto& geometry=r.lateral_energy_geometry_;
  const float step_j=std::fabs(lateral_energy::potential(geometry,8.f-side*.20f)-lateral_energy::potential(geometry,8.f));
  const auto edge_ms=static_cast<uint16_t>(before.guarded_ms-side*step);
  const float edge_q=lateral_energy::charge(r.walking_energy_current_,edge_ms,a.start_i0_ma,a.start_goal_ma);
  const float edge_work=lateral_energy::work(lateral_energy::coefficients(side),
      36.75f*lateral_energy::kRadPerDeg,edge_q);
  const float expected_request=before.decision.predicted_work_j-
      side*(7.f/9.f)*std::min(step_j,std::fabs(edge_work-before.decision.predicted_work_j));
  assert(near(a.decision.request_j,expected_request));
  assert(r.status_.pulse_active && r.roller_obj.last_command==side*1200);
  assert(r.last_finished_event.pulse_width_ms==a.guarded_ms);
  assert(near(r.last_finished_event.predicted_input_work_j,a.decision.predicted_work_j));
  assert(r.walking_half_cycle_budget_.mainUsed());
  clock19(r,a.output_start_ms+a.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && r.walking_half_cycle_budget_.spentMs()==a.guarded_ms);
  assert(r.walking_energy_active_pulse_.completion.valid &&
         r.walking_energy_active_pulse_.completion.actual_elapsed_ms==a.guarded_ms);
 }
 // The longer negative candidate can exceed the fitted Q range even when
 // the original negative command was supported. Retain the ordinary event.
 {ExperimentRunner r;turn_main_setup(r,-1);
  r.energy_control_autonomous_last_peak_amplitude_deg_=7;
  main19(r,1200,-36.75f);const auto& a=r.walking_energy_active_pulse_;
  assert(a.executed && a.turn_candidate_ms>a.turn_base_ms && a.guarded_ms==a.turn_base_ms);
  assert(lateral_energy::charge(r.walking_energy_current_,a.turn_candidate_ms,a.start_i0_ma,a.start_goal_ma)>
         lateral_energy::coefficients(-1).charge_max_mAs);
  assert(a.guarded_ms==62 && a.turn_adjustment_j==0);}
 // Confirmations from the wrong sign, a prior or expired cycle, or a missing
 // camera/gyro observation must reproduce the ordinary guarded pulse exactly.
 for(unsigned mode=0;mode<8;++mode){
  ExperimentRunner r;turn_main_setup(r,1);
  auto& cycle=r.gait_turn_run_.value.latest;
  switch(mode){
   case 0:cycle.weak_side=-1;break;
   case 1:cycle.turn_sign=1;break;
   case 2:cycle.start_ms=500;cycle.end_ms=750;break;
   case 3:cycle.reason=gait_turn::Reason::Pending;break;
   case 4:r.walking_return_frame_.image_us=mock_us-75001;break;
   case 5:r.walking_return_frame_.run_id++;break;
   case 6:r.walking_return_frame_.right_detected=false;break;
   case 7:r.status_.steering.gyro_valid=false;break;
  }
  main19(r,1200,36.75f);
  const auto& a=r.walking_energy_active_pulse_;
  assert(a.executed && a.guarded_ms==66 && a.turn_adjustment_j==0);
 }
 // A transport failure cannot become an executed correction or debit any on-time.
 {ExperimentRunner r;turn_main_setup(r,1);r.roller_obj.write_ok=false;main19(r,1200,36.75f);
  const auto& a=r.walking_energy_audit_[0];
  assert(!a.executed && !r.status_.pulse_active && a.turn_adjustment_j<0);
  assert(r.walking_half_cycle_budget_.spentMs()==0 && !r.walking_half_cycle_budget_.mainUsed());}
 std::cout<<"turn feedback: signed ZERO work and duration, freshness, scope, failed write and completion PASS\n";
}
#if WALKING_EVENT_ENERGY
enum class ReturnCase { Normal, Stale, NoBracket, WrongCommand, NoCamera, MissingPeak, Recoil, HighReturn, TinyCharge, Coast, AtTarget, ShortRight };
static void cycleYawWork() {
 using namespace gait_turn_energy;
 const float room=40.e-6f;
 for(int dir:{-1,1}) {
  YawAtZero history;
  const unsigned times[]={100,300,500,700,900,1100};
  const float headings[]={0,4,5,9,10,14};
  for (unsigned i=0;i<6;++i) {
   const int side=i%2?-1:1;
   const auto y=history.crossing(side,times[i],dir*headings[i]);
   if(i<4 || i==5) assert(yawWork(y,room)==0);
   else {
    assert(y.cycle_deg==dir*5 && y.previous_deg==dir*5 && y.swing_deg==dir*4);
    assert(std::fabs(yawWork(y,room)+21.e-6f)<1.e-9f);
    assert(yawWork(y,8.e-6f)==-8.e-6f);
    assert(yawWork(y,0)==0 && yawWork(y,-room)==0);
    assert(yawWork(history.crossing(side,times[i],dir*headings[i]),room)==0);
   }
  }
  assert(yawWork(history.crossing(1,1300,-dir*5),room)==0); // direction reversal
  assert(yawWork(history.crossing(-1,1500,NAN),room)==0);
  assert(yawWork(history.crossing(1,1700,dir*20),room)==0);
  history.reset();
  assert(yawWork(history.crossing(-1,100,0),room)==0);
 }
 for(unsigned gap:{149u,851u}) {
  YawAtZero history;
  for(unsigned i=0;i<4;++i) history.crossing(i%2?-1:1,100+i*200,(i/2)*5+(i%2)*4);
  assert(yawWork(history.crossing(1,700+gap,10),room)==0);
 }
 YawCycle y;y.previous_deg=5;y.swing_deg=2;y.cycle_deg=1.5f;
 assert(yawWork(y,room)==0);
 y.cycle_deg=6;y.swing_deg=3;
 assert(yawWork(y,room)==0); // equally shared rotation
 y.swing_deg=4;y.previous_deg=1.6f;
 assert(std::fabs(yawWork(y,room)+.6e-6f)<1.e-9f); // smaller of both cycles
}
static void camera(ExperimentRunner& r,unsigned t,float left,float right,bool valid=true) {
 return_observation_policy::FootFrame f;
 f.run_id=r.status_.run_id;f.frame_ms=t;f.ready_ms=t+20;
 f.timestamp_valid=f.frame_valid=f.zero_ready=f.left_range_ok=f.right_range_ok=true;
 f.left_detected=f.right_detected=valid;f.left_deg=left;f.right_deg=right;
 r.walking_foot_at_return_.observe(f,r.status_.run_id);
}
static void smallStrideStage() {
 enum class Trial { Normal, Quick, CameraGap, Reverse, OtherProfile, Interrupted };
 for(auto trial:{Trial::Normal,Trial::Quick,Trial::CameraGap,Trial::Reverse,Trial::OtherProfile,Trial::Interrupted}) {
  ExperimentRunner r;ready19(r);
  auto& tilt=r.tilt_priority_;tilt.reset();
  r.event_energy=trial!=Trial::OtherProfile;
  if(trial==Trial::Reverse)r.log_obj.kick_direction=-Config::ENERGY_CONTROL_AUTONOMOUS_START_KICK_DIRECTION;
  PsramLogger::EnergyControlAutonomousPeakEvent peak{};
  clock19(r,1000);r.notifyPositiveLeftPeak(-1,1000,4.5f,peak);
  const unsigned interval=trial==Trial::Quick?280:400;
  for(unsigned half=0;half<36;++half) {
   const unsigned zero=1200+half*interval, apex=zero+interval/2;
   const int side=half%2?-1:1;
   const bool coast=half%3==0;
   tilt_priority::Choice choice;
   choice.selected=true;choice.coast=coast;choice.current_ma=coast?0:1200;
   choice.direction=side;choice.width_ms=coast?0:40;choice.target_deg=tilt.target();
   tilt.crossing(side,zero);
   tilt.confirm(side,zero,choice,trial!=Trial::Interrupted || half>=8);
   camera(r,apex-25,side>0?1.5f:0,side<0?3.6f:0,trial!=Trial::CameraGap);
   clock19(r,apex);r.notifyPositiveLeftPeak(side,apex,tilt.target(),peak);
   const unsigned accepted=trial==Trial::Interrupted?(half<8?0:half-7):half+1;
   const float ceiling=trial==Trial::OtherProfile?8.f:5.5f;
   assert(tilt.target()==std::fmin(ceiling,4.5f+.5f*(accepted/4)));
  }
  tilt.reset();assert(tilt.target()==4.5f);
 }
}
static void returnCarryBounds() {
 gait_turn_energy::FootAtReturnZero::Sample left,right;
 left.command_ms=400;left.end_ms=440;left.width_ms=40;left.peak_ms=600;left.ms=800;left.excursion_deg=1.f;
 right.command_ms=800;right.end_ms=840;right.width_ms=40;right.peak_ms=1000;right.ms=1200;
 right.rate_dps=25;right.elapsed_work_j=200.e-6f;
 auto carryWork=[&](float rate){return gait_turn_energy::returnCarryWork(right,left,1000,1400,4.2f,7.f,rate);};
 assert(near(carryWork(20),200.e-6f) && carryWork(40)<carryWork(25) && carryWork(100)==0);
 assert(gait_turn_energy::returnCarryWork(right,left,1001,1400,4.2f,7.f,25)==0);
 assert(gait_turn_energy::returnCarryWork(right,left,1000,1400,7.f,4.2f,25)==0);
 left.width_ms=0;assert(carryWork(25)==0);left.width_ms=40;
 right.elapsed_work_j=NAN;assert(carryWork(25)==0);
}
static void previousFoot(ExperimentRunner& r,int side,ReturnCase mode,float rate,float work) {
 if(mode==ReturnCase::NoCamera) return;
 auto& h=r.walking_foot_at_return_;
 h.commanded(mode==ReturnCase::WrongCommand?-side:side,200,rate,work,40);
 h.completed(side,200,205,245);
 float reach=(mode==ReturnCase::Recoil || (mode==ReturnCase::HighReturn && side<0))?7.f:2.f;
 float retained=mode==ReturnCase::HighReturn?6.f:.2f;
 if(mode==ReturnCase::AtTarget){reach=7.f;retained=gait_turn_energy::returnFootTarget(side);}
 if(mode==ReturnCase::ShortRight){reach=3.98919f;retained=2.14329f;} // 81979184 at 16.455 s
 auto frame=[&](unsigned ms,float v,bool valid=true){camera(r,ms,side>0?v:.7f,side<0?v:.9f,valid);};
 frame(390,reach,mode!=ReturnCase::MissingPeak);frame(410,reach);
 frame(mode==ReturnCase::NoBracket?525:580,retained-.2f);
 h.crossing(-side,600,400);
 frame(620,retained+.2f);
 frame(mode==ReturnCase::Stale?1124:1170,retained);
}
static decltype(ExperimentRunner::walking_energy_active_pulse_) runFootZero(
    int side,ReturnCase mode,float rate=34.f,float target=8.f,unsigned phase_ms=300,bool aided=false,
    float previous_work=190.e-6f,bool legacy=false,int yaw_dir=0,unsigned gyro_age_us=0,float yaw_same_peak=7.35f,
    bool aligned=true,bool recent_comparison=true,unsigned donor_ms=60,bool align_placement=false,
    float previous_wheel_rpm=NAN,float matched_peak_deg=NAN,float right_peak_deg=NAN) {
 ExperimentRunner r;ready19(r,7.35f,4.32f);r.event_energy=true;
 if(target<8.f){
  r.tilt_priority_.reset();r.tilt_priority_.peak(-1,1,4.5f);
  for(unsigned n=0;n<32 && r.tilt_priority_.target()<target;++n){
   const int dir=n%2?-1:1;const unsigned t=10+25*n;
   tilt_priority::Choice c;c.selected=true;c.direction=dir;c.current_ma=1200;c.width_ms=1;
   c.target_deg=r.tilt_priority_.target();r.tilt_priority_.crossing(dir,t);
   r.tilt_priority_.confirm(dir,t,c,true,true,false);r.tilt_priority_.peak(dir,t+10,c.target_deg);
  }
  // The compressed stage setup above has 10 ms excursions. Replace its last
  // same-side timing sample with an ordinary 150 ms crossing-to-peak interval.
  if(align_placement){
   tilt_priority::Choice c;c.selected=true;c.direction=side;c.current_ma=1200;c.width_ms=45;
   c.target_deg=r.tilt_priority_.target();r.tilt_priority_.crossing(side,700);
   r.tilt_priority_.confirm(side,700,c,true,true,false);r.tilt_priority_.peak(side,850,c.target_deg);
   assert(r.tilt_priority_.target()==target && r.tilt_priority_.timingCap(side,1200,80)==80);
  }
 }
 r.energy_control_autonomous_last_peak_side_=-side;
 r.energy_control_autonomous_last_peak_ms_=1200-phase_ms;
 auto& budget=r.walking_half_cycle_budget_;
 budget.reset();assert(budget.sourcePeak(400,side));assert(budget.accepted(half_cycle_energy_budget::Kind::Main,donor_ms));
 assert(budget.complete(donor_ms));assert(budget.sourcePeak(1200-phase_ms,-side,true));
 if(aided){assert(budget.accepted(half_cycle_energy_budget::Kind::ReturnAid,55));assert(budget.complete(55));}
 previousFoot(r,side,mode,rate,previous_work);
 if(std::isfinite(right_peak_deg)) {
  r.energy_control_autonomous_last_peak_amplitude_deg_=right_peak_deg;
  r.walking_foot_at_return_.commanded(-1,600,30.f,180.e-6f,donor_ms);
  r.walking_foot_at_return_.completed(-1,600,605,605+donor_ms);
 }
 if(std::isfinite(previous_wheel_rpm)) r.wheel_cycle_guard_.limit(-side,previous_wheel_rpm,true,600,50);
 if(legacy) {
  confirmed_right_weak(r);auto& cycle=r.gait_turn_run_.value.latest;
  cycle.weak_side=-1;cycle.turn_sign=1;cycle.left_swing_deg=.7f;cycle.right_swing_deg=5.9f;
  cycle.left_deg=.5f;cycle.right_deg=6.3f;
  cycle.aligned_reach_right_minus_left_deg=cycle.right_deg-cycle.left_deg;
  r.walking_energy_peaks_[side>0]=side>0?2.f:7.35f;r.walking_energy_peak_ms_[side>0]=472;
  auto& p=r.periodic_foot_packet_;p.count=48;p.epoch_us=1;p.published_us=mock_us-1000;
  p.left.sequence=p.right.sequence=12;p.left.image_us=p.right.image_us=mock_us-35000;
  p.left.measured=p.left.estimated=.5f;p.right.measured=p.right.estimated=6.3f;
 }
 if(mode==ReturnCase::TinyCharge)r.simulated_goal_ma=1;
 if(mode==ReturnCase::Coast)rate=85;
 if(aligned && (yaw_dir || align_placement)) for(unsigned i=1;i<=5;++i)
   r.gait_turn_run_.alignment.observe(1,i*20000,i*20000+1000,true,0,0);
 if(yaw_dir) {
  auto& cycle=r.gait_turn_run_.value.latest;
  cycle.start_ms=100;cycle.end_ms=recent_comparison?900:400;
  cycle.aligned_reach_right_minus_left_deg=0;cycle.left_swing_deg=cycle.right_swing_deg=3.f;
  for(unsigned i=0;i<4;++i)
   r.walking_yaw_at_zero_.crossing(i%2?-side:side,400+i*200,yaw_dir*(int(i/2)*10+int(i%2)*8));
  r.status_.steering.gyro_valid=true;r.status_.steering.yaw_deg=yaw_dir*20;
  r.gyro_heading_diagnostic_.start(0,0,-1,mock_us-gyro_age_us,true,true);
  r.walking_energy_peaks_[side>0]=yaw_same_peak;r.walking_energy_peak_ms_[side>0]=600;
 }
 if(std::isfinite(matched_peak_deg)){
  r.walking_energy_peaks_[side>0]=matched_peak_deg;r.walking_energy_peak_ms_[side>0]=400;
 }
 main19(r,1200,side*rate);
 assert(r.walking_energy_count_==1);
 const auto a=r.walking_energy_audit_[0];
 assert(a.side==side && a.ordinary_energy_zero==!aided && !a.optional && !a.return_event);
 assert(r.roller_obj.writes==unsigned(a.executed) && r.status_.pulse_active==a.executed);
 if(a.executed) {
  assert(r.roller_obj.last_command==side*1200 && r.last_finished_event.pulse_width_ms==a.guarded_ms);
  clock19(r,a.output_start_ms+a.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && budget.spentMs()==a.guarded_ms+(aided?55u:0u));
  if(std::isfinite(a.left_peak_base_j)) {
   const auto end=a.output_start_ms+a.guarded_ms;
   r.walking_foot_at_return_.crossing(-side,end+100,end+50);
   const auto& sample=r.walking_foot_at_return_.sample(side);
   assert(sample.end_ms==end && sample.matchesPeak(end+50,end+100));
  }
 }
 return a;
}
static void footEnergyResponse(){
 for(int side:{-1,1}) {
  const float target=gait_turn_energy::returnFootTarget(side);
  auto quiet=gait_turn_energy::footWork(side,target+.15f,26,100.e-6f,26,100.e-6f,2);
  assert(quiet.angle_deg==target+.15f && quiet.requested_j==0 && quiet.change_j==0);
 }
 const auto right_trim_blocked=gait_turn_energy::footWork(-1,4.f,26,100.e-6f,26,100.e-6f,5.f);
 assert(right_trim_blocked.requested_j<0 && right_trim_blocked.change_j==0);
 gait_turn_energy::FootAtReturnZero interrupted;
 interrupted.commanded(1,100,30,100.e-6f);interrupted.interrupted(1,100);
 interrupted.crossing(-1,400,250);assert(!interrupted.sample(1).ms);
 for(int side:{1,-1}) {
  auto base=runFootZero(side,ReturnCase::NoCamera);
  auto trim=runFootZero(side,ReturnCase::HighReturn);
  assert(base.executed && trim.executed && trim.guarded_ms<base.guarded_ms && trim.foot_applied_j<0);
  assert(near(trim.foot_measured_deg,6.f,1.e-5f) && trim.foot_measure_ms==600 && trim.foot_target_deg==(side>0?1.f:2.9f));
  assert(near(trim.foot_applied_j,trim.decision.predicted_work_j-base.decision.predicted_work_j));
  assert(trim.decision.charge_supported && trim.foot_final_ms==trim.guarded_ms);
  for(auto mode:{ReturnCase::Stale,ReturnCase::NoBracket,ReturnCase::WrongCommand}) {
   auto missing=runFootZero(side,mode);
   assert(missing.guarded_ms==base.guarded_ms && !std::isfinite(missing.foot_predicted_deg) && !missing.foot_applied_j);
  }
  for(auto mode:{ReturnCase::Recoil,ReturnCase::MissingPeak}) {
   auto blocked=runFootZero(side,mode);
   assert(blocked.guarded_ms==base.guarded_ms && blocked.foot_requested_j>0 && !blocked.foot_applied_j);
  }
 }
 const auto aided=runFootZero(1,ReturnCase::Normal,19.f,8.f,300,true);
 const auto plain=runFootZero(1,ReturnCase::NoCamera,19.f,8.f,300,true);
 assert(aided.executed && aided.foot_requested_j>0 && aided.guarded_ms>plain.guarded_ms &&
        aided.guarded_ms<=45 && aided.foot_applied_j>0 && aided.decision.charge_supported);
 const auto coast=runFootZero(-1,ReturnCase::Coast);
 assert(coast.decision.coast && !coast.executed && !coast.foot_applied_j);
 // Modifying a boosted pulse in the opposite direction must preserve the
 // borrowed credit required by the final reservation. Like-signed corrections do not stack.
 const auto boosted=runFootZero(1,ReturnCase::Normal,19,8,300,true,190.e-6f,true);
 assert(boosted.executed && boosted.turn_adjustment_j>0 && boosted.foot_requested_j>0 &&
        boosted.foot_applied_j==0 && boosted.guarded_ms==boosted.turn_candidate_ms);
 const auto trimmed=runFootZero(1,ReturnCase::HighReturn,19,8,300,true,190.e-6f,true);
 assert(trimmed.executed && trimmed.turn_adjustment_j>0 && trimmed.foot_applied_j<0 &&
        trimmed.foot_base_ms==trimmed.turn_candidate_ms && trimmed.guarded_ms>25);
 const auto place=runFootZero(1,ReturnCase::Normal,19,8,300,true,190.e-6f,true,0,0,7.35f,true,true,18,true);
 assert(place.executed && place.foot_applied_j>0 && place.foot_base_ms==place.turn_candidate_ms);
 assert(place.guarded_ms>45 && place.guarded_ms<=80 && place.decision.charge_supported);
 assert(place.decision.predicted_work_j<=gait_turn_energy::kLeftPlacementMaxJ &&
        place.decision.predicted_arrival_j<=place.decision.target_j+1.e-9f);
 assert(near(place.foot_requested_j,gait_turn_energy::leftPlacementWork(place.foot_predicted_deg,
        place.decision.predicted_work_j-place.foot_applied_j,place.decision.target_j-place.decision.predicted_arrival_j+place.foot_applied_j)));
 const auto no_place=runFootZero(1,ReturnCase::Recoil,19,8,300,true,190.e-6f,true,0,0,7.35f,true,true,18,true);
 assert(!no_place.foot_applied_j && no_place.guarded_ms<=45);
 const auto stage=runFootZero(1,ReturnCase::Normal,19,6.5f,300,true,190.e-6f,true,0,0,7.35f,true,true,18,true);
 assert(stage.executed && stage.foot_applied_j>0 && stage.guarded_ms>45);
 assert(stage.decision.predicted_arrival_j<=stage.decision.target_j+1.e-9f);
 const auto unconfirmed=runFootZero(1,ReturnCase::Normal,19,6.5f,300,true,190.e-6f,false,0,0,7.35f,true,true,18,true);
 assert(unconfirmed.executed && unconfirmed.guarded_ms<=45);
 // A completed left pulse is paired to its own measured apex. No more than
 // its measured adjacent credit can leave this half, after wheel derating.
 const auto matched=runFootZero(1,ReturnCase::Normal,19,8,300,true,190.e-6f,true,0,0,7.35f,true,true,38,true,1100.f,5.f);
 const auto stale_peak=runFootZero(1,ReturnCase::Normal,19,8,300,true,190.e-6f,true,0,0,7.35f,true,true,38,true,1100.f);
 assert(!std::isfinite(stale_peak.left_peak_base_j) && std::isfinite(matched.left_peak_base_j));
 const float base=matched.decision.predicted_work_j-matched.foot_applied_j;
 lateral_energy::Geometry geometry;
 assert(near(matched.left_peak_base_j,gait_turn_energy::leftPeakArrival(geometry,5.f,190.e-6f,base)));
 assert(!std::isfinite(gait_turn_energy::leftPeakArrival(geometry,30.f,190.e-6f,base)));
 assert(matched.decision.charge_supported && matched.guarded_ms>matched.foot_base_ms);
 assert(matched.requested_ms==80 && matched.guarded_ms==60 && matched.foot_applied_j>0);
 assert(matched.left_peak_base_j+gait_turn_energy::kLeftPeakGain*matched.foot_applied_j<=matched.decision.target_j);
 const auto time_limited=runFootZero(1,ReturnCase::Normal,19,8,300,true,190.e-6f,true,0,0,7.35f,true,true,53,true,1100.f,5.f);
 assert(time_limited.requested_ms==80 && time_limited.guarded_ms==52);
 assert(time_limited.guarded_ms==25+(80-53) && time_limited.decision.charge_supported);
 const auto already_full=runFootZero(1,ReturnCase::Normal,19,8,300,true,190.e-6f,true,0,0,7.35f,true,true,38,true,1100.f,12.f);
 assert(already_full.left_peak_base_j>already_full.decision.target_j && !already_full.foot_requested_j &&
        already_full.guarded_ms==already_full.foot_base_ms);
 gait_turn_energy::FootAtReturnZero::Sample sample;
 sample.command_ms=300;sample.end_ms=345;sample.width_ms=40;sample.peak_ms=460;sample.ms=750;
 assert(sample.matchesPeak(460,1250) && !sample.matchesPeak(461,1250) && !sample.matchesPeak(460,1801));
 sample.peak_ms=821;sample.ms=1100;
 assert(!sample.matchesPeak(821,1250));
 // A delayed start, late stop, or unresolved output cannot explain an apex
 // that occurred while power was still being applied. Keep raw foot data.
 gait_turn_energy::FootAtReturnZero history;
 auto ended=[&](uint32_t start,uint32_t end,unsigned width) {
  history.commanded(1,200,30.f,180.e-6f,width);
  if(end) history.completed(1,200,start,end);
  history.crossing(-1,650,400);
  const auto& observed=history.sample(1);assert(observed.ms==650 && observed.work_j==180.e-6f);
  return observed.matchesPeak(400,1100);
 };
 assert(ended(205,399,40) && !ended(360,400,40) && !ended(370,410,40));
 assert(!ended(380,399,40) && !ended(199,399,40) && !ended(240,0,40) && !ended(240,280,0));
 // When the left candidate still falls short of the swing region, only the
 // matched right main's measured excess above 6.5 degrees may be borrowed.
 auto short_left=[](float right_peak) {return runFootZero(1,ReturnCase::Normal,19,8,300,true,190.e-6f,
     true,0,0,7.35f,true,true,38,true,1100.f,3.5f,right_peak);};
 const auto missing=short_left(NAN),weak=short_left(6.5f),partial=short_left(7.6f),strong=short_left(8.f);
 assert(missing.executed && missing.guarded_ms==missing.foot_base_ms);
 assert(weak.executed && weak.guarded_ms==weak.foot_base_ms);
 assert(strong.executed && strong.guarded_ms>strong.foot_base_ms);
 gait_turn_energy::FootAtReturnZero::Sample donor;
 donor.command_ms=600;donor.end_ms=640;donor.peak_ms=900;donor.ms=1200;donor.width_ms=38;donor.work_j=180.e-6f;
 auto credit=[&](float angle,unsigned peak,unsigned unused){return gait_turn_energy::rightSurplusCredit(
     geometry,donor,1200,peak,angle,unused);};
 assert(credit(8,900,42)==37 && credit(8,900,12)==12 && credit(6.5f,900,42)==0);
 assert(partial.executed && partial.guarded_ms==25+credit(7.6f,900,42) &&
        partial.guarded_ms>partial.foot_base_ms && partial.guarded_ms<strong.guarded_ms && partial.decision.charge_supported);
 assert(credit(8,910,42)==0 && credit(30,900,42)==0);
 donor.end_ms=900;assert(credit(8,900,42)==0);
 donor.end_ms=901;assert(credit(8,900,42)==0);
 donor.end_ms=640;
 donor.work_j=NAN;assert(credit(8,900,42)==0);
 // Once the right body target is filled, a short returning foot keeps the ordinary pulse.
 auto right=[](ReturnCase mode,float rate,bool aligned,float rpm) {
  return runFootZero(-1,mode,rate,8,300,false,190.e-6f,false,0,0,7.35f,aligned,true,60,true,rpm);
 };
 const auto prior=right(ReturnCase::ShortRight,42.f,false,NAN),full=right(ReturnCase::ShortRight,42.f,true,NAN);
 assert(prior.foot_base_ms==69 && prior.guarded_ms==71 && prior.foot_applied_j>0);
 assert(full.executed && full.guarded_ms==69 && !full.foot_requested_j && !full.foot_applied_j);
 assert(full.decision.predicted_arrival_j>=full.decision.target_j);
 // With a wheel bias the remaining work can be smaller than one more guarded millisecond.
 const auto prior_small=right(ReturnCase::Normal,37.125f,false,-350.f);
 const auto small=right(ReturnCase::Normal,37.125f,true,-350.f);
 const float room=small.decision.target_j-small.decision.predicted_arrival_j;
 assert(room>0 && near(small.foot_requested_j,room) && prior_small.foot_applied_j>room);
 assert(small.executed && small.guarded_ms==small.foot_base_ms && small.guarded_ms<prior_small.guarded_ms);
 assert(!small.foot_applied_j && !small.yaw_applied_j);
 assert(gait_turn_energy::leftPlacementWork(.1f,110.e-6f,0)==0);
 assert(gait_turn_energy::leftPlacementWork(.1f,382.e-6f,300.e-6f)==0);
 assert(near(gait_turn_energy::leftPlacementWork(.1f,110.e-6f,11.e-6f),11.e-6f));
 for(auto mode:{ReturnCase::Normal,ReturnCase::HighReturn}) {
  const auto ceiling=runFootZero(-1,mode,43.37f,8,300,false,190.e-6f,true);
  assert(ceiling.executed && ceiling.turn_adjustment_j<0 && ceiling.foot_requested_j!=0 &&
         ceiling.foot_applied_j==0 && ceiling.guarded_ms==ceiling.turn_candidate_ms);
 }
 std::cout<<"bilateral return-ZERO angle feedback, recoil, fresh exposure pair, guarded work and positive assisted pulse PASS\n";
}
static void seedExcursionStage(tilt_priority::Controller& tilt) {
 tilt.reset();tilt.peak(-1,1,4.5f);
 for(unsigned n=0;n<8;++n) {
   const int side=n%2?-1:1;const unsigned t=20+n*125;
   tilt_priority::Choice coast;coast.selected=coast.coast=true;coast.direction=side;coast.target_deg=tilt.target();
   tilt.crossing(side,t);tilt.confirm(side,t,coast,true);tilt.peak(side,t+100,coast.target_deg);
 }
 assert(tilt.target()==5.5f);
}
static void earlyLeftRelease() {
 for (bool second:{false,true}) for (int variant=0;variant<19;++variant) {
  const unsigned now=second?17802:22003, departure=second?17672:21858;
  const unsigned prior=second?17336:21500, previous_zero=second?17186:21357, return_zero=second?17466:21653;
  const float peak=second?2.41554f:3.34193f;
  ExperimentRunner r;ready19(r,peak,second?7.66841f:7.55629f);r.event_energy=true;
  if(variant>=15) {
    // Repeat the same energy decision at the first stage guarded by both feet.
    seedExcursionStage(r.tilt_priority_);
    if(variant==16)r.log_obj.kick_direction=-Config::ENERGY_CONTROL_AUTONOMOUS_START_KICK_DIRECTION;
    if(variant==17)r.energy_control_autonomous_last_peak_amplitude_deg_=peak+.5f;
  }
  clock19(r,now);
  r.walking_half_cycle_budget_.reset();assert(r.walking_half_cycle_budget_.sourcePeak(departure,-1));
  r.energy_control_autonomous_last_peak_side_=-1;r.energy_control_autonomous_last_peak_ms_=departure;
  r.walking_energy_peak_ms_[1]=prior;r.walking_energy_peaks_[1]=peak;
  confirmed_right_weak(r);
  auto& c=r.gait_turn_run_.value.latest;
  c.start_ms=prior-780;c.mid_ms=prior-390;c.end_ms=prior+7;
  c.weak_side=-1;c.turn_sign=1;c.left_swing_deg=.5f;c.right_swing_deg=6.8f;
  c.aligned_reach_right_minus_left_deg=6.f;
  if(variant==1)c.reason=gait_turn::Reason::Pending;
  if(variant==13)c.end_ms=prior-1; // Confirmed cycle does not include the observed peak.
  for(unsigned i=1;i<=5;++i)r.gait_turn_run_.alignment.observe(1,i*20000,i*20000+1000,true,0,0);
  auto& feet=r.walking_foot_at_return_;
  const float prior_rate=second?18.2484f:26.9991f;
  feet.commanded(1,previous_zero,prior_rate,145.e-6f,42);
  if(variant!=3)feet.completed(1,previous_zero,previous_zero+3,previous_zero+45);
  if(variant>=15) {
    for(unsigned t=previous_zero;t<return_zero-35;t+=20)
      camera(r,t,t>=previous_zero+40 && t<=previous_zero+100?(variant==18?2.f:1.056f):0.f,3.f);
  }
  camera(r,prior-10,.3f,3.f);camera(r,prior+10,.3f,3.f);
  camera(r,return_zero-10,.1f,4.f);feet.crossing(-1,return_zero,prior);camera(r,return_zero+10,.1f,4.f);
  camera(r,now-40,-.2f,6.f);
  auto& packet=r.periodic_foot_packet_;packet.count=712;packet.epoch_us=1;packet.published_us=mock_us-1000;
  packet.left.sequence=packet.right.sequence=10;
  packet.left.image_us=packet.right.image_us=mock_us-(variant==2?80000:40000);
  packet.left.measured=packet.left.estimated=-.2f;
  packet.right.measured=packet.right.estimated=variant==7?3.f:variant==8?8.1f:6.5f;
  r.walking_fore_aft_last_.angle_deg=second?.9344f:.3173f;
  const float measured=second?48.4123f:44.0809f;
  const float original=variant==4?160.e-6f:variant==6?0.f:(second?28.987e-6f:1.389e-6f);
  r.walking_return_event_=r.stall_rescue_event_=true;
  auto& aid=r.walking_return_observation_;
  aid.evidence=variant==5?return_observation_policy::Evidence::PredictedArcShortfall:
                          return_observation_policy::Evidence::MeasuredArcShortfall;
  aid.deceleration_dps2=measured;aid.loss_cap_ms=variant==9?12:80;aid.request_j=original;
  r.walking_return_choice_.request_j=original;r.walking_return_choice_.deceleration_dps2=measured;
  assert(r.walking_energy_current_.prepare(.031652216f));r.simulated_goal_ma=second?322.5453f:324.3807f;
  Event e;e.physical_next_peak_side=1;e.zero_cross_time_ms=now;e.target_peak_deg=8;
  e.previous_peak_time_ms=departure;e.previous_peak_amplitude_deg=r.energy_control_autonomous_last_peak_amplitude_deg_;
  e.detector_angle_after_deg=second?-5.37384f:-4.64378f;e.zero_cross_rate_dps=e.zero_cross_abs_rate_dps=second?21.0932f:24.2562f;
  e.i0_estimated_mA=second?-5.894f:-3.8528f;e.pre_input_wheel_speed_rpm=second?-232.93f:-154.76f;
  if(variant==14)e.detector_angle_after_deg=-6.2f;
  if(variant==12)r.roller_obj.write_ok=false;
  bool healthy=false;assert(r.tryWalkingEnergy(e,now,&healthy));
  const auto a=r.walking_energy_audit_[0];
  if(variant==12){assert(!a.executed && !r.walking_half_cycle_budget_.active() &&
                        r.walking_half_cycle_budget_.remaining()==80 && !r.walking_post_aid_.priorWork());continue;}
  assert(healthy);
  if(variant==6){assert(!a.executed && !a.left_release_floor_j);continue;}
  assert(a.executed && r.roller_obj.last_command==1200 && near(a.return_work_j,original));
  assert(a.guarded_ms+a.main_reserve_ms<=80 && a.guarded_ms>0);
  if(variant==0 || variant==4 || variant==9 || variant==10 || variant==11 || variant==15){
    const auto& g=r.lateral_energy_geometry_;
    const float k=walking_energy_policy::passiveCoefficients(1).omega2_j*
        lateral_energy::kRadPerDeg*lateral_energy::kRadPerDeg;
    const float reference=k*prior_rate*prior_rate+lateral_energy::potential(g,3.9f)-lateral_energy::potential(g,peak);
    const float coast=k*(e.zero_cross_rate_dps*e.zero_cross_rate_dps+2.f*measured*e.detector_angle_after_deg);
    assert(near(a.left_release_floor_j,reference-coast));
    assert(a.decision.request_j>=original && a.decision.request_j<=std::fmax(original,a.left_release_floor_j));
    if(variant==9)assert(a.guarded_ms<=12);
    if(variant==4)assert(a.guarded_ms==a.previous_aid_width_ms && near(a.decision.request_j,original));
    if(variant==15) {
      assert(a.guarded_ms>a.previous_aid_width_ms && a.main_reserve_ms>=32);
      std::cout<<"5.5-degree stage, left release at "<<now<<" ms: "<<a.previous_aid_width_ms
               <<" -> "<<a.guarded_ms<<" ms, main reserve "<<a.main_reserve_ms<<" ms\n";
    }
    if(!variant){
      assert(a.guarded_ms==(second?48:44) && a.previous_aid_width_ms==(second?19:4));
      assert(a.main_reserve_ms>=32 && near(a.decision.request_j,a.left_release_floor_j));
      std::cout<<"early left release "<<now<<": "<<a.guarded_ms<<" ms, "<<1.e6f*a.decision.predicted_work_j<<" uJ"<<std::endl;
    }
  }else assert(!a.left_release_floor_j && near(a.decision.request_j,original) && a.guarded_ms==(second?19:4));
  if(variant==11){
    const unsigned at=a.output_start_ms+7;
    clock19(r,at);r.energy_control_autonomous_previous_detector_test_ms_=at-2;
    r.energy_control_autonomous_previous_detector_rate_dps_=-2;
    assert(!r.cutReturnAidAtZero(mock_ms,mock_us,-3.f,-3.1f,-2.f));
    assert(!r.status_.pulse_active && r.walking_energy_active_pulse_.completion_reason==6 &&
           r.walking_half_cycle_budget_.spentMs()==7 && !r.walking_post_aid_.priorWork());
    continue;
  }
  const unsigned elapsed=a.guarded_ms+(variant==10?3:0);
  clock19(r,a.output_start_ms+elapsed);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(r.walking_half_cycle_budget_.spentMs()==elapsed && r.walking_half_cycle_budget_.allowMain(departure));
  if(!variant || variant==10){
    const unsigned at=a.output_start_ms+elapsed+24;clock19(r,at);
    aid.evidence=return_observation_policy::Evidence::ContinuationShortfall;
    aid.aligned_current_ma=90;aid.loss_cap_ms=70;aid.gross_work_limit_j=360.e-6f;
    r.walking_return_choice_.request_j=180.e-6f;r.walking_return_choice_.deceleration_dps2=450;
    e.zero_cross_time_ms=at;e.zero_cross_rate_dps=e.zero_cross_abs_rate_dps=21;e.detector_angle_after_deg=-3;
    assert(r.tryWalkingEnergy(e,at,&healthy) && healthy);
    const auto next=r.walking_energy_audit_[1];
    assert(next.executed && next.main_reserve_ms>0 && next.main_reserve_ms<32);
    assert(next.envelope_before_ms==80-elapsed && next.guarded_ms+next.main_reserve_ms<=80-elapsed);
    const auto q=[&](unsigned ms){return lateral_energy::charge(r.walking_energy_current_,ms,0,r.simulated_goal_ma);};
    assert(q(next.main_reserve_ms)>=lateral_energy::kEventMinChargeMAs &&
           q(next.main_reserve_ms-1)<lateral_energy::kEventMinChargeMAs);
    std::cout<<"left recheck "<<at<<" after "<<elapsed<<" ms, "<<next.guarded_ms
             <<" ms issued, "<<next.main_reserve_ms<<" ms cold reserve"<<std::endl;
  }
 }
}
enum class CarryTrial { None, LimitTrim, Restore, TimingCap, AlreadySwinging, Coast, WriteFailure };
static void excursionAtPhysicalZero(CarryTrial carry=CarryTrial::None) {
 for(int side:{1,-1})for(int mode=0;mode<19;++mode) {
  const bool testing_carry=carry!=CarryTrial::None;
  if(testing_carry && (side!=-1 || mode!=0))continue;
  if ((mode==12 && side<0) || (mode>=13 && side>0))continue;
  const float own_peak=mode==12?4.65f:mode==13?5.05f:side>0?3.f:7.f;
  float elapsed_work=mode==12?25.e-6f:mode==13?350.e-6f:170.e-6f;
  ExperimentRunner r;ready19(r,own_peak,5.2f);r.event_energy=true;r.simulated_goal_ma=325;
  if(testing_carry) {
    seedExcursionStage(r.tilt_priority_);
    elapsed_work=carry==CarryTrial::LimitTrim?120.e-6f:carry==CarryTrial::TimingCap?280.e-6f:200.e-6f;
  }
  clock19(r,1200);confirmed_right_weak(r);
  r.gyro_heading_diagnostic_.start(0,0,-1,mock_us-(mode==7?50000:1000),true,true);
  auto& cycle=r.gait_turn_run_.value.latest;
  cycle.start_ms=200;cycle.mid_ms=600;cycle.end_ms=1000;
  cycle.weak_side=-1;cycle.turn_sign=1;cycle.left_swing_deg=.8f;cycle.right_swing_deg=6;
  cycle.aligned_reach_right_minus_left_deg=5.f;
  if(mode==1)cycle.reason=gait_turn::Reason::NoTurn;
  if(mode==2)cycle.end_ms=400;
  if(mode==3){cycle.reason=gait_turn::Reason::Pending;cycle.turn_sign=-1;}
  r.energy_control_autonomous_last_peak_side_=-side;
  r.energy_control_autonomous_last_peak_ms_=1000;
  if(mode==9 && side<0)r.energy_control_autonomous_last_peak_amplitude_deg_=3.8f;
  r.walking_energy_peaks_[side>0]=own_peak;r.walking_energy_peak_ms_[side>0]=650;
  auto& ledger=r.walking_half_cycle_budget_;ledger.reset();
  assert(ledger.sourcePeak(650,side) && ledger.accepted(half_cycle_energy_budget::Kind::Main,40));
  assert(ledger.complete(40) && ledger.sourcePeak(1000,-side,true));
  if(side==1) {assert(ledger.accepted(half_cycle_energy_budget::Kind::ReturnAid,55));ledger.complete(55);}
  for(unsigned i=1;i<=5;++i)r.gait_turn_run_.alignment.observe(1,i*20000,i*20000+1000,true,0,0);
  auto& feet=r.walking_foot_at_return_;
  // Repeated exposures at the peak establish the second-highest. A single
  // six-degree left-camera spike must never become the measured swing.
  for(unsigned t=75;t<=1175;t+=25) {
    if(t==100) {
      if(carry==CarryTrial::Coast)feet.commanded(-side,100,26,0,0);
      else {feet.commanded(-side,100,26,150.e-6f,40);feet.completed(-side,100,100,140,153.e-6f);}
    }
    if(t==400) {feet.crossing(side,400,250);feet.commanded(side,400,25,120.e-6f,45);
                if(mode!=5)feet.completed(side,400,400,445,elapsed_work);}
    if(t==800) {
      feet.crossing(-side,800,650);feet.commanded(-side,800,30,140.e-6f,40);
      feet.completed(-side,800,800,840,mode==15?NAN:145.e-6f);
    }
    if(mode==18 && t>=800 && t!=850 && t!=925 && t!=1000 && t!=1075 && t!=1150)continue;
    const bool high=(t>=230 && t<=280)||(t>=600 && t<=690)||(t>=950 && t<=1075);
    const float left=carry==CarryTrial::AlreadySwinging?1.6f:
        ((t<400 && mode!=10) || (t>=950 && mode!=14)) && side<0?1.3f:.8f;
    camera(r,t,t==625?6.f:high?left:0.f,high?6.f:0.f,
           (mode!=4 || t<515 || t>655) && (mode!=16 || t<900 || t>975));
  }
  if(mode==17)camera(r,1185,1.5f,0); // Published at 1205; decision at 1200.
  auto& p=r.periodic_foot_packet_;p.count=49;p.epoch_us=1;p.published_us=mock_us-1000;
  p.left.sequence=p.right.sequence=19;p.left.image_us=p.right.image_us=mock_us-35000;
  p.left.measured=p.left.estimated=.2f;p.right.measured=p.right.estimated=5.9f;
  if(mode==8)p.left.estimated=NAN;
  if(mode==11)r.wheel_cycle_guard_.limit(-side,side*900.f,true,950,60);
  if(mode==6 || carry==CarryTrial::WriteFailure)r.roller_obj.write_ok=false;
  main19(r,1200,side*27.f);
  const auto a=r.walking_energy_audit_[0];
  if(testing_carry) {
    // The incoming strong-side speed was 25 deg/s then and 27 deg/s now.
    const float floor=elapsed_work-.11e-6f*(27.f*27.f-25.f*25.f)/gait_turn_energy::kStrongPeakGain;
    if(carry==CarryTrial::Coast || carry==CarryTrial::AlreadySwinging) {
      assert(a.excursion_choice!=5 && a.excursion_request_j<floor);
    } else {
      assert(near(a.excursion_request_j,floor));
      if(carry==CarryTrial::LimitTrim) {
        assert(a.excursion_choice==1 && a.guarded_ms<a.excursion_ceiling_ms);
        assert(a.decision.predicted_work_j>=floor && a.decision.predicted_work_j<a.excursion_available_j);
      } else {
        assert(a.excursion_choice==5 && a.guarded_ms>a.excursion_ceiling_ms && a.guarded_ms<=70);
        if(carry==CarryTrial::TimingCap)assert(a.guarded_ms==70 && a.decision.predicted_work_j<floor);
        else assert(a.decision.predicted_work_j>=floor);
      }
    }
    assert(a.executed==(carry!=CarryTrial::WriteFailure) && ledger.mainUsed()==a.executed);
    if(a.executed) {
      assert(r.roller_obj.last_command==-1200 && r.status_.pulse_active);
      clock19(r,a.output_start_ms+a.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
      assert(!r.status_.pulse_active && ledger.spentMs()==a.guarded_ms);
    }
    continue;
  }
  if((mode>=2 && mode<=5) || mode==7 || mode==8) {
    assert(!std::isfinite(a.excursion_target_deg));continue;
  }
  if((mode==9 || mode==10 || mode>=14) && side<0) {
    assert(a.excursion_choice==4 && a.guarded_ms==a.excursion_ceiling_ms &&
           (a.excursion_left_deg<1 || a.excursion_left_peak_deg<4 || !(a.excursion_left_lower_deg>=1)));
    if(mode==14)assert(near(a.excursion_left_deg,1.3f) && near(a.excursion_left_lower_deg,.8f));
    if(mode>=15)assert(!std::isfinite(a.excursion_left_lower_deg));
    continue;
  }
  if(side<0)assert(near(a.excursion_left_lower_deg,1.3f) && !std::isfinite(feet.sample(1).excursion_deg));
  const float target=side>0?1.4f:3.6f;
  assert(a.excursion_target_deg==target && near(a.excursion_measured_deg,side>0?.8f:6.f));
  const auto cmd=gait_turn_energy::excursionTarget(r.lateral_energy_geometry_,side,feet.sample(side),
      own_peak,8,27,a.excursion_base_j);
  assert(near(a.excursion_request_j,cmd.work_j) && near(a.excursion_body_deg,cmd.body_deg));
  if (mode==12 || mode==13) {
    assert(a.excursion_choice==(mode==12?2:3) && a.guarded_ms==a.excursion_ceiling_ms &&
           near(a.decision.predicted_work_j,a.excursion_available_j));
    continue;
  }
  auto contrary=feet.sample(side);contrary.excursion_deg=side>0?3.f:1.f;
  const auto hold=gait_turn_energy::excursionTarget(r.lateral_energy_geometry_,side,contrary,own_peak,8,25,150.e-6f);
  assert(near(hold.work_j,170.e-6f)); // Confirmed foot moves opposite to the average body-angle map.
  if(a.excursion_choice==1) {
    assert(near(a.decision.request_j,cmd.work_j) && a.turn_adjustment_j==0 && a.foot_applied_j==0 &&
           a.yaw_applied_j==0 && a.right_transfer_cut_j==0);
  } else {
    assert(a.excursion_choice==2 && side==1 && a.guarded_ms==a.excursion_ceiling_ms);
  }
  if(mode==6) {assert(!a.executed && !ledger.mainUsed());continue;}
  assert(a.executed && ledger.mainUsed() && a.guarded_ms<=80);
  if(mode==11)assert(a.guarded_ms<=r.last_finished_event.wheel_guard_legacy_ms &&
                     r.last_finished_event.wheel_guard_legacy_ms<a.requested_ms);
  if(side>0)assert(a.guarded_ms>a.excursion_base_ms && a.guarded_ms<=65);
  else assert(a.guarded_ms<a.excursion_ceiling_ms && a.excursion_ceiling_ms<=a.excursion_base_ms && a.decision.predicted_work_j>0);
 }
}
static void transferredRightWork() {
 auto run=[](unsigned now,float right_peak,float last_transfer,bool current_foot,bool confirmed) {
  ExperimentRunner r;ready19(r,3.2f,3.2f);r.event_energy=true;r.simulated_goal_ma=320;clock19(r,now);
  const auto start=now-1000,peak=now-800,return_zero=now-600;
  const auto opposite=now-200;
  r.energy_control_autonomous_last_peak_side_=1;
  r.energy_control_autonomous_last_peak_ms_=opposite;
  r.walking_energy_peaks_[0]=right_peak;r.walking_energy_peak_ms_[0]=peak;
  r.walking_half_cycle_budget_.reset();
  assert(r.walking_half_cycle_budget_.sourcePeak(opposite,1));
  confirmed_right_weak(r);
  auto& c=r.gait_turn_run_.value.latest;
  c.start_ms=now-1100;c.mid_ms=now-650;c.end_ms=now-180;
  c.reason=confirmed?gait_turn::Reason::Confirmed:gait_turn::Reason::Waiting;
  c.weak_side=-1;c.turn_sign=1;c.left_swing_deg=.5f;c.right_swing_deg=6.8f;
  c.aligned_reach_right_minus_left_deg=5.f;
  r.walking_right_transfer_.completed(c.start_ms,last_transfer);
  for(unsigned i=1;i<=5;++i)r.gait_turn_run_.alignment.observe(1,i*20000,i*20000+1000,true,0,0);
  auto& feet=r.walking_foot_at_return_;
  feet.commanded(-1,start,30.f,170.e-6f,46);feet.completed(-1,start,start+3,start+49);
  camera(r,peak-10,.4f,6.7f);camera(r,peak+10,.4f,6.7f);
  camera(r,return_zero-10,.4f,2.9f);feet.crossing(1,return_zero,peak);
  camera(r,return_zero+10,.4f,2.9f);camera(r,now-(current_foot?25:90),.4f,2.9f);
  auto& p=r.periodic_foot_packet_;p.count=80;p.epoch_us=1;p.published_us=mock_us-1000;
  p.left.sequence=p.right.sequence=18;p.left.image_us=p.right.image_us=mock_us-25000;
  p.left.measured=p.left.estimated=.5f;p.right.measured=p.right.estimated=6.f;
  main19(r,now,-29.f);
  assert(r.walking_energy_count_==1);
  const auto a=r.walking_energy_audit_[0];
  assert(a.executed && r.roller_obj.last_command==-1200 && !a.assisted_cycle);
  clock19(r,a.output_start_ms+a.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && r.walking_half_cycle_budget_.spentMs()==a.guarded_ms);
  assert(r.walking_right_transfer_.applied_j<=a.right_transfer_state_j);
  return a;
 };
 const auto start=run(4000,8.f,0,true,true), weak=run(10000,7.f,45.e-6f,true,true),
            stale=run(10000,8.f,45.e-6f,false,true),mixed=run(10000,8.f,45.e-6f,true,false);
 for (auto a:{start,weak,stale,mixed})assert(a.right_transfer_state_j==0 && a.right_transfer_cut_ms==0);
 const auto first=run(10000,8.f,0,true,true), repeated=run(10000,8.f,30.e-6f,true,true);
 assert(first.right_transfer_state_j>0 && repeated.right_transfer_state_j>first.right_transfer_state_j);
 // The existing right-turn response has already reduced this pulse more than
 // either request. Do not cut again until accumulated demand exceeds that cut.
 assert(-start.turn_adjustment_j>repeated.right_transfer_state_j &&
        !first.right_transfer_cut_ms && !repeated.right_transfer_cut_ms);
 const auto saturated=run(10000,8.f,1.f,true,true);
 const float original_work=start.decision.predicted_work_j-start.turn_adjustment_j;
 assert(near(saturated.right_transfer_state_j,.25f*original_work));
 assert(saturated.right_transfer_cut_ms>0 && saturated.guarded_ms<start.guarded_ms &&
        start.guarded_ms-saturated.guarded_ms==saturated.right_transfer_cut_ms);
 assert(near(start.decision.predicted_work_j-saturated.decision.predicted_work_j,saturated.right_transfer_cut_j));
 assert(saturated.right_transfer_cut_j-start.turn_adjustment_j<=saturated.right_transfer_state_j &&
        saturated.guarded_ms>0 && saturated.decision.charge_supported);
}
static void yawEnergyResponse() {
 for (int turn:{-1,1}) {
  // Identical ordinary right-swing commands. Only gyro exposure age differs.
  auto trial=[&](ReturnCase mode,float rate,unsigned age,float peak,bool aided=false) {
   return runFootZero(-1,mode,rate,8,300,aided,190.e-6f,false,turn,age,peak);
  };
  const auto stale=trial(ReturnCase::AtTarget,38,10001,7.35f);
  const auto trim=trial(ReturnCase::AtTarget,38,10000,7.35f);
  const auto missing=runFootZero(-1,ReturnCase::AtTarget,38,8,300,false,190.e-6f,false,turn,0,7.35f,false);
  assert(missing.yaw_cycle.cycle_deg==turn*10 && !missing.yaw_requested_j && !missing.yaw_applied_j);
  const auto old=runFootZero(-1,ReturnCase::AtTarget,38,8,300,false,190.e-6f,false,turn,0,7.35f,true,false);
  assert(old.yaw_cycle.cycle_deg==turn*10 && !old.yaw_requested_j);
  const auto g=lateral_energy::Geometry();
  assert(!std::isfinite(stale.yaw_cycle.cycle_deg) && !stale.yaw_requested_j && !stale.yaw_applied_j);
  assert(trim.yaw_cycle.cycle_deg==turn*10 && trim.yaw_cycle.swing_deg==turn*8);
  assert(trim.executed && trim.guarded_ms<stale.guarded_ms && trim.yaw_applied_j<0 && !trim.foot_applied_j);
  assert(near(trim.yaw_applied_j,trim.decision.predicted_work_j-stale.decision.predicted_work_j));
  assert(-trim.yaw_applied_j<=trim.yaw_room_j && trim.yaw_room_j<=.1f*stale.decision.predicted_work_j);
  assert(trim.decision.predicted_arrival_j>=lateral_energy::potential(g,6.5f));
  assert(!trial(ReturnCase::Stale,38,1000,7.35f).yaw_applied_j);
  assert(!trial(ReturnCase::AtTarget,38,1000,6.5f).yaw_requested_j);
  assert(!trial(ReturnCase::AtTarget,38,1000,7.35f,true).yaw_requested_j);
  const auto shortfall=trial(ReturnCase::AtTarget,34,1000,7.35f);
  assert(shortfall.decision.unmet_j>0 && !shortfall.yaw_requested_j);
  const auto foot=trial(ReturnCase::HighReturn,38,1000,7.35f);
  assert(foot.foot_applied_j<0 && !foot.yaw_applied_j);
 }
 std::cout<<"yaw energy: symmetric turn signs, fresh gyro, physical ZERO, issued work and energy floor PASS\n";
}
enum class LegacyCase { Normal, ObserverOff, NoReachGap, AtFloor, ReversedPeaks, WrongSide,
                        WrongTurn, Missing, StaleImage, OldCycle, SamePhase, Coast, TinyCharge };
static decltype(ExperimentRunner::walking_energy_active_pulse_) runStrongZero(
    LegacyCase mode,float rate,float target=8.f,unsigned phase_ms=300) {
 ExperimentRunner r;
 const float same=mode==LegacyCase::AtFloor?6.5f:7.35f;
 ready19(r,same,mode==LegacyCase::ReversedPeaks?7.8f:4.32f);
 r.event_energy=true;
 if(target<8.f){
  r.tilt_priority_.reset();r.tilt_priority_.peak(-1,1,4.5f);
  for(unsigned n=0;n<32 && r.tilt_priority_.target()<target;++n){
   const int side=n%2?-1:1;const unsigned t=10+25*n;
   tilt_priority::Choice c;c.selected=true;c.direction=side;c.current_ma=1200;c.width_ms=1;
   c.target_deg=r.tilt_priority_.target();r.tilt_priority_.crossing(side,t);
   r.tilt_priority_.confirm(side,t,c,true,true,false);r.tilt_priority_.peak(side,t+10,c.target_deg);
  }
  r.tilt_priority_.peak(-1,900,4.32f);r.tilt_priority_.peak(1,925,same);
 }
 assert(r.tilt_priority_.target()==target);
 r.energy_control_autonomous_last_peak_side_=1;
 r.walking_energy_peaks_[0]=same;r.walking_energy_peak_ms_[0]=mode==LegacyCase::SamePhase?600:472;
 confirmed_right_weak(r);
 auto& state=r.gait_turn_run_.value;auto& c=state.latest;
 state.enabled=mode!=LegacyCase::ObserverOff;
 c.weak_side=mode==LegacyCase::WrongSide?1:-1;c.turn_sign=mode==LegacyCase::WrongTurn?-1:1;
 c.left_swing_deg=.7f;c.right_swing_deg=5.9f;
 c.left_deg=.5f;c.right_deg=mode==LegacyCase::NoReachGap?.4f:6.3f;
 c.aligned_reach_right_minus_left_deg=c.right_deg-c.left_deg;
 if(mode==LegacyCase::OldCycle){c.start_ms=430;c.mid_ms=480;c.end_ms=600;}
 if(phase_ms!=300){
  c.end_ms=r.energy_control_autonomous_last_peak_ms_=1200-phase_ms;
  assert(r.walking_half_cycle_budget_.sourcePeak(c.end_ms));
 }
 clock19(r,1200);
 auto& packet=r.periodic_foot_packet_;
 packet.count=48;packet.epoch_us=1;packet.published_us=mock_us-1000;
 packet.left.sequence=23;packet.right.sequence=mode==LegacyCase::Missing?0:23;
 packet.left.image_us=packet.right.image_us=mock_us-(mode==LegacyCase::StaleImage?90000:35000);
 packet.left.measured=packet.left.estimated=.5f;packet.right.measured=packet.right.estimated=6.3f;
 if(mode==LegacyCase::TinyCharge)r.simulated_goal_ma=1;
 if(mode==LegacyCase::Coast)rate=85.f; // The predicted passive arrival already exceeds U(7.5).
 main19(r,1200,-rate);
 assert(r.walking_energy_count_==1);
 const auto audit=r.walking_energy_audit_[0];
 assert(audit.side==-1 && audit.ordinary_energy_zero && !audit.optional && !audit.return_event);
 assert(r.roller_obj.writes==unsigned(audit.executed) && r.status_.pulse_active==audit.executed);
 if(audit.executed){
  assert(r.roller_obj.last_command==-1200 && r.last_finished_event.pulse_width_ms==audit.guarded_ms);
  assert(near(r.last_finished_event.predicted_input_work_j,audit.decision.predicted_work_j));
  clock19(r,audit.output_start_ms+audit.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && r.walking_half_cycle_budget_.spentMs()==audit.guarded_ms);
 }
 return audit;
}
static void returnCostResponse(){
 const auto original=runStrongZero(LegacyCase::ObserverOff,43.37f);
 const auto prior=runStrongZero(LegacyCase::NoReachGap,43.37f);
 const auto both=runStrongZero(LegacyCase::Normal,43.37f);
 assert(original.executed && prior.guarded_ms<original.guarded_ms && both.guarded_ms<prior.guarded_ms);
 assert(both.turn_base_ms==original.guarded_ms && both.turn_candidate_ms==both.guarded_ms);
 assert(near(both.turn_adjustment_j,both.decision.predicted_work_j-original.decision.predicted_work_j));
 assert(both.turn_adjustment_j<prior.turn_adjustment_j && both.decision.charge_supported);
 const float rate=40.4871f; // Within the negative wheel-work calibration.
 const auto plain=runStrongZero(LegacyCase::ObserverOff,rate,7.5f);
 const auto gentle=runStrongZero(LegacyCase::Normal,rate,7.5f);
 assert(gentle.executed && gentle.guarded_ms<plain.guarded_ms && gentle.turn_base_ms==plain.guarded_ms);
 assert(near(gentle.turn_adjustment_j,gentle.decision.predicted_work_j-plain.decision.predicted_work_j));
 assert(gentle.decision.unmet_j<=1.e-9f && gentle.decision.charge_supported && gentle.decision.work_rate_supported);
 for(auto mode:{LegacyCase::NoReachGap,LegacyCase::AtFloor,LegacyCase::ReversedPeaks,LegacyCase::WrongSide,
                LegacyCase::WrongTurn,LegacyCase::Missing,LegacyCase::StaleImage,LegacyCase::OldCycle,LegacyCase::SamePhase}){
  const auto a=runStrongZero(mode,rate,7.5f);
  assert(a.executed && a.guarded_ms==plain.guarded_ms && near(a.decision.predicted_work_j,plain.decision.predicted_work_j));
  assert(!a.turn_base_ms && !a.turn_candidate_ms && a.turn_adjustment_j==0);
 }
 const auto coast=runStrongZero(LegacyCase::Coast,rate,7.5f);
 assert(coast.decision.coast && !coast.executed && !coast.guarded_ms && !coast.turn_candidate_ms && !coast.turn_adjustment_j);
 const auto outside=runStrongZero(LegacyCase::TinyCharge,rate,7.5f);
 assert(!outside.decision.charge_supported && !outside.turn_candidate_ms && !outside.turn_adjustment_j);
 const auto low=runStrongZero(LegacyCase::Normal,34.f,6.5f);
 const auto low_plain=runStrongZero(LegacyCase::ObserverOff,34.f,6.5f);
 assert(low.guarded_ms==low_plain.guarded_ms && !low.turn_candidate_ms && !low.turn_adjustment_j);
 std::cout<<"return-cost feedback: combined work audit, 7.5-degree target, eligibility and one command PASS\n";
}
static void recordedReturnCost(){
 // Run 48249539, 9506 ms. Previously elapsed commands leave 58 ms.
 // Match the ordinary-ZERO energy/charge calculation at that decision.
 lateral_energy::CurrentTable table;assert(table.prepare(.031652f));
 lateral_energy::Geometry geo;
 walking_return_energy::Input in;
 in.side=-1;in.event_energy=true;in.rate_dps=40.4871f;in.body_angle_deg=-.05264f;in.target_deg=7.5f;
 in.previous_peak_deg=3.91461f;in.same_side_peak_deg=7.18121f;in.initial_current_ma=-8.2103f;
 in.goal_current_ma=345.0051f;in.cap_ms=58;
 gait_turn::Result cycle;cycle.left_deg=.4077f;cycle.right_deg=7.3565f;
 cycle.aligned_reach_right_minus_left_deg=cycle.right_deg-cycle.left_deg;
 const auto base=walking_return_energy::decide(geo,table,in);
 assert(base.width_ms==58 && near(base.q_mas,10.61935f,.004f));
 in.strong_swing_target_j=gait_turn_energy::balancedStrongTarget(in,cycle,base,geo);
 const auto bounded=walking_return_energy::decide(geo,table,in);
 assert(bounded.valid && !bounded.coast && bounded.width_ms==47 && bounded.charge_supported && bounded.work_rate_supported);
 assert(bounded.predicted_work_j<base.predicted_work_j && bounded.unmet_j<=1.e-9f);
}
static void rightPhaseCeiling(){
 // Sprinting toward the right can overshoot even without an accepted yaw observation.
 const float rate=39.0281f;
 const auto plain=runFootZero(-1,ReturnCase::NoCamera,rate);
 const auto cut=runFootZero(-1,ReturnCase::NoCamera,rate,8,131);
 assert(cut.executed && cut.phase_base_ms==plain.guarded_ms && cut.phase_base_ms>cut.guarded_ms);
 assert(near(cut.phase_work_cut_j,plain.decision.predicted_work_j-cut.decision.predicted_work_j));
 assert(cut.phase_work_cut_j>0 && cut.turn_adjustment_j==0 && !cut.turn_cycle_end_ms);
 assert(cut.decision.charge_supported && cut.decision.work_rate_supported && cut.decision.unmet_j<=1.e-9f);
 // Test the measured time and rate boundaries, the startup exclusion and the independent work gate.
 for(auto phase:{129u,160u}) {
  const auto a=runFootZero(-1,ReturnCase::NoCamera,rate,8,phase);
  assert(!a.phase_base_ms && a.guarded_ms==plain.guarded_ms);
 }
 for(auto rate_out:{34.65f,43.38f,44.7975f})assert(!runFootZero(-1,ReturnCase::NoCamera,rate_out,8,131).phase_base_ms);
 assert(!runFootZero(-1,ReturnCase::NoCamera,rate,7.5f,131).phase_base_ms);
 assert(!runFootZero(-1,ReturnCase::TinyCharge,rate,8,131).phase_base_ms);
 const auto combined=runFootZero(-1,ReturnCase::Normal,rate,8,131);
 assert(combined.foot_requested_j>0 && combined.phase_work_cut_j>0 && combined.turn_adjustment_j==0);
 assert(combined.guarded_ms==cut.guarded_ms);
 // Recorded 352369122 at 20.425 s. Stopped before the following leftward crossing.
 lateral_energy::CurrentTable table;assert(table.prepare(.031652f));lateral_energy::Geometry geo;
 walking_return_energy::Input in;
 in.side=-1;in.event_energy=true;in.rate_dps=rate;in.body_angle_deg=-.01458f;in.target_deg=8;
 in.previous_peak_deg=3.03206f;in.same_side_peak_deg=3.66181f;in.initial_current_ma=-16.026f;
 in.goal_current_ma=333.5526f;in.cap_ms=80;
 const auto before=walking_return_energy::decide(geo,table,in);
 const float arrival=gait_turn_energy::rightPhaseArrival(in,before,131);
 assert(before.width_ms==78 && near(before.q_mas,15.89346f,.0001f));
 const float excess=arrival-before.target_j-gait_turn_energy::kPhaseOverpredictionJ;
 in.strong_swing_target_j=before.available_j+before.predicted_work_j-excess/gait_turn_energy::kStrongPeakGain;
 const auto after=walking_return_energy::decide(geo,table,in);
 assert(after.width_ms==71 && near(after.q_mas,13.792f,.003f) && near(before.predicted_work_j-after.predicted_work_j,49.04e-6f,1.e-8f));
}
#endif
#endif
int main(){
#if WALKING_EVENT_ENERGY
 smallAidCompletion();
#if WALKING_TURN_OBSERVER
 returnCostResponse();
 footEnergyResponse();
 smallStrideStage();
 returnCarryBounds();
 transferredRightWork();
 earlyLeftRelease();
 excursionAtPhysicalZero();
 for(auto trial:{CarryTrial::LimitTrim,CarryTrial::Restore,CarryTrial::TimingCap,CarryTrial::AlreadySwinging,
                 CarryTrial::Coast,CarryTrial::WriteFailure})excursionAtPhysicalZero(trial);
 cycleYawWork();
 yawEnergyResponse();
 recordedReturnCost();
 rightPhaseCeiling();
 // At a fast negative ZERO with a verified left-swing deficit, cap projected
 // energy at the last returning negative peak; keep the physical target in the audit.
 for(unsigned variant=0;variant<5;++variant){
  ExperimentRunner r;ready19(r,6.45f,4.32f);r.event_energy=true;
  r.energy_control_autonomous_last_peak_side_=1;
  r.walking_energy_peaks_[0]=6.45f;r.walking_energy_peak_ms_[0]=variant==2?99:472;
  confirmed_right_weak(r);
  auto& cycle=r.gait_turn_run_.value.latest;
  cycle.weak_side=variant==1?1:-1;cycle.turn_sign=1;cycle.left_swing_deg=.7f;cycle.right_swing_deg=5.9f;
  auto& packet=r.periodic_foot_packet_;
  packet.count=48;packet.epoch_us=1;packet.published_us=mock_us-1000;
  packet.left.sequence=packet.right.sequence=23;
  packet.left.image_us=packet.right.image_us=mock_us-(variant==3?90000:35000);
  packet.left.measured=packet.left.estimated=.5f;packet.right.measured=packet.right.estimated=-.4f;
  main19(r,1200,variant==4?-35.f:-43.37f);
  const auto& a=r.walking_energy_active_pulse_;
  assert(a.executed && a.side==-1 && a.ordinary_energy_zero && a.start_goal_ma>0 && a.guarded_ms>0);
  assert(near(a.decision.target_j,lateral_energy::potential(r.lateral_energy_geometry_,8.f)));
  if(!variant){
   assert(a.turn_base_ms>a.guarded_ms && a.guarded_ms==a.turn_candidate_ms && a.turn_adjustment_j<0);
   assert(a.decision.charge_supported && a.decision.predicted_work_j>0 && a.decision.unmet_j<=1.e-9f);
   assert(near(a.decision.target_j+a.decision.peak_correction_j,lateral_energy::potential(r.lateral_energy_geometry_,6.45f)));
  }else assert(a.turn_adjustment_j==0 && a.decision.peak_correction_j==0);
 }
 for(unsigned variant=0;variant<8;++variant){
  ExperimentRunner r;ready19(r);r.event_energy=true;
  auto& budget=r.walking_half_cycle_budget_;
  budget.reset();assert(budget.sourcePeak(400,1));
  const unsigned previous=variant==7?80:60;
  assert(budget.accepted(half_cycle_energy_budget::Kind::Main,previous));assert(budget.complete(previous));
  assert(budget.sourcePeak(900,-1,variant!=3));
  r.energy_control_autonomous_last_peak_ms_=900;r.energy_control_autonomous_last_peak_side_=-1;
  const unsigned aid=variant==4?77:variant==5?80:variant==6?10:55;
  assert(budget.accepted(half_cycle_energy_budget::Kind::ReturnAid,aid));assert(budget.complete(aid));
  if(variant>=6)r.wheel_cycle_guard_.limit(-1,1500.f,true,900,60);
  r.walking_energy_peaks_[1]=2.f;r.walking_energy_peak_ms_[1]=400;
  confirmed_right_weak(r);
  auto& cycle=r.gait_turn_run_.value.latest;
  cycle.weak_side=variant==1 ? 1 : -1;cycle.turn_sign=1;
  cycle.left_swing_deg=.7f;cycle.right_swing_deg=6.f;
  clock19(r,1200);
  auto& p=r.periodic_foot_packet_;p.count=48;p.epoch_us=1;p.published_us=mock_us-1000;
  p.left.sequence=p.right.sequence=23;p.left.image_us=p.right.image_us=mock_us-(variant==2?90000:35000);
  p.left.measured=p.left.estimated=.2f;p.right.measured=p.right.estimated=7.f;
  main19(r,1200,19.f);
  if(variant==5){
    assert(!r.status_.pulse_active && budget.mainUsed() && budget.remaining()==0);
    assert(!r.walking_energy_audit_[0].executed);continue;
  }
  const auto& a=r.walking_energy_active_pulse_;
  assert(a.executed && a.side==1 && !a.return_event && a.assisted_cycle);
  if(!variant){
    assert(a.turn_base_ms<=25 && a.guarded_ms>25 && a.guarded_ms<=45);
    assert(a.turn_adjustment_j>0 && a.decision.charge_supported && a.turn_candidate_ms==a.guarded_ms);
  }else if(variant==4){
    assert(a.decision.q_mas>0 && a.decision.q_mas<lateral_energy::kEventMinChargeMAs);
    assert(a.guarded_ms<=3 && !a.turn_candidate_ms && budget.mainCredit()==20);
  }else if(variant==6){
    // Wheel midpoint is high: the 80 ms single-pulse envelope allows at most 60.
    assert(a.turn_base_ms<60 && a.guarded_ms==60);
  }else if(variant==7){
    // There is no donation. Spend only the 25 ms actually left in this half.
    assert(!budget.mainCredit() && a.turn_base_ms<25 && a.guarded_ms==25);
  }else assert(a.guarded_ms<=25 && a.turn_adjustment_j==0);
 }

#endif
 for(int side:{-1,1}){
  ExperimentRunner r;ready19(r);r.event_energy=true;
  r.energy_control_autonomous_last_peak_side_=-side;
  positive_bias(r,.0001f);
  r.walking_arrival_feedback_.observePulse(side,1100,.00075f,.0002f,.0002f,.0005f);
  r.tryAngleEarlyCandidate(1200,mock_us,-side*.9f,side*32.f);
  assert(!r.status_.pulse_active && r.roller_obj.writes==0);
  r.walking_return_observation_.evidence=return_observation_policy::Evidence::PredictedArcShortfall;
  r.walking_return_observation_.deceleration_dps2=85.f;
  r.walking_return_observation_.loss_cap_ms=70;
  r.walking_return_choice_.deceleration_dps2=85.f;
  r.walking_return_choice_.request_j=.00008f;
  r.walking_return_event_=r.stall_rescue_event_=true;
  r.acceptMotionCrossing(true,1200,side*15.f,-side*2.1f,-side*2.f,1,1200);
  r.walking_return_event_=r.stall_rescue_event_=false;
  const auto aid=r.walking_energy_active_pulse_;
  assert(aid.executed && aid.side==side && aid.main_reserve_ms>0 && aid.guarded_ms>0);
  assert(!aid.ordinary_energy_zero && aid.arrival_bias_j==0);
  assert(aid.guarded_ms+aid.main_reserve_ms<=80 && r.roller_obj.last_command==side*1200);
  const unsigned crossing=aid.output_start_ms+3;
  clock19(r,crossing);
  r.energy_control_autonomous_previous_detector_test_ms_=crossing-2;
  r.energy_control_autonomous_previous_detector_rate_dps_=side*24.f;
  r.processCrossingSample(mock_ms,mock_us,-side*.02f,side*.03f,side*24.f);
  const auto& main=r.walking_energy_active_pulse_;
  assert(main.executed && !main.return_event && main.side==side && main.arrival_bias_j==0);
  assert(r.walking_energy_audit_[0].completion_reason==5);
  assert(main.guarded_ms+3<=80 && main.decision.common_correction_j==0 && main.decision.redistribution_j==0);
  assert(near(main.decision.predicted_work_j,lateral_energy::kEventWorkPerOmegaQ*
      main.start_rate_dps*lateral_energy::kRadPerDeg*main.decision.q_mas*.001f));
  clock19(r,main.output_start_ms+main.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && main.completion.valid && near(main.completion.work_j,
      lateral_energy::kEventWorkPerOmegaQ*main.start_rate_dps*lateral_energy::kRadPerDeg*main.completion.q_mas*.001f));
 }
 // Complete the accepted first aid through the real runner and revisit it
 // using the 79914972 terminal pair, then mirror the motion. Power stays
 // inhibited on a stale current, wrong foot, recovered speed, or reversal.
 for(int side:{-1,1}) for(int mode=0;mode<5;++mode){
  ExperimentRunner r;ready19(r);r.event_energy=r.recovery_profile=true;
  r.energy_control_autonomous_last_peak_side_=-side;
  r.walking_return_observation_.evidence=return_observation_policy::Evidence::PredictedArcShortfall;
  r.walking_return_observation_.deceleration_dps2=85.f;r.walking_return_observation_.loss_cap_ms=70;
  r.walking_return_choice_.deceleration_dps2=85.f;r.walking_return_choice_.request_j=80e-6f;
  r.walking_return_event_=r.stall_rescue_event_=true;
  r.acceptMotionCrossing(true,1200,side*15.f,-side*2.1f,-side*2.f,1,1200);
  r.walking_return_event_=r.stall_rescue_event_=false;
  const auto first=r.walking_energy_active_pulse_;
  assert(first.executed && first.guarded_ms>0);
  const unsigned end=first.output_start_ms+first.guarded_ms;
  clock19(r,end);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(r.walking_energy_active_pulse_.completion.charge_supported);
  auto& p=r.periodic_foot_packet_;
  auto observe=[&](unsigned i,float distance,float speed,float decel){
    const unsigned t=end+60+i*25;clock19(r,t);
    p.count=350+i;p.epoch_us=800000;p.scheduled_us=p.epoch_us+t*1000;p.published_us=mock_us;
    p.left.sequence=p.right.sequence=410+i;p.left.image_us=p.right.image_us=mock_us-25000;
    const bool right=(side==1)!=(mode==2);
    p.left.measured=p.left.estimated=right?-.12f:5.f;
    p.right.measured=p.right.estimated=right?5.f:-.12f;
    r.walking_return_frame_.run_id=r.status_.run_id;
    r.transfer_packet_=p.count;r.transfer_previous_sample_us_=mock_us;
    r.transfer_acceleration_dps2_=-side*decel;r.transfer_post_goal_ma_=323;
    r.transfer_post_i0_ma_=i?43:58;r.transfer_post_current_us_=mock_us-(mode==1?51000:1000);
    return r.observeInwardStallRescue(t,false,false,-side*distance,side*speed);
  };
  assert(!observe(0,2.401f,21.85f,95.05f));
  if(mode==4){clock19(r,end+72);assert(!r.observeInwardStallRescue(end+72,false,false,-side*2.2f,-side*.5f));}
  const bool selected=observe(1,1.929f,mode==3?24.f:12.0887f,389.46f);
  assert(selected==(mode==0));
  if (!selected) continue;
  const auto& observation=r.walking_return_observation_;
  assert(observation.evidence==return_observation_policy::Evidence::ContinuationShortfall && observation.loss_cap_ms==26);
  const unsigned now=end+85;
  r.stall_rescue_event_=true;  // Field set by the production crossing-event producer.
  r.acceptMotionCrossing(true,now,side*12.0887f,-side*1.95f,-side*1.929f,1,now);
  r.walking_return_event_=r.stall_rescue_event_=false;
  const auto second=r.walking_energy_active_pulse_;
  assert(second.return_evidence==8 && second.side==side && second.executed && second.start_i0_ma==43);
  assert(second.guarded_ms>0 && second.guarded_ms<=26 && r.roller_obj.last_command==side*1200);
  assert(second.post_increment_j>0 && second.post_increment_j<second.decision.predicted_work_j);
  const unsigned stop=second.output_start_ms+3;
  clock19(r,stop);
  r.energy_control_autonomous_previous_detector_test_ms_=stop-2;
  r.energy_control_autonomous_previous_detector_rate_dps_=-side*1.f;
  r.processCrossingSample(mock_ms,mock_us,-side*1.92f,-side*1.94f,-side*2.f);
  assert(r.walking_energy_active_pulse_.completion_reason==6 && !r.status_.pulse_active);
  assert(r.walking_half_cycle_budget_.remaining()==80-first.guarded_ms-3);
  assert(!r.walking_half_cycle_budget_.allowPostAid(first.peak_ms) && r.walking_half_cycle_budget_.allowMain(first.peak_ms));
  assert(!observe(3,1.7f,15.f,100.f) && !observe(4,1.4f,8.f,200.f));
 }
 for(int side:{-1,1}){
  ExperimentRunner r;ready19(r);r.event_energy=true;r.energy_control_autonomous_last_peak_side_=-side;
  main19(r,1200,side*25.f);
  const auto first=r.walking_energy_active_pulse_;
  assert(first.executed && first.ordinary_energy_zero && first.arrival_bias_j==0);
  clock19(r,first.output_start_ms+first.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  clock19(r,1400);
  assert(r.recordEnergyControlAutonomousPeak(1400,side,12.f,side*12.f));
  assert(r.log_obj.last_peak.pending_command_matched && r.log_obj.last_peak.model_residual_observed);
  const float learned=r.log_obj.last_peak.measured_energy_j-first.decision.available_j-
      first.decision.predicted_work_j-.2f*first.decision.target_j;
  assert(learned>0 && near(r.walking_arrival_feedback_.pulseResidual(side,1400),learned));
  assert(r.walking_arrival_feedback_.pulseResidual(-side,1400)==0);
  main19(r,1600,-side*25.f);
  const auto other=r.walking_energy_active_pulse_;
  assert(other.executed && other.ordinary_energy_zero && other.side==-side && other.arrival_bias_j==0);
  clock19(r,other.output_start_ms+other.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  clock19(r,1800);assert(r.recordEnergyControlAutonomousPeak(1800,-side,6.f,-side*6.f));
  main19(r,2000,side*25.f);
  const auto& main=r.walking_energy_active_pulse_;
  assert(main.executed && main.ordinary_energy_zero && main.side==side && near(main.arrival_bias_j,learned));
  const float nominal=lateral_energy::kEventWorkPerOmegaQ*main.start_rate_dps*lateral_energy::kRadPerDeg*main.decision.q_mas*.001f;
  assert(near(main.decision.predicted_work_j,nominal+std::fmin(.5f*nominal,learned)));
  clock19(r,main.output_start_ms+main.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  const float elapsed=lateral_energy::kEventWorkPerOmegaQ*main.start_rate_dps*lateral_energy::kRadPerDeg*main.completion.q_mas*.001f;
  assert(main.completion.work_valid && near(main.completion.work_j,elapsed+std::fmin(.5f*elapsed,learned)));
  // The next peak updates against nominal work even though this command used a correction.
  clock19(r,2200);assert(r.recordEnergyControlAutonomousPeak(2200,side,12.f,side*12.f));
  const float next=r.log_obj.last_peak.measured_energy_j-main.decision.available_j-nominal-.2f*main.decision.target_j;
  assert(next>0 && near(r.walking_arrival_feedback_.pulseResidual(side,2200),next));
 }
#endif
#if WALKING_RETURN_HISTORY
 // Run 68907120, 3.022 s. Exercise the two-event width through the real
 // left-aid transport, timer and half-cycle ledger. The CAD path to the
 // intermediate centre is the same for both the raw and compensated poses.
 for (unsigned mode=0;mode<4;++mode) {
  ExperimentRunner r;ready19(r);r.transfer_carry=true;
  r.tilt_priority_.reset();r.tilt_priority_.peak(-1,1,4.5f);
  for (unsigned k=0;k<4;++k) {
    const int side=k%2?-1:1; const uint32_t t=100+400*k;
    tilt_priority::Choice c;c.selected=true;c.direction=side;c.width_ms=30;c.current_ma=1200;c.target_deg=4.5f;
    r.tilt_priority_.crossing(side,t);r.tilt_priority_.confirm(side,t,c,true,true,false);
    r.tilt_priority_.peak(side,t+150,4.5f);
  }
  const float old_target=lateral_energy::potential(r.lateral_energy_geometry_,4.5f);
  r.walking_main_passages_.observe(476,657,4.09752f,17.9472f,old_target,48,113.396e-6f,mode!=1);
  r.walking_main_passages_.observe(1351,1512,3.37284f,19.13394f,old_target,40,85.456e-6f,mode!=1);
  r.walking_main_reserve_.observe(-1,false,78);
  r.walking_energy_peaks_[0]=3.65731f;r.walking_energy_peak_ms_[0]=2450;
  r.energy_control_autonomous_last_peak_side_=1;r.energy_control_autonomous_last_peak_ms_=2855;
  assert(r.walking_half_cycle_budget_.sourcePeak(2855));
  r.walking_return_event_=r.stall_rescue_event_=true;
  r.walking_return_choice_.request_j=7.947e-6f;r.walking_return_choice_.deceleration_dps2=55.27f;
  r.walking_return_observation_.evidence=return_observation_policy::Evidence::ObservedShape;
  r.walking_return_observation_.foot_age_ms=33;clock19(r,3022);
  r.walking_fore_aft_last_.angle_deg=-.45944f;r.walking_fore_aft_last_.rate_dps=-2.873f;
  auto& raw=r.walking_return_frame_;raw.run_id=r.status_.run_id;raw.sequence=3160;raw.image_us=mock_us-33000;
  raw.received_us=mock_us-3000;raw.left_deg=3.11881f;raw.right_deg=-.15315f;
  auto& p=r.periodic_foot_packet_;p.count=121;p.epoch_us=1;p.published_us=mock_us-1000;
  p.left.sequence=p.right.sequence=raw.sequence;p.left.image_us=p.right.image_us=raw.image_us;
  p.left.estimated=3.06555f;p.right.estimated=-.15315f;p.left.rate_dps=-2.1305f;p.right.rate_dps=0;
  r.wheel_cycle_guard_.limit(1,-596.2f,true,2631,26);r.roller_obj.write_ok=mode!=2;
  assert(r.walking_energy_current_.prepare(.031652216f));r.simulated_goal_ma=340.88391f;
  Event e;e.zero_cross_time_ms=3022;e.zero_cross_rate_dps=-20.1508f;e.zero_cross_abs_rate_dps=20.1508f;
  e.detector_angle_after_deg=4.76397f;e.physical_next_peak_side=-1;
  e.previous_peak_time_ms=2855;e.previous_peak_amplitude_deg=7.44456f;e.target_peak_deg=8;
  e.pre_input_wheel_speed_valid=true;e.pre_input_wheel_speed_age_us=1524;e.pre_input_wheel_speed_rpm=-18.81f;
  e.i0_estimated_mA=1.0831f;e.vbat_mV=7760;bool healthy=false;
  assert(r.tryWalkingEnergy(e,3022,&healthy));
  const auto& a=r.walking_energy_audit_[0];
  assert(a.main_reserve_ms==78 && a.base_aid_ms==11);
  assert(a.guarded_ms==(mode==1?11:21));
  if(mode!=1) assert(a.crossing_work.zero_ms==1351 && a.crossing_work.passage_main_ms==40 &&
      a.crossing_work.passage_reserve_ms==54 && a.crossing_work.passage_zero_dps>16 &&
      a.crossing_work.passage_zero_dps<18 && a.decision.extrapolated);
  if(mode==2) {
    assert(!a.executed && !e.output_executed && !r.walking_half_cycle_budget_.aidUsed());
    assert(r.walking_half_cycle_budget_.remaining()==80); continue;
  }
  assert(healthy && a.executed && e.output_executed && r.roller_obj.last_command==-1200);
  const auto width=a.guarded_ms;
  assert(e.pulse_width_ms==width && r.walking_half_cycle_budget_.reservedMs()==width);
  clock19(r,a.output_start_ms+width);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && r.walking_half_cycle_budget_.remaining()==80-width);
  if (mode==0 || mode==3) {
    // Starting only with that completed real aid, feed a fresh post-release
    // speed rise and fall like 41749536. Repeated samples do not create a
    // third pre-ZERO opportunity. All widths charge this same peak.
    const uint32_t end=a.output_start_ms+width;
    auto observe=[&](unsigned index,float angle,float speed,float accel,float measured) {
      const uint32_t time=end+13+25*index;
      clock19(r,time);r.walking_fore_aft_last_.angle_deg=-.4f;
      p.count=229+index;p.epoch_us=800000;p.scheduled_us=p.epoch_us+time*1000;
      p.published_us=mock_us;p.left.image_us=p.right.image_us=mock_us-27000;
      p.left.sequence=p.right.sequence=400+index;p.left.measured=p.left.estimated=5;
      p.right.measured=p.right.estimated=0;
      r.transfer_packet_=p.count;r.transfer_previous_sample_us_=mock_us;r.transfer_acceleration_dps2_=accel;
      r.transfer_post_i0_ma_=measured;
      return r.observeInwardStallRescue(time,false,false,angle,-speed);
    };
    assert(!observe(0,5.85f,29,-400,NAN));assert(!observe(1,5.20f,24,195,120));
    assert(observe(2,4.64f,15.65f,309,89));
    const auto& post=r.walking_return_observation_;
    assert(post.evidence==return_observation_policy::Evidence::PostAidShortfall && post.loss_cap_ms==45);
    const unsigned post_time=end+63;
    r.acceptMotionCrossing(true,post_time,-15.65f,4.7f,4.64f,1,post_time);
    const auto extra=r.walking_energy_active_pulse_;
    assert(r.status_.pulse_active && extra.return_evidence==7 && extra.executed);
    assert(extra.guarded_ms>0 && extra.guarded_ms<=45 && extra.start_i0_ma==89);
    assert(extra.post_increment_j>0 && extra.post_increment_j<extra.decision.predicted_work_j);
    assert(r.walking_half_cycle_budget_.reservedMs()==extra.guarded_ms);
    unsigned additional=extra.guarded_ms;
    if (mode==3) {
      additional=6;
      clock19(r,extra.output_start_ms+additional);
      r.energy_control_autonomous_previous_detector_test_ms_=extra.output_start_ms+4;
      r.energy_control_autonomous_previous_detector_rate_dps_=1.2f;
      r.processCrossingSample(mock_ms,mock_us,4.20f,4.21f,2.1f);
      assert(r.walking_energy_active_pulse_.completion_reason==6);
    } else {
      clock19(r,extra.output_start_ms+additional);r.updateEnergyControlAutonomousPulse(mock_ms);
    }
    assert(!r.walking_half_cycle_budget_.allowPostAid(2855) && !r.status_.pulse_active);
    assert(!r.energy_control_autonomous_zero_cross_consumed_for_peak_ && r.walking_half_cycle_budget_.allowMain(2855));
    const unsigned remaining=80-width-additional;
    assert(r.walking_half_cycle_budget_.remaining()==remaining && remaining>0);
    assert(r.walking_energy_active_pulse_.post_elapsed_increment_j>0);
    clock19(r,post_time+150);
    r.energy_control_autonomous_previous_detector_test_ms_=post_time+148;
    r.energy_control_autonomous_previous_detector_rate_dps_=-19;
    r.processCrossingSample(mock_ms,mock_us,.03f,-.01f,-19);
    assert(r.walking_half_cycle_budget_.mainUsed() && r.walking_half_cycle_budget_.reservedMs()<=remaining);
  }
 }
 // Run 135284989. The left sole is still higher at the last actual aid.
 // Compare the previous profile, the new one, and a failed write of the new command.
 for (unsigned mode=0;mode<3;++mode) {
  ExperimentRunner r;ready19(r);r.transfer_carry=mode!=0;r.prediction_trial=mode==0;
  r.tilt_priority_.reset();r.tilt_priority_.peak(-1,1,4.5f);
  for (unsigned k=0;k<4;++k) {
    const int side=k%2?-1:1;const uint32_t t=100+400*k;
    tilt_priority::Choice c;c.selected=true;c.direction=side;c.width_ms=30;c.current_ma=1200;c.target_deg=4.5f;
    r.tilt_priority_.crossing(side,t);r.tilt_priority_.confirm(side,t,c,true,true,false);
    r.tilt_priority_.peak(side,t+150,4.5f);
  }
  const float target=lateral_energy::potential(r.lateral_energy_geometry_,r.tilt_priority_.target());
  r.walking_crossing_reference_.observe(3168,3321,2.86886f,31.3949f,target,true);
  r.walking_energy_peaks_[0]=3.62515f;r.walking_energy_peak_ms_[0]=4261;
  r.energy_control_autonomous_last_peak_side_=1;r.energy_control_autonomous_last_peak_ms_=4670;
  assert(r.walking_half_cycle_budget_.sourcePeak(4670));r.walking_main_reserve_.observe(-1,true,20);
  r.walking_return_event_=r.stall_rescue_event_=true;
  r.walking_return_choice_.request_j=.000015804f;r.walking_return_choice_.deceleration_dps2=72.57216f;
  r.walking_return_observation_.evidence=return_observation_policy::Evidence::ObservedShape;
  r.walking_return_observation_.foot_age_ms=43;clock19(r,4869);r.walking_fore_aft_last_.angle_deg=-.525217f;
  r.walking_fore_aft_last_.rate_dps=5.239f;
  auto& raw=r.walking_return_frame_;raw.run_id=r.status_.run_id;raw.sequence=5689;raw.image_us=mock_us-42665;
  raw.received_us=mock_us-16629;raw.left_deg=2.85686f;raw.right_deg=-.18851f;
  auto& p=r.periodic_foot_packet_;p.count=194;p.epoch_us=1;p.published_us=mock_us-15000;
  p.left.sequence=p.right.sequence=raw.sequence;p.left.image_us=p.right.image_us=raw.image_us;
  p.left.estimated=2.838892f;p.right.estimated=-.1696107f;
  p.left.rate_dps=-.7188846f;p.right.rate_dps=.7560334f;
  r.wheel_cycle_guard_.limit(1,-602.23f,true,4449,28);r.roller_obj.write_ok=mode!=2;
  assert(r.walking_energy_current_.prepare(.031652216f));r.simulated_goal_ma=341.34189f;
  Event e;e.zero_cross_time_ms=4869;e.zero_cross_rate_dps=-18.3505f;e.zero_cross_abs_rate_dps=18.3505f;
  e.detector_angle_after_deg=3.97138f;e.physical_next_peak_side=-1;
  e.previous_peak_time_ms=4670;e.previous_peak_amplitude_deg=7.26871f;e.target_peak_deg=8;
  e.pre_input_wheel_speed_valid=true;e.pre_input_wheel_speed_age_us=8107;e.pre_input_wheel_speed_rpm=-1.79f;
  e.i0_estimated_mA=.7349f;e.vbat_mV=7770;
  bool healthy=false;assert(r.tryWalkingEnergy(e,4869,&healthy));
  const auto a=r.walking_energy_audit_[0];
  assert(a.arc_foot_source==1 && a.base_aid_ms==15 && a.main_reserve_ms==20);
  assert(a.guarded_ms==(mode==0?15:34));
  if(mode==2){
    assert(!e.output_executed && !a.executed && !r.walking_half_cycle_budget_.aidUsed());
    assert(r.walking_half_cycle_budget_.remaining()==80);
    continue;
  }
  assert(healthy && a.executed && e.output_executed && r.roller_obj.last_command==-1200);
  assert(e.pulse_width_ms==a.guarded_ms && r.walking_half_cycle_budget_.reservedMs()==a.guarded_ms);
  if (mode==1) {
    assert(a.crossing_work.zero_ms==3168 && near(a.crossing_work.transfer_ms,38.78f,.05f));
    assert(near(a.decision.request_j,.000080794f,1.e-8f) && near(a.decision.predicted_work_j,.000060935f,1.e-8f));
  }
  clock19(r,a.output_start_ms+a.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && r.walking_half_cycle_budget_.spentMs()==a.guarded_ms);
 }
 // Run 70067320, 4.760 s, and its earlier assisted 3.132 s ZERO.
 for (unsigned mode=0;mode<6;++mode) {
  ExperimentRunner r;ready19(r);r.prediction_trial=mode!=0;
  r.tilt_priority_.reset();r.tilt_priority_.peak(-1,1,4.5f);
  for (unsigned k=0;k<4;++k) {
    const int side=k%2?-1:1;const uint32_t t=100+400*k;
    tilt_priority::Choice c;c.selected=true;c.direction=side;c.width_ms=30;c.current_ma=1200;c.target_deg=4.5f;
    r.tilt_priority_.crossing(side,t);r.tilt_priority_.confirm(side,t,c,true,true,false);
    r.tilt_priority_.peak(side,t+150,4.5f);
  }
  assert(r.tilt_priority_.target()==5.f);
  const float target=lateral_energy::potential(r.lateral_energy_geometry_,5.f);
  r.walking_crossing_reference_.observe(3132,3309,mode==2?1.f:3.60f,
      mode==3?18.f:25.25346f,mode==4?target*.9f:target,true);
  r.walking_energy_peaks_[0]=4.05354f;r.walking_energy_peak_ms_[0]=4188;
  r.energy_control_autonomous_last_peak_side_=1;r.energy_control_autonomous_last_peak_ms_=4609;
  assert(r.walking_half_cycle_budget_.sourcePeak(4609));r.walking_main_reserve_.observe(-1,true,mode==5?52:31);
  r.walking_return_event_=r.stall_rescue_event_=true;
  r.walking_return_choice_.request_j=.000036798f;r.walking_return_choice_.deceleration_dps2=77.355835f;
  r.walking_return_observation_.evidence=return_observation_policy::Evidence::ObservedShape;
  r.walking_return_observation_.foot_age_ms=41;clock19(r,4760);r.walking_fore_aft_last_.angle_deg=-.183667f;
  auto& raw=r.walking_return_frame_;raw.run_id=3;raw.sequence=3286;raw.image_us=mock_us-41000;
  raw.left_deg=4.73598f;raw.right_deg=-.25711f;
  auto& p=r.periodic_foot_packet_;p.count=190;p.epoch_us=1;p.published_us=mock_us-9000;
  p.left.sequence=p.right.sequence=raw.sequence;p.left.image_us=p.right.image_us=raw.image_us;
  p.left.estimated=4.627f;p.right.estimated=-.257f;p.left.rate_dps=-3.4f;p.right.rate_dps=0;
  r.wheel_cycle_guard_.limit(1,-677.67f,true,4377,35);
  assert(r.walking_energy_current_.prepare(.031652216f));r.simulated_goal_ma=345.46289f;
  Event e;e.zero_cross_time_ms=4760;e.zero_cross_rate_dps=-18.07188f;e.zero_cross_abs_rate_dps=18.07188f;
  e.detector_angle_after_deg=5.71817f;e.physical_next_peak_side=-1;
  e.previous_peak_time_ms=4609;e.previous_peak_amplitude_deg=8.0841f;e.target_peak_deg=8;
  e.pre_input_wheel_speed_valid=true;e.pre_input_wheel_speed_age_us=1754;e.pre_input_wheel_speed_rpm=-6.84f;
  e.i0_estimated_mA=1.639f;e.vbat_mV=7860;
  bool healthy=false;assert(r.tryWalkingEnergy(e,4760,&healthy) && healthy);
  const auto& a=r.walking_energy_audit_[0];
  assert(a.executed && e.output_executed && r.roller_obj.last_command==-1200);
  assert(a.guarded_ms==(mode==1?33:28) && a.guarded_ms==e.pulse_width_ms);
  assert(r.walking_half_cycle_budget_.reservedMs()==a.guarded_ms);
  if (mode==1) assert(a.crossing_work.zero_ms==3132 && a.crossing_work.peak_ms==3309 &&
      a.crossing_work.base_ms==28 && a.crossing_work.final_ms==33 && a.requested_ms==40 &&
      e.wheel_guard_legacy_ms==33 && e.wheel_guard_extra_ms==0 && !e.wheel_guard_trial_eligible &&
      near(a.decision.request_j,.000078848f,1.e-8f) && near(a.decision.predicted_work_j,.000057333f,1.e-8f));
  if (r.prediction_trial) assert(!r.walking_crossing_reference_.zero_ms);
 }
 // 33125639 at 5.592 s. The two earlier transfers are complete observations
 // at this point. Dispatch uses the measured wheel, current, rate and sole,
 // driving the same transport, timer, abort and half-cycle ledger as the board.
 for(unsigned mode=0;mode<4;++mode) {
  ExperimentRunner r;ready19(r);r.history_trial=mode!=0;r.tilt_priority_.reset();
  r.energy_control_autonomous_last_peak_side_=1;r.energy_control_autonomous_last_peak_ms_=5438;
  assert(r.walking_half_cycle_budget_.sourcePeak(5438));r.walking_main_reserve_.observe(-1,true,48);
  const float target=lateral_energy::potential(r.lateral_energy_geometry_,4.5f);
  receiving_arc_aid::ReturnState first{1936,66,5.349f,20.643f,5.007f,-.110f,-.444f,77.21f,-1.904f,target};
  receiving_arc_aid::ReturnState second{3690,46,5.324f,19.311f,4.258f,-.084f,-.283f,129.92f,-1.906f,target};
  r.walking_return_history_.completedAid(first,2121,28,true);
  r.walking_return_history_.peak(-1,2519,3.1f,1936,2336,true);
  r.walking_return_history_.completedAid(second,3878,33,true);
  r.walking_return_history_.peak(-1,4242,2.7f,3690,4051,true);
  r.walking_return_event_=r.stall_rescue_event_=true;
  r.walking_return_choice_.request_j=.000012649f;r.walking_return_choice_.deceleration_dps2=59.75367f;
  r.walking_return_observation_.foot_age_ms=44;
  r.walking_return_observation_.evidence=return_observation_policy::Evidence::ObservedShape;
  clock19(r,5592);r.walking_fore_aft_last_.angle_deg=-.247725f;
  auto& raw=r.walking_return_frame_;raw.run_id=3;raw.sequence=1553;raw.image_us=mock_us-44000;
  raw.received_us=mock_us-23000;raw.left_deg=3.66559f;raw.right_deg=-.10185f;
  auto& p=r.periodic_foot_packet_;p.count=223;p.epoch_us=1;p.published_us=mock_us-16000;
  p.left.sequence=p.right.sequence=raw.sequence;p.left.image_us=p.right.image_us=raw.image_us;
  p.left.estimated=3.623f;p.right.estimated=-.109f;p.left.rate_dps=-2.f;p.right.rate_dps=-.4f;
  assert(r.walking_energy_current_.prepare(.031652216f));r.simulated_goal_ma=352.78424f;
  r.wheel_cycle_guard_.limit(1,-633.51f,true,5217,28);r.roller_obj.write_ok=mode!=2;
  Event e;e.zero_cross_rate_dps=-19.58054f;e.zero_cross_abs_rate_dps=19.58054f;
  e.previous_peak_time_ms=5438;e.previous_peak_amplitude_deg=7.15017f;
  e.physical_next_peak_side=-1;e.zero_cross_time_ms=5592;e.target_peak_deg=8;
  e.pre_input_wheel_speed_valid=true;e.pre_input_wheel_speed_age_us=3115;
  e.detector_angle_after_deg=4.8134f;e.i0_estimated_mA=1.46558f;
  e.vbat_mV=8040;e.pre_input_wheel_speed_rpm=-21.32f;
  bool healthy=false;assert(r.tryWalkingEnergy(e,5592,&healthy) && healthy);
  const auto a=r.walking_energy_audit_[0];
  if(mode==2){assert(!e.output_executed && !r.status_.pulse_active && !r.walking_half_cycle_budget_.aidUsed());
    assert(r.walking_half_cycle_budget_.remaining()==80);continue;}
  assert(a.executed && e.output_executed && r.status_.pulse_active && r.roller_obj.last_command==-1200);
  assert(a.guarded_ms==(r.history_trial?24:19) && e.pulse_width_ms==a.guarded_ms);
  assert(r.walking_half_cycle_budget_.reservedMs()==a.guarded_ms && r.walking_half_cycle_budget_.aidUsed());
  if(r.history_trial){assert(a.history.limit_ms==28 && a.history_base_ms==19 && a.history_final_ms==24);
    assert(a.main_reserve_ms==48 && a.history.first_peak_ms==2519 && a.history.second_peak_ms==4242);}
  const unsigned elapsed=mode==3?6:a.guarded_ms;
  clock19(r,a.output_start_ms+elapsed);
  if(mode==3)r.requestEmergencyStop("test");else r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && r.walking_half_cycle_budget_.spentMs()==elapsed);
  if(mode==3)assert(r.walking_energy_audit_[0].completion_reason==3 &&
      !r.walking_return_history_.compare(a.history_state,5598).limit_ms);
 }
#endif
#if WALKING_RIGHT_ARRIVAL
 // Measured 33125639, 1.705 s ZERO. The body reached +7.95 deg after
 // the original 54 ms request. Feed its pre-command values to live dispatch.
 {ExperimentRunner r;ready19(r,4.56917f,3.86125f);r.tilt_priority_.reset();
  r.energy_control_autonomous_last_peak_ms_=1505;
  r.walking_energy_peak_ms_[1]=1070;
  assert(r.walking_half_cycle_budget_.sourcePeak(1505));
  assert(r.walking_energy_current_.prepare(.031652f));
  r.simulated_goal_ma=353.6989f;clock19(r,1708);
  Event e;e.zero_cross_rate_dps=e.zero_cross_abs_rate_dps=25.5256f;
  e.previous_peak_time_ms=1505;e.previous_peak_amplitude_deg=3.86125f;
  e.physical_next_peak_side=1;e.zero_cross_time_ms=1705;e.target_peak_deg=8;
  e.pre_input_wheel_speed_valid=true;e.pre_input_wheel_speed_age_us=2000;
  e.detector_angle_after_deg=.06943f;e.i0_estimated_mA=-2.332f;
  e.vbat_mV=8040;e.pre_input_wheel_speed_rpm=-390.27f;
  bool healthy=false;
  assert(r.tryWalkingEnergy(e,1708,&healthy) && healthy && e.output_executed);
  const auto& a=r.walking_energy_active_pulse_;
  assert(a.right_arrival.eligible && a.requested_ms==54 && a.right_base_ms==54);
  assert(e.pulse_width_ms==23 && a.guarded_ms==23 && r.walking_half_cycle_budget_.reservedMs()==23);
  assert(a.right_arrival.original_j>a.right_final_j && a.right_base_q>a.decision.q_mas);
 }
#if WALKING_RETURN_HISTORY
 // Recorded final right-going ZERO in 41749536, after startup advanced to five degrees.
 for(bool active : {false,true}) {
   ExperimentRunner r;ready19(r,4.92876f,3.06026f);r.transfer_carry=active;
   r.tilt_priority_.reset();r.tilt_priority_.peak(-1,1,4.5f);
   for (unsigned k=0;k<4;++k) {
     const int side=k%2?-1:1;const uint32_t t=100+400*k;
     tilt_priority::Choice choice;choice.selected=true;choice.direction=side;choice.width_ms=30;
     choice.current_ma=1200;choice.target_deg=4.5f;
     r.tilt_priority_.crossing(side,t);r.tilt_priority_.confirm(side,t,choice,true,true,false);
     r.tilt_priority_.peak(side,t+150,4.5f);
   }
   assert(r.tilt_priority_.target()==5.f);
   r.energy_control_autonomous_last_peak_ms_=5153;r.walking_energy_peak_ms_[1]=4684;
   // Restore the recorded causal arrival correction, which limited the
   // inherited proposal to 40 ms before the right-arrival fit was evaluated.
   const float target=lateral_energy::potential(r.lateral_energy_geometry_,5.f);
   for (uint32_t peak : {3800u,4684u})
     r.walking_arrival_feedback_.observe(1,peak,.0005f+.000096548f,.0005f,0,target,true);
   assert(r.walking_half_cycle_budget_.sourcePeak(5153));
   assert(r.walking_energy_current_.prepare(.031652f));
   r.simulated_goal_ma=337.219f;clock19(r,5314);
   Event e;e.zero_cross_rate_dps=e.zero_cross_abs_rate_dps=28.0865f;
   e.previous_peak_time_ms=5153;e.previous_peak_amplitude_deg=3.06026f;
   e.physical_next_peak_side=1;e.zero_cross_time_ms=5314;e.target_peak_deg=8;
   e.pre_input_wheel_speed_valid=true;e.pre_input_wheel_speed_age_us=2000;
   e.detector_angle_after_deg=.0373f;e.i0_estimated_mA=-7.7607f;
   e.vbat_mV=7680;e.pre_input_wheel_speed_rpm=-730.97f;
   bool healthy=false;
   assert(r.tryWalkingEnergy(e,5314,&healthy) && healthy && e.output_executed);
   const auto& a=r.walking_energy_active_pulse_;
   assert(a.right_arrival_checked==active);
   if(active) assert(a.right_arrival.eligible && a.guarded_ms==26 && a.right_base_ms==40);
   else assert(a.guarded_ms==40);
 }
#endif
 // Same fresh real-ZERO request, routed through normal transport and timer.
 for(unsigned mode=0;mode<7;++mode){
   ExperimentRunner r;ready19(r,4.56f,3.86f);
   if(mode!=3)r.tilt_priority_.reset();
   if(mode==1)r.small_step=true;
   if(mode==4)r.roller_obj.write_ok=false;
   if(mode==5)r.walking_fore_aft_last_.allow_output=false;
   if(mode==6)confirmed_right_weak(r);
   if(mode==5)r.acceptMotionCrossing(false,1200,26,-.01f,.01f,1,1200);
   else main19(r,1200,mode==2?18.f:26.f,.01f);
   const auto a=r.walking_energy_audit_[0];
   if(mode==1 || mode==3){assert(!a.right_arrival_checked && a.executed);continue;}
   if(mode==5){assert(!a.right_arrival_checked && !a.executed);continue;}
   assert(a.right_arrival_checked);
   if(mode==2){assert(!a.right_arrival.eligible && a.right_arrival.reason==right_arrival_energy::Reason::OutsideSupport);continue;}
   assert(a.right_arrival.eligible && a.right_arrival.reason==right_arrival_energy::Reason::Reduced);
   assert(a.right_base_ms>a.guarded_ms && a.guarded_ms>0 && a.guarded_ms<=a.right_arrival.width_ms);
   assert(a.right_arrival.original_j>a.right_final_j && a.right_base_q>a.decision.q_mas);
   if(mode==4){assert(!a.executed && !r.status_.pulse_active && !r.walking_half_cycle_budget_.mainUsed());continue;}
   assert(a.executed && r.status_.pulse_active && a.guarded_ms==r.last_finished_event.pulse_width_ms);
   clock19(r,a.output_start_ms+a.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
   assert(!r.status_.pulse_active && r.walking_half_cycle_budget_.spentMs()==a.guarded_ms);
 }
 {ExperimentRunner r;ready19(r,2.6f,3.f);r.tilt_priority_.reset();main19(r,1200,39,.01f);
  const auto a=r.walking_energy_audit_[0];
  assert(a.right_arrival.eligible && a.right_arrival.reason==right_arrival_energy::Reason::Coast);
  assert(!a.executed && a.decision.coast && a.decision.unmet_j>0 && a.decision.predicted_work_j==0);
  assert(r.walking_half_cycle_budget_.mainUsed() && r.walking_half_cycle_budget_.spentMs()==0 && !r.status_.pulse_active);
 }
#endif
#if WALKING_SMALL_STEP_AB
 // A v14 partial contribution and a turn3 defer on the same state.
 {ExperimentRunner r;ready19(r,6.47749f,5.21523f);r.small_step=true;
  positive_bias(r,.0001457f);confirmed_right_weak(r);
  r.tryAngleEarlyCandidate(1200,mock_us,-1.35f,39.2354f); // ~34 ms before centre.
  assert(!r.status_.pulse_active && !r.walking_energy_count_);
  clock19(r,1206);
  r.predicted_current_end_ms_=mock_ms;r.predicted_signed_current_end_mA_=-3.9053f;
  r.tryAngleEarlyCandidate(1206,mock_us,-.99409f,39.2354f); // ~25 ms before centre.
  const auto a=r.walking_energy_audit_[0];
  assert(a.executed && a.optional && r.status_.pulse_active && r.last_finished_event.work_control_branch==19);
  assert(a.guarded_ms==15 && a.early_budget_admitted && a.decision.unmet_j>0 && a.decision.q_mas>0);
  assert(a.arrival_bias_j==0 && a.turn_adjustment_j==0 && r.walking_half_cycle_budget_.mainUsed());
  clock19(r,a.output_start_ms+16);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && r.walking_half_cycle_budget_.spentMs()==16);
  const auto sent=r.roller_obj.writes;main19(r,1240,35);assert(r.roller_obj.writes==sent);
 }
 {ExperimentRunner r;ready19(r);r.small_step=true;
  r.tryAngleEarlyCandidate(1200,mock_us,-.65f,39.2354f); // Already within 20 ms.
  assert(!r.walking_energy_count_ && !r.status_.pulse_active);
  main19(r,1220,31);assert(r.status_.pulse_active);
 }
 // Zero work at the early opportunity keeps the real crossing available.
 {ExperimentRunner r;ready19(r);r.small_step=true;
  r.acceptOptionalEarlyMotion(1200,90,-1.f);
  assert(!r.walking_energy_audit_[0].executed && !r.walking_energy_audit_[0].early_budget_admitted);
  preserved(r);
  main19(r,1240,25,.15f);const auto& a=r.walking_energy_active_pulse_;
  assert(a.executed && !a.optional && r.last_finished_event.work_control_branch==19);
  assert(a.decision.potential_j==0 && a.guarded_ms>15);
 }
 // The opt-in comparison retains machine protection, duplicate suppression,
 // transport-failure handling and causal freshness.
 for(unsigned mode=0;mode<4;++mode){
  ExperimentRunner r;ready19(r);r.small_step=true;
  if(mode==0)r.walking_fore_aft_last_.allow_output=false;
  if(mode==1)r.energy_control_autonomous_last_motion_sample_us_=mock_us-11000;
  if(mode==2)r.roller_obj.write_ok=false;
  if(mode==3)r.walking_return_event_=r.stall_rescue_event_=true;
  if(mode==3)r.acceptMotionCrossing(true,1200,-15,4.05f,4.f,1,1200);
  else r.acceptOptionalEarlyMotion(1200,39.2354f,-.99409f);
  assert(!r.status_.pulse_active && !r.walking_energy_audit_[0].executed);
  assert(!r.walking_half_cycle_budget_.mainUsed() && r.walking_half_cycle_budget_.spentMs()==0);
  if(mode==2)assert(r.status_.emergency_stop);
 }
#endif
#if SUPPORT_TRANSFER_STALL_V3
#if WALKING_RETURN_HISTORY
 // Run 33406765. The first 43 ms aid was accepted and finished. Reproduce
 // the measured post-release packet pair on the production observer and
 // driver path. Only the high-speed trace after a new command is synthetic.
 for(unsigned mode=0;mode<4;++mode) {
  ExperimentRunner r;ready19(r);r.transfer_carry=r.transfer_priority=true;
  r.continuation_priority=mode!=0;r.tilt_priority_.reset();r.tilt_priority_.peak(-1,1,4.5f);
  for(unsigned k=0;k<8;++k){
    const int side=k%2?-1:1;const uint32_t t=100+400*k;
    tilt_priority::Choice c;c.selected=true;c.direction=side;c.width_ms=30;c.current_ma=1200;c.target_deg=4.5f;
    r.tilt_priority_.crossing(side,t);r.tilt_priority_.confirm(side,t,c,true,true,false);
    r.tilt_priority_.peak(side,t+150,4.5f);
  }
  assert(r.tilt_priority_.target()==5.5f);
  r.energy_control_autonomous_last_peak_side_=1;r.energy_control_autonomous_last_peak_ms_=5633;
  r.energy_control_autonomous_last_peak_amplitude_deg_=8.70206f;
  r.walking_energy_peaks_[0]=4.17281f;r.walking_energy_peak_ms_[0]=5209;
  auto& budget=r.walking_half_cycle_budget_;assert(budget.sourcePeak(5633));
  assert(budget.accepted(half_cycle_energy_budget::Kind::ReturnAid,43) && budget.complete(43));
  r.stall_rescue_attempted_peak_ms_=5633;
  r.walking_post_aid_.arm(5633,5832,18.3167877f,96.903e-6f);
  r.wheel_cycle_guard_.limit(1,-620.46f,true,5401,44);
  assert(r.walking_energy_current_.prepare(.031652216f));r.simulated_goal_ma=352.78424f;
  for(bool second:{false,true}) {
    const uint32_t t=second?5927:5903;clock19(r,t);
    auto& p=r.periodic_foot_packet_;auto& f=r.walking_return_frame_;
    p.epoch_us=800000;p.count=second?237:236;p.scheduled_us=p.epoch_us+25000u*p.count;
    p.published_us=p.epoch_us+(second?5925997u:5900803u);
    f.run_id=r.status_.run_id;f.sequence=second?1607:1606;f.image_us=p.published_us-(second?39195u:34257u);
    f.received_us=p.published_us;f.frame_ms=(f.image_us-p.epoch_us)/1000;f.ready_ms=(f.received_us-p.epoch_us)/1000;
    f.timestamp_valid=f.frame_valid=f.zero_ready=f.left_detected=f.right_detected=f.left_range_ok=f.right_range_ok=true;
    p.left.sequence=p.right.sequence=f.sequence;p.left.image_us=p.right.image_us=f.image_us;
    f.left_deg=p.left.measured=second?3.542f:4.290f;f.right_deg=p.right.measured=second?-.16f:-.12f;
    p.left.estimated=second?3.080f:4.274f;p.right.estimated=f.right_deg;
    r.transfer_packet_=p.count;r.transfer_previous_sample_us_=mock_us;
    r.transfer_acceleration_dps2_=second?112.299f:172.4334f;r.transfer_post_i0_ma_=second?83.f:150.f;
    r.walking_fore_aft_last_.angle_deg=.2511f;
    assert(r.observeInwardStallRescue(t,false,false,second?2.544f:3.053f,
        second?-18.93353f:-21.632f)==(second && mode!=0));
  }
  if(!mode)continue;
  const auto& obs=r.walking_return_observation_;
  assert(obs.evidence==return_observation_policy::Evidence::ContinuationShortfall && obs.terminal_deg<0);
  r.stall_rescue_event_=true;r.roller_obj.write_ok=mode!=3;
  Event e;e.physical_next_peak_side=-1;e.zero_cross_time_ms=5927;e.target_peak_deg=8;
  e.previous_peak_time_ms=5633;e.previous_peak_amplitude_deg=8.70206f;e.detector_angle_after_deg=2.544f;
  e.zero_cross_rate_dps=-18.93353f;e.zero_cross_abs_rate_dps=-e.zero_cross_rate_dps;
  e.vbat_mV=8020;e.i0_estimated_mA=-83;e.pre_input_wheel_speed_valid=true;
  e.pre_input_wheel_speed_age_us=1000;e.pre_input_wheel_speed_rpm=-310.98f;
  bool healthy=false;assert(r.tryWalkingEnergy(e,5927,&healthy));
  const auto a=r.walking_energy_audit_[0];
  assert(a.return_evidence==8 && a.post_cap_ms==37 && a.requested_ms==29 && a.guarded_ms==28);
  assert(near(a.return_deceleration_dps2,112.299f) && near(a.post_release_deceleration_dps2,172.4334f));
  assert(std::fabs(a.return_work_j-43.91e-6f)<.12e-6f && std::fabs(a.post_increment_j-43.06e-6f)<.12e-6f);
  if(mode==3){assert(!a.executed && budget.remaining()==37 && !budget.active());continue;}
  assert(healthy && a.executed && r.roller_obj.last_command==-1200 && budget.reservedMs()==28);
  unsigned elapsed=a.guarded_ms;
  if(mode==2){
    for(unsigned offset:{2u,4u,5u,8u}) {
      clock19(r,a.output_start_ms+offset);
      r.energy_control_autonomous_previous_detector_test_ms_=a.output_start_ms+offset-2;
      const float rate=offset<=4?-35.f:-45.f;
      r.energy_control_autonomous_previous_detector_rate_dps_=rate;
      r.processCrossingSample(mock_ms,mock_us,2.40f,2.35f,rate);
      assert(r.status_.pulse_active==(offset<8));
    }
    elapsed=8;
  }else{clock19(r,a.output_start_ms+elapsed);r.updateEnergyControlAutonomousPulse(mock_ms);}
  const auto& final=r.walking_energy_active_pulse_;
  assert(!r.status_.pulse_active && final.completion_reason==(mode==2?7:1));
  assert(final.post_elapsed_increment_j>0 && budget.remaining()==37-elapsed && budget.allowMain(5633));
  assert(!budget.allowPostAid(5633));
 }
 // 33863489. Feed the actual post-second-pulse samples into the production
 // observer and output path. Only walk6 may reserve the third pulse.
 for(bool recovery:{false,true}) {
  ExperimentRunner r;ready19(r);r.transfer_carry=r.continuation_priority=true;r.recovery_profile=recovery;
  r.energy_control_autonomous_last_peak_side_=1;r.energy_control_autonomous_last_peak_ms_=19395;
  r.energy_control_autonomous_last_peak_amplitude_deg_=8.8307f;
  r.walking_energy_peaks_[0]=2.02386f;r.walking_energy_peak_ms_[0]=19034;
  auto& b=r.walking_half_cycle_budget_;
  assert(b.sourcePeak(19395) && b.accepted(half_cycle_energy_budget::Kind::ReturnAid,37) && b.complete(37));
  assert(b.accepted(half_cycle_energy_budget::Kind::PostAid,18) && b.complete(18));
  r.walking_post_aid_.armRecheck(19395,19724,83.115e-6f,211.208725f);
  r.stall_rescue_attempted_peak_ms_=19395;
  assert(r.walking_energy_current_.prepare(.031652216f));
  for(bool later:{false,true}) {
   const unsigned t=later?19753:19728;clock19(r,t);
   auto& p=r.periodic_foot_packet_;auto& f=r.walking_return_frame_;
   p.epoch_us=800000;p.count=later?790:789;p.scheduled_us=p.epoch_us+25000u*p.count;
   p.published_us=p.scheduled_us+1000;
   f.run_id=r.status_.run_id;f.sequence=p.count;
   f.image_us=p.scheduled_us-(later?37831u:33237u);f.received_us=p.published_us;
   f.frame_ms=(f.image_us-p.epoch_us)/1000;f.ready_ms=(f.received_us-p.epoch_us)/1000;
   f.timestamp_valid=f.frame_valid=f.zero_ready=f.left_detected=f.right_detected=f.left_range_ok=f.right_range_ok=true;
   p.left.sequence=p.right.sequence=f.sequence;p.left.image_us=p.right.image_us=f.image_us;
   f.left_deg=p.left.measured=later?3.07882f:3.15718f;f.right_deg=p.right.measured=later?-.15835f:-.09711f;
   p.left.estimated=later?2.98244f:2.89656f;p.right.estimated=later?-.15835f:-.08764f;
   r.transfer_packet_=p.count;r.transfer_previous_sample_us_=mock_us;
   r.transfer_acceleration_dps2_=later?209.659f:-175.3229f;r.transfer_post_i0_ma_=later?107.f:NAN;
   r.walking_fore_aft_last_.angle_deg=.25f;
   assert(r.observeInwardStallRescue(t,false,false,later?3.129997f:3.286819f,
       later?-10.20007f:-15.41953f)==(recovery && later));
  }
  if(!recovery)continue;
  const auto& observation=r.walking_return_observation_;assert(observation.evidence==return_observation_policy::Evidence::RecheckedShortfall);
  r.stall_rescue_event_=true;
  Event e;e.physical_next_peak_side=-1;e.zero_cross_time_ms=19753;e.target_peak_deg=8;
  e.previous_peak_time_ms=19395;e.previous_peak_amplitude_deg=8.8307f;e.detector_angle_after_deg=3.129997f;
  e.zero_cross_rate_dps=-10.20007f;e.zero_cross_abs_rate_dps=-e.zero_cross_rate_dps;
  e.vbat_mV=7510;e.i0_estimated_mA=-107;e.pre_input_wheel_speed_valid=true;
  e.pre_input_wheel_speed_age_us=1000;e.pre_input_wheel_speed_rpm=0;
  bool healthy=false;assert(r.tryWalkingEnergy(e,19753,&healthy));
  const auto a=r.walking_energy_active_pulse_;
  assert(healthy && a.executed && a.return_evidence==9 && a.guarded_ms>0 && a.guarded_ms<=25);
  assert(r.roller_obj.last_command==-1200 && b.reservedMs()==a.guarded_ms);
  clock19(r,a.output_start_ms+a.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && !b.allowRecheck(19395) && b.allowMain(19395));
  assert(b.remaining()==25-a.guarded_ms);
 }
 // Run 37339215: both observed foot/IMU frames that triggered the final
 // 2 ms aid, including the prior main's actual 78 ms duration.
 for(unsigned mode=0;mode<5;++mode) {
  ExperimentRunner r;ready19(r);r.tilt_priority_.reset();r.transfer_carry=true;r.transfer_priority=mode!=0;
  r.energy_control_autonomous_last_peak_side_=1;r.energy_control_autonomous_last_peak_ms_=2861;
  r.energy_control_autonomous_last_peak_amplitude_deg_=6.33608f;
  r.walking_energy_peaks_[0]=3.96122f;r.walking_energy_peak_ms_[0]=2441;
  assert(r.walking_half_cycle_budget_.sourcePeak(2861));
  r.walking_main_reserve_.observe(-1,false,mode==4?80:78);
  r.wheel_cycle_guard_.limit(1,-608.98f,true,2639,20);
  assert(r.walking_energy_current_.prepare(.031652216f));r.simulated_goal_ma=349.58191f;
  const unsigned epoch=800000u;
  for(bool second:{false,true}) {
    const unsigned t=second?3129:3104;clock19(r,t);
    auto& f=r.walking_return_frame_;auto& p=r.periodic_foot_packet_;
    p.epoch_us=epoch;p.count=second?125:124;p.scheduled_us=epoch+25000u*p.count;
    p.published_us=epoch+(second?3127684:3101752);
    f.run_id=r.status_.run_id;f.sequence=second?1649:1647;
    f.image_us=p.published_us-(second?31691:46268);
    f.received_us=p.published_us;
    f.frame_ms=(f.image_us-epoch)/1000;f.ready_ms=(f.received_us-epoch)/1000;
    f.timestamp_valid=f.frame_valid=f.zero_ready=f.left_detected=f.right_detected=f.left_range_ok=f.right_range_ok=true;
    f.left_deg=second?1.85704f:1.87887f;f.right_deg=second?-.17128f:-.16319f;
    p.left.sequence=p.right.sequence=f.sequence;p.left.image_us=p.right.image_us=f.image_us;
    p.left.measured=f.left_deg;p.right.measured=f.right_deg;
    r.transfer_packet_=p.count;r.transfer_previous_sample_us_=mock_us;
    r.transfer_acceleration_dps2_=second?93.27908f:84.01647f;
    r.walking_fore_aft_last_.angle_deg=-.2372f;
    assert(r.observeInwardStallRescue(t,false,false,second?1.772745f:2.12006f,
          second?-12.4978828f:-14.76018f)==second);
  }
  assert(r.walking_return_observation_.evidence==return_observation_policy::Evidence::MeasuredArcShortfall &&
         near(r.walking_return_observation_.previous_arc_deceleration_dps2,84.01647f));
  r.stall_rescue_event_=true;r.roller_obj.write_ok=mode!=2;
  Event e;e.physical_next_peak_side=-1;e.zero_cross_time_ms=3129;e.target_peak_deg=8;
  e.previous_peak_time_ms=2861;e.previous_peak_amplitude_deg=6.33608f;e.detector_angle_after_deg=1.772745f;
  e.zero_cross_rate_dps=-12.4978828f;e.zero_cross_abs_rate_dps=-e.zero_cross_rate_dps;
  e.vbat_mV=7950;e.i0_estimated_mA=.1991f;e.pre_input_wheel_speed_valid=true;
  e.pre_input_wheel_speed_age_us=1000;e.pre_input_wheel_speed_rpm=-94.64f;
  bool healthy=false;assert(r.tryWalkingEnergy(e,3129,&healthy) && healthy);
  const auto a=r.walking_energy_audit_[0];
  assert(a.return_evidence==5 && a.main_reserve_ms==(mode==4?80:78));
  assert(std::fabs(a.return_work_j-36.644e-6f)<.01e-6f);
  if(mode==0){assert(a.executed && a.guarded_ms==2 && a.decision.predicted_work_j<.19e-6f);continue;}
  assert(a.arc_priority.base_ms==(mode==4?0:2) && a.arc_priority.base_work_j<.19e-6f);
  assert(a.arc_priority.zero_work_j>9e-6f && a.arc_priority.zero_work_j<10e-6f);
  assert(a.guarded_ms==25 && a.requested_ms==31 && a.requested_ms==a.arc_priority.cap_ms);
  assert(std::fabs(a.decision.predicted_work_j-24.725e-6f)<.01e-6f && a.decision.charge_supported);
  if(mode==2){assert(!a.executed && r.walking_half_cycle_budget_.remaining()==80);continue;}
  assert(a.executed && r.roller_obj.last_command==-1200);
  unsigned elapsed=a.guarded_ms;
  if(mode==3){
    elapsed=8;clock19(r,a.output_start_ms+elapsed);
    r.energy_control_autonomous_previous_detector_test_ms_=a.output_start_ms+6;
    r.energy_control_autonomous_previous_detector_rate_dps_=1.2f;
    r.processCrossingSample(mock_ms,mock_us,1.20f,1.21f,2.1f);
    assert(r.walking_energy_active_pulse_.completion_reason==6);
  }else{
    clock19(r,a.output_start_ms+elapsed);r.updateEnergyControlAutonomousPulse(mock_ms);
    assert(r.walking_energy_active_pulse_.completion_reason==1);
  }
  assert(!r.status_.pulse_active && r.walking_half_cycle_budget_.remaining()==80-elapsed);
  assert(r.walking_half_cycle_budget_.allowMain(2861));
  if(mode==1)std::cout<<"37339215: reserve 78 ms, old=2, new request="<<a.requested_ms
       <<" ms, guarded="<<a.guarded_ms<<" ms, old work="<<a.arc_priority.base_work_j*1e6f
       <<" uJ, zero minimum="<<a.arc_priority.zero_work_j*1e6f
       <<" uJ, new work="<<a.decision.predicted_work_j*1e6f<<" uJ"<<std::endl;
 }
 // 195727101, final right peak. For the unexecuted event use the archived
 // shadow current/voltage and the last RPM delivered before capture. The
 // archived snapshots give fresh IMU derivatives but not their exact age.
 for(bool forecast:{false,true}) {
  ExperimentRunner r;ready19(r);r.tilt_priority_.reset();r.prediction_trial=forecast;
  r.energy_control_autonomous_last_peak_side_=1;r.energy_control_autonomous_last_peak_ms_=3739;
  r.energy_control_autonomous_last_peak_amplitude_deg_=6.83069f;
  assert(r.walking_half_cycle_budget_.sourcePeak(3739));
  r.walking_main_reserve_.observe(-1,true,52);r.walking_main_reserve_.observe(-1,false,80);
  r.wheel_cycle_guard_.limit(1,-751.6f,true,3519,22);
  assert(r.walking_energy_current_.prepare(.0316522f));r.simulated_goal_ma=343.6316f;
  auto sample=[&](bool second) {
    const unsigned t=second?3977:3951, slot=second?159:158;
    clock_at(r,t);
    const unsigned epoch=800000u;
    mock_us=epoch+(second?3976337:3951096);r.energy_control_autonomous_last_motion_sample_us_=mock_us;
    refresh19(r);
    auto& f=r.walking_return_frame_;f.run_id=r.status_.run_id;f.sequence=second?6133:6131;
    f.image_us=epoch+(second?3947915:3906871);f.received_us=epoch+(second?3974906:3935961);
    f.frame_ms=(f.image_us-epoch)/1000;f.ready_ms=(f.received_us-epoch)/1000;
    f.timestamp_valid=f.frame_valid=f.zero_ready=f.left_detected=f.right_detected=f.left_range_ok=f.right_range_ok=true;
    f.left_deg=second?2.54249f:2.77112f;f.right_deg=second?-.16792f:-.19631f;
    auto& p=r.periodic_foot_packet_;p.epoch_us=epoch;p.count=slot;p.scheduled_us=epoch+25000u*slot;
    p.published_us=epoch+(second?3975128:3950649);
    p.left.sequence=p.right.sequence=f.sequence;p.left.image_us=p.right.image_us=f.image_us;
    p.left.measured=f.left_deg;p.right.measured=f.right_deg;
    r.transfer_packet_=slot;r.transfer_previous_sample_us_=mock_us;
    r.transfer_acceleration_dps2_=second?108.4528f:149.6926f;
    r.walking_fore_aft_last_.angle_deg=second?-.5500403f:-.6988953f;
    return r.observeInwardStallRescue(t,false,false,second?3.329228f:3.649064f,second?-10.25376f:-12.96226f);
  };
  assert(!sample(false));assert(sample(true)==forecast);
  if(!forecast) continue;
  r.stall_rescue_event_=true;
  Event e;e.physical_next_peak_side=-1;e.zero_cross_time_ms=3977;e.target_peak_deg=8;
  e.previous_peak_time_ms=3739;e.previous_peak_amplitude_deg=6.83069f;e.detector_angle_after_deg=3.329228f;
  e.zero_cross_rate_dps=-10.25376f;e.zero_cross_abs_rate_dps=10.25376f;
  e.i0_estimated_mA=0;e.vbat_mV=7820;e.pre_input_wheel_speed_rpm=-168.15f;
  e.pre_input_wheel_speed_age_us=1761;e.pre_input_wheel_speed_valid=true;
  bool healthy=false;assert(r.tryWalkingEnergy(e,3977,&healthy) && healthy && e.output_executed);
  const auto a=r.walking_energy_active_pulse_;
  assert(a.return_evidence==6 && a.executed && r.roller_obj.last_command==-1200);
  assert(near(a.return_work_j,69.634e-6f,1e-8f) && near(a.decision.predicted_work_j,14.489e-6f,1e-8f));
  assert(a.envelope_before_ms==80 && a.main_reserve_ms==52 && a.requested_ms==28 && a.guarded_ms==21);
  assert(e.pulse_width_ms==21 && r.walking_half_cycle_budget_.aidUsed());
  assert(!r.walking_half_cycle_budget_.mainUsed() && r.walking_half_cycle_budget_.reservedMs()==21);
  clock19(r,3998);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && r.walking_half_cycle_budget_.remaining()==59);
 }
#endif
 // A measured shortfall can spend only the part of this half-cycle left after
 // reserving a completed main pulse on the same side. Exercise real dispatch.
 for(unsigned mode=0;mode<4;++mode){
  ExperimentRunner r;ready19(r);r.energy_control_autonomous_last_peak_side_=1;
  if(mode!=2)r.walking_main_reserve_.observe(-1,true,mode==1?80:62);
  if(mode==3)r.roller_obj.write_ok=false;
  r.walking_return_event_=r.stall_rescue_event_=true;
  r.walking_return_choice_.request_j=.00009f;r.walking_return_choice_.deceleration_dps2=75;
  r.walking_return_observation_.evidence=return_observation_policy::Evidence::MeasuredArcShortfall;
  r.acceptMotionCrossing(true,1200,-15,1.7f,1.65f,1,1200);
  auto a=r.walking_energy_audit_[0];
  assert(a.return_event && a.return_evidence==5 && a.return_work_j>0);
  if(mode!=0){
   assert(!a.executed && !r.status_.pulse_active && r.walking_half_cycle_budget_.remaining()==80);
   if(mode!=3)assert(a.main_reserve_ms==80 && a.arc_aid.reason==receiving_arc_aid::Reason::NoMainRoom);
   continue;
  }
  assert(a.executed && a.side==-1 && a.main_reserve_ms==62 && a.guarded_ms>0 && a.guarded_ms<=18);
  r.walking_return_event_=r.stall_rescue_event_=false;
  clock19(r,a.output_start_ms+a.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(!r.status_.pulse_active && r.walking_half_cycle_budget_.remaining()>=62 && !r.walking_half_cycle_budget_.mainUsed());
  main19(r,1400,-25);
  assert(r.status_.pulse_active && r.walking_half_cycle_budget_.mainUsed());
 }
#endif
#if WALKING_TURN_OBSERVER
 turn_main_response();
#endif
#if SUPPORT_TRANSFER_CARRY2
 {
  receiving_arc_aid::Input shape;shape.side=-1;shape.observed_shape=true;shape.body_deg=4;
  shape.speed_dps=15;shape.decel_dps2=180;shape.fore_aft_deg=0;
  shape.left_deg=shape.left_est=16;shape.right_deg=shape.right_est=1;
  shape.left_rate=shape.right_rate=0;shape.base_j=.000061f;shape.target_j=.001f;
  auto result=receiving_arc_aid::evaluate(shape);
  assert(result.reason==receiving_arc_aid::Reason::Eligible && result.terminal_deg<0 && near(result.horizon_s,.15f,1e-6f));
  shape.left_rate=-80;shape.right_rate=10;
  assert(receiving_arc_aid::evaluate(shape).reason==receiving_arc_aid::Reason::ShapeReturning);
  shape.left_rate=shape.right_rate=0;shape.left_est=3;shape.right_est=0;shape.body_deg=8;
  assert(receiving_arc_aid::evaluate(shape).reason==receiving_arc_aid::Reason::UncertainPivot);
  shape.left_est=16;shape.fore_aft_deg=11;
  assert(receiving_arc_aid::evaluate(shape).reason==receiving_arc_aid::Reason::OutsideModel);
 }
 // Same mechanical event with a recent slot, an expired slot with a newer
 // causal paired image, missing identity, no main history, or no shape.
 unsigned arc_cases=9;
#if SUPPORT_TRANSFER_ARC_FEEDBACK
 arc_cases=15;
 {
  receiving_arc_aid::ArrivalFeedback feedback;
  lateral_energy::Geometry geometry;
  for (int invalid=0;invalid<4;++invalid) {
   feedback.completedAid(200,290,-1.89f,32,.000058f);
   feedback.peak(geometry,invalid==0?1:-1,450,invalid==1?2.f:1.59f,invalid==2?201:200,310,invalid!=3);
   assert(!feedback.recent(500));
  }
  feedback.completedAid(200,290,-1.89f,32,.000058f);
  feedback.peak(geometry,-1,450,1.59f,200,310,true);
  assert(!feedback.recent(449) && feedback.recent(3450) && !feedback.recent(3451));
  feedback.completedAid(500,590,-1.89f,32,0);
  assert(!feedback.recent(591));
 }
#endif
 for(unsigned mode=0;mode<arc_cases;++mode){
  ExperimentRunner r;ready19(r);r.energy_control_autonomous_last_peak_side_=1;
#if WALKING_TURN_OBSERVER
  confirmed_right_weak(r);
#endif
  r.walking_return_event_=r.stall_rescue_event_=true;
  r.walking_return_choice_.request_j=.000061f;r.walking_return_choice_.deceleration_dps2=180;
  r.walking_return_observation_.evidence=return_observation_policy::Evidence::ObservedShape;
  r.walking_return_observation_.foot_age_ms=36;
  auto& est=periodicFeet.estimator;est.start(mock_us-200000);
  for(int i=0;i<4;++i){
   const auto image=mock_us-96000+i*20000;
   est.observe(100+i,image,image+18000,true,true,true,16,true,true,1);
   if(i==2)assert(est.publish(mock_us-(mode>=7?24000:26000)));
  }
  auto& raw=r.walking_return_frame_;raw.run_id=3;raw.left_deg=16;raw.right_deg=1;
  raw.image_us=mock_us-36000;raw.received_us=mock_us-18000;raw.sequence=103;
  if(mode==0 || mode==3 || mode==4 || mode==6)assert(est.publish(mock_us-900));
  r.periodic_foot_packet_=est.packet;
  if(mode!=3)r.walking_main_reserve_.observe(-1,true,mode>=9?10:40);
#if SUPPORT_TRANSFER_ARC_FEEDBACK
  if(mode>=9) {
   r.walking_arc_feedback_.completedAid(350,500,-1.89f,mode==12?12:72,mode==11?.000012f:.0003f);
   r.walking_arc_feedback_.peak(r.lateral_energy_geometry_,-1,600,1.45f,350,560,mode!=13);
   if(mode==14)r.walking_main_reserve_.observe(-1,true,78);
  }
#endif
  if(mode==2)++raw.sequence;
  if(mode==4)r.walking_return_observation_.evidence=return_observation_policy::Evidence::RecognitionDropout;
  if(mode==5)r.periodic_foot_packet_.epoch_us++;
  if(mode==8)raw.run_id=4;
  if(mode==6 || mode==10)r.roller_obj.write_ok=false;
  r.acceptMotionCrossing(true,1200,-15,4.05f,4.f,1,1200);
  const auto& a=r.walking_energy_audit_[0];
#if WALKING_TURN_OBSERVER
  assert(a.turn_cycle_end_ms==0 && a.turn_adjustment_j==0);
#endif
  if(mode==6 || mode==10){
   assert(!a.executed && a.arc_aid.reason==receiving_arc_aid::Reason::CommandVeto);
#if SUPPORT_TRANSFER_ARC_FEEDBACK
   if(mode==10)assert(a.arc_feedback_added_j>0 && r.walking_arc_feedback_.recent(1200));
#endif
   continue;
  }
  assert(a.executed && r.status_.pulse_active);
#if SUPPORT_TRANSFER_ARC_FEEDBACK
  if(mode>=9) {
   if(mode==9) {
    assert(a.arc_feedback_peak_ms==600 && a.arc_feedback_added_j>0);
    assert(a.guarded_ms>a.arc_feedback_base_ms && a.guarded_ms<=70);
    assert(near(a.decision.request_j,a.return_work_j+a.arc_aid.extra_j+a.arc_feedback_added_j));
    assert(a.decision.predicted_work_j<=.0003f);
   } else {
    assert(a.arc_feedback_added_j==0);
    assert((a.arc_feedback_peak_ms==600)==(mode==11 || mode==12));
   }
   const unsigned end=a.output_start_ms+a.guarded_ms;
   clock19(r,end);r.updateEnergyControlAutonomousPulse(mock_ms);
   assert(!r.walking_arc_feedback_.recent(end));
   assert(r.walking_half_cycle_budget_.spentMs()==a.guarded_ms);
   continue;
  }
#endif
  if(mode<2 || mode==7){
   assert(a.arc_foot_source==(mode==0?1:2));
   assert(a.arc_aid.reason==receiving_arc_aid::Reason::Applied && a.arc_aid.extra_j>0);
   assert(a.guarded_ms>a.base_aid_ms && a.guarded_ms<=40 && a.guarded_ms<=a.arc_candidate_ms);
   assert(near(a.decision.request_j,a.return_work_j+a.arc_aid.extra_j));
  }else{
   assert(a.guarded_ms==a.base_aid_ms && near(a.decision.request_j,a.return_work_j));
   assert(a.arc_aid.reason==(mode==3?receiving_arc_aid::Reason::NoMainRoom:receiving_arc_aid::Reason::NoFreshShape));
  }
 }
#endif
 // The recorded 15954ms state still selects64ms and covers its model J. The
 // v19 gate rejects only its relocation because passive39.2354>37.5379dps.
 {ExperimentRunner r;ready19(r,6.47749f,5.21523f);positive_bias(r,.0001457f);
  r.predicted_current_end_ms_=mock_ms;r.predicted_signed_current_end_mA_=-3.9053f;
  r.acceptOptionalEarlyMotion(1200,39.2354f,-.99409f);
  assert(r.roller_obj.writes==0 && r.walking_energy_count_==1);preserved(r);
  const auto rejected=r.walking_energy_audit_[0];
  assert(rejected.requested_ms==64 && rejected.guarded_ms==64 && rejected.decision.width_ms==64);
  assert(walking_return_energy::earlyAdmissible(rejected.decision));
  assert(rejected.energy_admission_applies && !rejected.energy_admission_allowed && rejected.energy_unsupported_mask==1);
  assert(rejected.energy_admission_reason==unsigned(energy_admission_v19::Reason::PassiveRateUnsupported));
  assert(rejected.early_budget_checked && !rejected.early_budget_admitted && !rejected.executed);
  rejected_command(r.log_obj.last);
  // No retry of the same optional candidate, but a genuine ZERO still owns
  // the full inherited allowance and keeps its normal J-based cap result.
  r.acceptOptionalEarlyMotion(1202,35,-.8f);assert(r.roller_obj.writes==0);
  main19(r,1240,35);assert(r.status_.pulse_active && r.last_finished_event.work_control_branch==24);
  const auto& main=r.walking_energy_active_pulse_;
  assert(!main.energy_admission_applies && main.energy_admission_allowed);
  assert(main.energy_admission_reason==unsigned(energy_admission_v19::Reason::OrdinaryZeroExempt));
  assert(main.envelope_before_ms==80 && main.guarded_ms<=80 && r.walking_half_cycle_budget_.mainUsed());
 }
 // A supported positive relocation is still exactly the energy result; the
 // gate adds neither an arbitrary reduction nor a second input at ZERO.
 {ExperimentRunner r;ready19(r);positive_bias(r,.00018f);r.roller_obj.write_delay_ms=7;
#if WALKING_TURN_OBSERVER
  confirmed_right_weak(r);
#endif
  r.acceptOptionalEarlyMotion(1200,32,-1.2f);assert(r.status_.pulse_active);
  const auto a=r.walking_energy_active_pulse_;
#if WALKING_TURN_OBSERVER
  assert(a.turn_cycle_end_ms==0 && a.turn_adjustment_j==0);
#endif
  assert(a.energy_admission_applies && a.energy_admission_allowed && a.energy_unsupported_mask==0);
  assert(a.early_budget_admitted && a.guarded_ms==a.decision.width_ms && a.guarded_ms==a.requested_ms);
  assert(a.output_start_ms==1207 && a.guarded_ms>0 && r.walking_half_cycle_budget_.mainUsed());
#if SUPPORT_TRANSFER_CARRY2
  assert(r.walking_main_reserve_.forSide(1)==80);
#endif
  r.updateEnergyControlAutonomousPulse(r.run_start_ms_+1200);assert(r.status_.pulse_active);
  clock19(r,a.output_start_ms+a.guarded_ms+1);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(r.walking_half_cycle_budget_.spentMs()==a.guarded_ms+1u);
#if SUPPORT_TRANSFER_CARRY2
  assert(r.walking_main_reserve_.forSide(1)==a.guarded_ms+1u && r.walking_main_reserve_.forSide(-1)==80);
#endif
  const auto writes=r.roller_obj.writes;main19(r,1400,32);assert(r.roller_obj.writes==writes);
 }
 // A valid covered candidate whose Q exceeds the fitted positive range must
 // also preserve ZERO. No substitute narrower command is manufactured.
 {ExperimentRunner r;ready19(r,8,8);r.acceptOptionalEarlyMotion(1200,32,-1.5f);
  assert(r.roller_obj.writes==0);preserved(r);const auto& a=r.walking_energy_audit_[0];
  assert(walking_return_energy::earlyAdmissible(a.decision) && a.decision.q_mas>13.27138f);
  assert(a.energy_unsupported_mask==4 && a.energy_admission_reason==unsigned(energy_admission_v19::Reason::ChargeUnsupported));
  assert(a.requested_ms==a.guarded_ms && a.guarded_ms==a.decision.width_ms);
  rejected_command(r.log_obj.last);}
 // Negative rate domains have no overlap. Both kinds of rejection are
 // explicit, while the later ordinary negative input remains operational.
 for(float rate:{27.3215f,36.1672f}){ExperimentRunner r;ready19(r);
  r.energy_control_autonomous_last_peak_side_=1;r.acceptOptionalEarlyMotion(1200,-rate,.8f);
  assert(r.roller_obj.writes==0);preserved(r);const auto& a=r.walking_energy_audit_[0];
  assert(!a.energy_admission_allowed && a.energy_unsupported_mask!=0);
  main19(r,1240,-rate);assert(r.status_.pulse_active && !r.walking_energy_active_pulse_.energy_admission_applies);}
 // A downstream wheel reduction that leaves uncovered J still rejects the
 // relocation under the existing budget contract, preserving the guard too.
 {ExperimentRunner r;ready19(r);positive_bias(r,.00018f);r.simulated_rpm=600;
  r.wheel_cycle_guard_.limit(-1,600,true,1100,80);
  unsigned char before[sizeof(r.wheel_cycle_guard_)];std::memcpy(before,&r.wheel_cycle_guard_,sizeof(r.wheel_cycle_guard_));
  r.acceptOptionalEarlyMotion(1200,32,-1.2f);assert(r.roller_obj.writes==0);preserved(r);
  const auto& a=r.walking_energy_audit_[0];assert(a.guarded_ms<a.requested_ms && a.decision.unmet_j>0);
  assert(a.energy_admission_reason==unsigned(energy_admission_v19::Reason::NoPositiveCoveredBudget));
  assert(std::memcmp(before,&r.wheel_cycle_guard_,sizeof(r.wheel_cycle_guard_))==0);}
 // Low-speed explicit-J aid is exempt from this relocation gate. Its actual
 // completion and following normal ZERO still share the same80ms envelope,
 // including with the diagnostic archive already full.
 for(bool full:{false,true}){ExperimentRunner r;ready19(r);r.energy_control_autonomous_last_peak_side_=1;
  if(full){r.walking_energy_count_=192;r.walking_energy_audit_[191].completion_reason=77;}
  r.walking_return_event_=true;r.stall_rescue_event_=true;r.walking_return_choice_.request_j=.0001f;
  r.acceptMotionCrossing(true,1200,-15,9.5f,9.4f,1,1200);
  r.walking_return_event_=false;r.stall_rescue_event_=false;assert(r.status_.pulse_active);
  const auto aid=r.walking_energy_active_pulse_;
  assert(aid.return_event && !aid.energy_admission_applies && aid.energy_admission_allowed);
  assert(aid.energy_admission_reason==unsigned(energy_admission_v19::Reason::ExplicitReturnAidExempt));
  assert(!aid.decision.work_rate_supported && !r.energy_control_autonomous_pending_peak_);
  clock19(r,aid.output_start_ms+aid.guarded_ms+1);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(r.energy_control_autonomous_half_cycle_state_==EnergyControlAutonomousHalfCycleState::WAIT_ZERO_CROSS);
  const auto remaining=r.walking_half_cycle_budget_.remaining();
  assert(remaining==79-aid.guarded_ms);main19(r,1400,-25);
  assert(r.status_.pulse_active && r.walking_energy_active_pulse_.guarded_ms<=remaining);
  assert(!r.walking_energy_active_pulse_.energy_admission_applies && r.walking_return_pending_);
  if(full)assert(r.walking_energy_active_audit_==-1 && r.walking_energy_audit_[191].completion_reason==77);
#if SUPPORT_TRANSFER_CARRY2
  const auto next=r.walking_energy_active_pulse_;
  assert(r.walking_main_reserve_.forSide(-1)==80);
  clock19(r,next.output_start_ms+next.guarded_ms);r.updateEnergyControlAutonomousPulse(mock_ms);
  assert(r.walking_main_reserve_.forSide(-1)==next.guarded_ms);
  r.walking_main_reserve_.observe(-1,false,80);  // More relevant completed post-aid experience wins.
  assert(r.walking_main_reserve_.forSide(-1)==next.guarded_ms);
#endif
 }
 // The real fore/aft observer vetoes new optional, ordinary and return-aid
 // outputs during its outward candidate without inventing corrective J.
 for(unsigned mode=0;mode<3;++mode){ExperimentRunner r;ready19(r);positive_bias(r,.00018f);
#if WALKING_TURN_OBSERVER
  confirmed_right_weak(r);
#endif
  assert(!fore_aft(r,1202,8,60));assert(!r.walkingForeAftAllowsOutput());
  assert(r.walking_fore_aft_last_.reason==fore_aft_motion_guard::Reason::Candidate);
  if(mode==0)r.acceptOptionalEarlyMotion(1202,32,-1.2f);
  else {r.walking_return_event_=r.stall_rescue_event_=mode==2;
   r.walking_return_choice_.request_j=.0001f;r.acceptMotionCrossing(mode==2,1202,-25,.2f,0,1,1202);}
  assert(r.roller_obj.writes==0 && !r.status_.pulse_active && !r.walking_half_cycle_budget_.active());
  assert(r.walking_half_cycle_budget_.remaining()==80 && !r.walking_half_cycle_budget_.mainUsed());}
 // A stale guard cannot be bypassed by direct entry to the real pulse
 // starter, even if no preceding healthy selector was run.
 {ExperimentRunner r;ready19(r);mock_us+=10001;
  assert(!r.walkingForeAftAllowsOutput());
  assert(!r.beginEnergyControlAutonomousPulse(mock_ms,1200,1,10,1200));
  assert(r.roller_obj.writes==0 && !r.walking_half_cycle_budget_.active());}
 // Sustained outward divergence during a real accepted main runs the real
 // observer -> emergency stop -> completion finalizer -> elapsed ledger.
 for(bool full:{false,true}){ExperimentRunner r;ready19(r,2,8);
  if(full){r.walking_energy_count_=192;r.walking_energy_audit_[191].completion_reason=77;}
  main19(r,1200,25);assert(r.status_.pulse_active);const auto start=r.walking_energy_active_pulse_.output_start_ms;
  assert(r.walking_energy_active_pulse_.guarded_ms>42);
  for(unsigned elapsed:{2u,12u,22u,32u}){
   assert(!fore_aft(r,start+elapsed,8.f+(elapsed-2)*.06f,60));assert(r.status_.pulse_active);}
  assert(fore_aft(r,start+42,10.4f,60));
  assert(r.status_.emergency_stop && r.status_.state==ExperimentState::ESTOP && !r.status_.pulse_active);
  assert(r.walking_fore_aft_last_.reason==fore_aft_motion_guard::Reason::Diverging);
  const auto& a=r.walking_energy_active_pulse_;
  assert(a.completion_reason==3 && a.completion.actual_elapsed_ms==42 && !a.completion.duration_completed);
#if SUPPORT_TRANSFER_CARRY2
  assert(r.walking_main_reserve_.forSide(1)==80);
#endif
  assert(r.walking_half_cycle_budget_.spentMs()==42 && r.walking_half_cycle_budget_.remaining()==38);
  assert(!r.walking_energy_completion_pending_ && r.walking_energy_active_audit_==-1);
  if(full)assert(r.walking_energy_audit_[191].completion_reason==77 && r.walking_energy_count_==192);
  else assert(r.walking_energy_audit_[0].completion_reason==3 && r.walking_energy_audit_[0].completion.actual_elapsed_ms==42);
  const auto spent=r.walking_half_cycle_budget_.spentMs();r.stopMotor();assert(r.walking_half_cycle_budget_.spentMs()==spent);}
 std::cout<<"v19 real runner: unsupported64/Q/negative defer, ZERO retained, supportedJ unchanged, aid/actual80ms/archive-full, candidate/stale veto and guardstop completion PASS\n";
}
'''
with tempfile.TemporaryDirectory(prefix='energy_admission_runner_v19_') as folder:
    temp = Path(folder);(temp/'fixture.cpp').write_text(fixture, encoding='utf8')
    for carry, turn, feedback, stall in ((0,0,0,0),(1,0,0,0),(1,1,0,0),(1,1,1,0),(1,1,1,1)):
        subprocess.run(['g++','-std=c++11','-O2','-Wall','-Wextra','-Werror',
        '-DSUPPORT_TRANSFER_CARRY2='+str(carry),'-DSUPPORT_TRANSFER_V39='+str(carry),'-DWALKING_TURN_OBSERVER='+str(turn),
        '-DSUPPORT_TRANSFER_ARC_FEEDBACK='+str(feedback),
        '-DSUPPORT_TRANSFER_STALL_V3='+str(stall),
        '-DWALKING_EVENT_ENERGY='+str(stall),'-DSYMMETRIC_RESCUE_TRIAL='+str(stall),
        '-DWALKING_SMALL_STEP_AB='+str(stall),
        '-DWALKING_RIGHT_ARRIVAL='+str(stall),
        '-DWALKING_RETURN_HISTORY='+str(stall),
        '-DFOOT_SUPPORT_ASSIST=1','-DFOOT_SUPPORT_LOCAL=1','-DFOOT_SUPPORT_TRANSFER=1',
        '-DFOOT_SUPPORT_ENERGY=1','-DEARLY_ENERGY_MAIN=1','-DPULSE_LIFECYCLE_FIX=1',
        '-DSWAY_BALANCE_TRIAL=1','-DWALKING_RETURN_ENERGY=1','-DWALKING_TRANSFER_V18=1',
        '-DWALKING_ADMISSION_V19=1','-I'+str(ROOT/'src'),str(temp/'fixture.cpp'),
        str(ROOT/'src/gyro_heading_diagnostic.cpp'),'-o',str(temp/'fixture.exe')],check=True)
        subprocess.run([str(temp/'fixture.exe')],check=True)
