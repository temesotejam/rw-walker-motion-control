"""Run the production step-energy runner and its enclosing run/stop dispatch on a host clock."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]

MOCK = r'''#pragma once
#include "step_energy_log.h"
#if GRID_LINE_TRIAL
#include "walking/grid_line.h"
#endif
#include "mekf6.hpp"
#include "gait_turn_observer.h"
#include <cassert>
#include <string>
#include <vector>
extern uint64_t clock_us;
inline uint32_t millis() { return uint32_t(clock_us/1000U); }
namespace Config {
constexpr uint32_t WHEEL_SPEED_READ_PERIOD_US=10000;
constexpr uint32_t ENERGY_CONTROL_V0_DURATION_MS=30000,Q_IDENT_DURATION_MS=30000,PASSIVE_CAPTURE_DURATION_MS=30000;
struct LedSyncStep { bool led_on; };
constexpr LedSyncStep START_SYNC_PATTERN[]={{false}};
constexpr LedSyncStep END_SYNC_PATTERN[]={{true}};
constexpr int START_SYNC_PATTERN_STEP_COUNT=1,END_SYNC_PATTERN_STEP_COUNT=1;
}
enum class ExperimentState { START_SYNC, RUNNING_BATCH_SWEEP, TRIAL_REST, END_SYNC, FINISHED, ESTOP };
enum class EnergyControlAutonomousPhase { WAITING, ENERGY_CONTROL };
struct RollerTelemetry {
    bool speed_valid=true, io_task_ready=true, roller_ok=true;
    uint32_t speed_sample_time_us=0, applied_command_sequence=0, applied_command_time_us=0;
    int error_raw=0, actual_current_mA=0, applied_current_mA=0;
    float speed_rpm=0;
};
struct FakeRoller {
    RollerTelemetry fb;
    bool accept=true;
    int current=0, stops=0;
    uint32_t seq=0;
    bool setStepEnergyCurrentMa(int16_t ma,uint32_t* id) {
        if (!accept) return false;
        *id=++seq; current=ma; return true;
    }
    void stop() { current=0; ++stops; }
    RollerTelemetry telemetrySnapshot() const { return fb; }
};
struct FakeLogger {
    bool allocate=true, done=false;
    int start_ma=300, sign=0, starts=0;
    double left=NAN, right=NAN;
    std::vector<step_energy_log::Row> rows;
    int startKickMotorCommandMa() const { return start_ma; }
    bool beginStepEnergyAudit(uint32_t,int s,double l,double r) { ++starts; sign=s; left=l;right=r;return allocate; }
    void recordStepEnergy(const step_energy::Sensors& s,const step_energy::Decision& d,const step_energy_log::Io& io) {
        rows.push_back(step_energy_log::encode(s,d,io));
    }
    void markMeasurementDone() { done=true; }
};
struct Frame {
    unsigned run_id=1, sequence=1;
    bool timestamp_valid=true, frame_valid=true, zero_ready=true, left_detected=true, right_detected=true,
         left_range_ok=true, right_range_ok=true;
    uint64_t image_us=0,received_us=0;
    float left_deg=.6f,right_deg=-.9f;
};
struct RunnerStatus {
    struct { bool gyro_valid=true; float yaw_deg=17; } steering;
    struct { bool valid=true; uint32_t sample_us=0; mekf6::Quaternion quaternion; } mekf_attitude;
    uint32_t run_id=1, trial_duration_ms=30000, trial_elapsed_ms=0, measure_elapsed_ms=0, remaining_ms=30000,
             body_rate_sample_time_us=0, pulse_id=0, sync_event_id=0;
    float physical_roll_rate_dps=0;
    bool pulse_active=false, running=true, emergency_stop=false;
    int motor_cmd_mA=0, pulse_direction=0, roller_actual_current_mA=0;
    int trial_index=0,trial_count=0,current_mA_setting=0,pulse_width_ms_setting=0,input_interval_ms=0;
    ExperimentState state=ExperimentState::START_SYNC;
    std::string last_error;
};
struct ExperimentRunner {
    FakeRoller real_roller; FakeRoller* roller_=&real_roller;
    FakeLogger real_logger; FakeLogger* logger_=&real_logger;
    struct FakeImu { bool ok=true; bool acquisitionHealthy() const { return ok; } } real_imu;
    FakeImu* imu_=&real_imu;
    struct {
        gait_turn::AlignedStart pose;
        std::vector<int> sides;
        std::vector<uint32_t> times;
        const gait_turn::AlignedStart& alignedStart() const { return pose; }
        void peak(int side,uint32_t time_ms,float) { sides.push_back(side); times.push_back(time_ms); }
    } gait_turn_run_;
    struct { void cancel(const char*){} } upright_reference_capture_;
    struct { void completed(uint32_t){} } walking_restart_;
    step_energy::Policy step_energy_policy_;
#if GRID_LINE_TRIAL
    grid_line::Observation step_grid_;
    grid_study::Steering step_guidance_;
    uint64_t step_grid_received_us_=0;
    uint32_t step_grid_sequence_=0;
#endif
    whole_body::Observer step_body_motion_;
    uint64_t step_energy_epoch_us_=0;
    uint32_t step_energy_previous_slot_=UINT32_MAX,step_foot_sequence_=0, last_pulse_end_ms_=0;
    int32_t step_foot_capture_us_=-1;
    int8_t step_turn_side_=0;
    bool step_saw_outward_=false, step_reported_peak_=false;
    void observeStepEnergyTurn(int8_t,double,double,uint32_t);
    double step_left_rad_=NAN,step_right_rad_=NAN,step_yaw_zero_deg_=NAN;
    float raw_mekf_pitch_abs_deg_=0;
    RunnerStatus status_; Frame walking_return_frame_;
    EnergyControlAutonomousPhase energy_control_autonomous_phase_=EnergyControlAutonomousPhase::WAITING;
    bool energy_control_autonomous_pulse_authorized_=false, energy_control_v0_pulse_authorized_=false, q_ident_pulse_authorized_=false;
    bool passive_capture_mode_=false,q_ident_mode_=false,energy_control_v0_mode_=false,energy_control_autonomous_mode_=true;
    bool fore_aft=true,led=false,start_ready=false,end_ready=false,single_trial_mode_=true;
    int selected_trial_index_=0,walking_energy_stop_reason_=0;
    uint32_t active_pulse_start_ms_=0;
    uint32_t run_start_ms_=0,trial_start_ms_=0,sync_led_until_ms_=0,sync_step_start_ms_=0,sync_step_=0;
    uint32_t measurementTotalDurationMs() const { return status_.trial_duration_ms; }
    bool walkingForeAftAllowsOutput() const { return fore_aft; }
    bool stepEnergyWalking() const { return true; }
    void beginStepEnergyWalking(); void updateStepEnergyWalking(const RollerTelemetry&);
    void updateDispatch(); void finishRun(); void stopMotor(); void requestEmergencyStop(const char*);
    void beginEndSync(uint32_t); void updateEndSync(uint32_t);
    void setSyncLed(bool a) { led=a; } void logSampleNow() {} void logSampleIfDue() {} void updateMidSyncLed(uint32_t) {}
    bool updateSyncPattern(uint32_t,const Config::LedSyncStep*,int) { return status_.state==ExperimentState::START_SYNC ? start_ready : end_ready; }
    void updateStartSync(uint32_t); void beginMeasurementRun();
    void beginEnergyControlAutonomousStartKick(uint32_t) { assert(false); } void beginTrial(int) { assert(false); }
    void finishWalkingEnergyPulse(uint32_t,uint8_t) {}
    void updateEnergyControlAutonomousPulse(uint32_t) { assert(false); } void updateEnergyControlV0Pulse(uint32_t) { assert(false); }
    void updateQIdentPulse(uint32_t) { assert(false); } void updateInputPulse(uint32_t) { assert(false); }
    void finishTrial(uint32_t) { assert(false); } void updateTrialRest(uint32_t) { assert(false); }
};
'''

CASES = r'''#include "experiment_runner.h"
#include <iostream>
uint64_t clock_us=0;
int64_t esp_timer_get_time() { return static_cast<int64_t>(clock_us); }
struct Trial {
    ExperimentRunner r;
    uint64_t origin;
    explicit Trial(int sign=1,uint64_t start=2000000):origin(start) {
        clock_us=start;
        for(int i=0;i<5;++i) {
            auto stamp=start-130000+i*25000; r.gait_turn_run_.pose.observe(start-150000,stamp,stamp+800,true,.6f,-.9f);
        }
        assert(r.gait_turn_run_.pose.valid());
        r.real_logger.start_ma=sign*300;
    }
    void arm() {
        r.start_ready=true; r.updateDispatch();
    }
    void sensors(uint32_t t) {
        clock_us=origin+t;
        r.status_.mekf_attitude.sample_us=r.status_.body_rate_sample_time_us=static_cast<uint32_t>(clock_us);
        r.real_roller.fb.speed_sample_time_us=static_cast<uint32_t>(clock_us);
    }
    void frame(unsigned seq,uint32_t t) {
        r.walking_return_frame_=Frame{}; r.walking_return_frame_.sequence=seq;
        r.walking_return_frame_.image_us=r.walking_return_frame_.received_us=origin+t;
    }
    const step_energy_log::Row& run(uint32_t t) { sensors(t); r.updateDispatch(); return r.real_logger.rows.back(); }
};
bool has(const step_energy_log::Row& row,unsigned mask) { return (row.bits&mask)==mask; }
bool near(double x,double y) { return std::abs(x-y)<1e-7; }
void startup_and_camera() {
    Trial t; auto& r=t.r; t.frame(1,0); r.updateDispatch(); assert(r.real_logger.rows.empty() && r.real_roller.current==0);
    t.arm(); assert(r.real_logger.starts==1 && r.real_logger.sign==1 && near(r.real_logger.left,.6*step_energy::kRad));
    r.walking_return_frame_.image_us=t.origin-1;
    auto empty=t.run(0); assert(has(empty,1) && !has(empty,1u<<10) && empty.submitted_ma==0);
    t.run(3000); assert(r.real_logger.rows.size()==1);
    t.frame(10,5000); auto first=t.run(5000);
    assert(first.left_sequence==10 && first.right_sequence==10 && first.capture_us==5000 && first.submitted_ma>0);
    assert((first.bits&1023)==0 && has(first,(1u<<10)|(1u<<11)|(1u<<14)|(1u<<15)));
    assert(first.submitted_ma==std::lround(first.output_ma) && first.request_sequence==r.real_roller.seq);
    r.real_roller.fb.applied_command_sequence=first.request_sequence; r.real_roller.fb.applied_current_mA=first.submitted_ma;
    r.real_roller.fb.applied_command_time_us=uint32_t(t.origin+5000);
    t.frame(11,10000); r.walking_return_frame_.left_deg=13.; r.walking_return_frame_.right_detected=false;
    auto held=t.run(10000); assert(held.capture_us==5000 && held.left_sequence==10 && held.left_rad==first.left_rad);
    assert(held.applied_sequence==first.request_sequence && held.applied_ma==first.submitted_ma);
    t.frame(12,15000); r.walking_return_frame_.run_id=2; assert(t.run(15000).left_sequence==10);
    t.frame(13,20000); r.walking_return_frame_.received_us=t.origin+31000; assert(t.run(20000).left_sequence==10);
    t.frame(14,15000); r.walking_return_frame_.zero_ready=false; assert(t.run(25000).left_sequence==10);
    assert(!has(t.run(80000),256));  // Last frame is exactly 75 ms old.
    auto aging=t.run(85000); assert(has(aging,256|(1u<<10)) && !has(aging,512));
    auto last=t.run(255000); assert(has(last,256|(1u<<10)) && !has(last,512));
    auto expired=t.run(260000); assert(has(expired,256|512) && !has(expired,1u<<10) && expired.submitted_ma==0);
    t.frame(19,275000); r.status_.steering.yaw_deg=20; auto back=t.run(280000);
    assert((back.bits&1023)==0 && back.left_sequence==19 && back.right_sequence==19 && back.submitted_ma!=0);
    assert(near(back.yaw_right_rad,-3*step_energy::kRad));
    assert(std::abs(back.elapsed_s-last.elapsed_s-(back.tick-last.tick)*.005)<2e-6);
    assert(std::isnan(back.hip_mm_s));  // Sparse images cannot silently establish floor speed.
    assert(r.real_logger.rows.size()==11);
}
void guards_and_stop() {
    Trial t; auto& r=t.r; t.arm(); t.frame(1,0); assert(t.run(0).submitted_ma>0);
    r.real_roller.fb.speed_valid=false; auto wheel=t.run(5000); assert(has(wheel,8) && !has(wheel,1u<<10) && wheel.submitted_ma==0);
    r.real_roller.fb.speed_valid=true; t.sensors(10000); r.real_roller.fb.speed_sample_time_us-=50000; r.updateDispatch(); assert(!has(r.real_logger.rows.back(),8));
    t.sensors(15000); r.real_roller.fb.speed_sample_time_us-=50001; r.updateDispatch(); assert(has(r.real_logger.rows.back(),8));
    r.real_imu.ok=false; auto imu=t.run(20000); assert(has(imu,2) && imu.submitted_ma==0); r.real_imu.ok=true;
    t.sensors(25000); r.status_.body_rate_sample_time_us-=10001; r.updateDispatch(); assert(has(r.real_logger.rows.back(),2));
    r.status_.steering.gyro_valid=false; auto heading=t.run(30000); assert(has(heading,4) && heading.submitted_ma==0);
    r.status_.steering.gyro_valid=true; r.fore_aft=false; auto guard=t.run(35000);
    assert(has(guard,16) && !has(guard,1u<<10) && guard.submitted_ma==0 && !r.status_.pulse_active);
    r.fore_aft=true; r.real_roller.fb.error_raw=1; auto device=t.run(40000); assert(has(device,32) && device.submitted_ma==0);
    r.real_roller.fb.error_raw=0; r.real_roller.fb.speed_rpm=NAN; auto bad=t.run(45000);
    // Policy was called (bit 10) and rejected the non-finite input (bit 11 clear).
    assert(has(bad,64|(1u<<10)) && !has(bad,1u<<11) && bad.submitted_ma==0); r.real_roller.fb.speed_rpm=0;
    assert(t.run(50000).submitted_ma!=0);
    r.real_roller.accept=false; auto failed=t.run(55000); assert(has(failed,128|(1u<<14)) && !has(failed,1u<<15));
#if GRID_LINE_TRIAL
    assert(wheel.shadow.flags==0 && guard.shadow.flags==0 && failed.shadow.flags==0);
    assert(bad.shadow.flags==grid_study::Evaluated);
#endif
    assert(r.status_.state==ExperimentState::ESTOP && r.status_.last_error=="step_energy_current_queue_failed");
    assert(r.real_roller.current==0 && !r.status_.pulse_active && !r.energy_control_autonomous_pulse_authorized_ && r.real_logger.done);
    auto count=r.real_logger.rows.size(); r.real_roller.accept=true; t.run(65000); assert(r.real_logger.rows.size()==count);
    Trial broken; broken.r.real_logger.allocate=false; broken.arm();
    assert(broken.r.status_.state==ExperimentState::ESTOP && broken.r.real_roller.current==0 && broken.r.real_logger.rows.empty());
}
void delayed_first_observation() {
    for (int sign : {1,-1}) {
        for (uint32_t first : {0u,1300000u}) {
            Trial t(sign);t.arm();
            if(first) {
                assert(t.run(0).submitted_ma==0);
                t.frame(1,first-5000); t.r.fore_aft=false;
                auto held=t.run(first-5000); assert(held.submitted_ma==0 && !has(held,1u<<10));
                t.r.fore_aft=true;
            }
            t.frame(1,first);
            auto d=t.run(first);
            assert(d.swing_side==sign && d.event==step_energy::NoEvent && d.elapsed_s==0.f);
            assert(d.submitted_ma==340*sign && d.foot_goal_mm==0.f);
            assert(near(d.target_mj,step_energy::kInitialTargetMj) && near(d.loss_mj,.06));
        }
    }
}
void measured_sagittal_axis() {
    Trial t;
    const auto pitch = [](double measured_roll) {
        return mekf6::Quaternion(std::cos(measured_roll/2),std::sin(measured_roll/2),0,0);
    };
    t.r.status_.mekf_attitude.quaternion=pitch(.09);
    t.arm();t.frame(1,0);assert(std::abs(t.run(0).pitch_ahead_rad)<1.e-6);
    t.r.status_.mekf_attitude.quaternion=pitch(.11);
    auto away=t.run(5000);
    // Logger-positive rotation is backward in the CAD model. 100 ms projection from the same gyro attitude.
    assert(std::abs(away.pitch_ahead_rad+(.02+.10*.02/.065))<1.e-5);
    t.r.status_.mekf_attitude.quaternion=pitch(NAN);
    assert(has(t.run(10000),2) && t.r.real_roller.current==0);
}
void duration_and_reverse() {
    for(int sign:{1,-1}) {
        Trial t(sign, uint64_t(UINT32_MAX)-15000); auto& r=t.r; t.arm();
        for(unsigned tick=0;tick<6000;++tick) {
            if(tick%5==0)t.frame(1+tick/5,5000*tick);
            auto row=t.run(5000*tick); assert(row.tick==tick && (row.bits&1023)==0);
            if(!tick)assert((row.submitted_ma>0?1:-1)==sign);
        }
        assert(r.real_logger.rows.size()==6000 && r.real_roller.seq==6000 && r.real_roller.current!=0);
        t.run(30000000); assert(r.status_.state==ExperimentState::END_SYNC && r.real_roller.current==0);
        assert(!r.status_.pulse_active && !r.energy_control_autonomous_pulse_authorized_ && r.real_logger.rows.size()==6000);
        r.end_ready=true; t.run(30100000); assert(r.status_.state==ExperimentState::FINISHED && r.real_logger.done);
        t.run(30200000); assert(r.real_logger.rows.size()==6000 && r.real_roller.current==0);
    }
}
void foot_balance_and_surplus_work() {
    using namespace step_energy;
    for (int sign : {1, -1}) {
        Policy policy;
        policy.reset(sign);
        policy.setAlignedFeet(0., 0.);
        Sensors s{};
        auto advance = [&](unsigned tick, double tilt, double speed, bool frame) {
            s.tick=tick; s.angle_rad=tilt; s.rate_rad_s=speed;
            if (frame) s.capture_us=int32_t(tick*5000);
            return policy.step(s, whole_body::Motion{}, tick*5000);
        };
        // In the first window the unloaded foot moves 4 degrees. In the second the other foot stays still.
        for (unsigned tick=0; tick<500; ++tick) {
            const double motion=tick<400 && (tick/5)%2 ? 4.*kRad : 0.;
            s.left_rad=sign>0 ? motion : 0.;
            s.right_rad=sign<0 ? motion : 0.;
            assert(advance(tick, (tick<400 ? sign : -sign)*.12, sign*.08, tick%5==0).valid);
        }
        auto target = [](double deg) { return 500.*kOrbitStiffness*(deg*kRad)*(deg*kRad); };
        auto strong=advance(500,sign*.12,0.,true);
        assert(strong.swing_side==sign && near(strong.target_mj,target(kCruiseDeg-2.)));
        assert(advance(501,sign*.12,-sign*.3,false).swing_side==sign);
        auto weak=advance(502,sign*.12,-sign*.3,false);
        assert(weak.swing_side==-sign && near(weak.target_mj,target(kCruiseDeg+1.)));
        auto stale=advance(516,sign*.12,0.,false);
        assert(stale.valid && near(stale.target_mj,target(kCruiseDeg)));
        assert(!advance(551,sign*.12,0.,false).valid);
        auto fresh=advance(552,sign*.12,0.,true);
        assert(fresh.valid && near(fresh.target_mj,target(kCruiseDeg)));

        // Test both velocity signs, including a reversal of the requested support.
        for (int direction : {1, -1}) {
            const unsigned tick=direction==1 ? 570 : 600;
            const double speed=direction*100.*kRad;
            auto braking=advance(tick,.02,speed,true);
            assert(braking.valid && braking.requested_ma*speed<0. && braking.output_ma*speed<0.);
            s.encoder_rpm=-direction*kLimitRpm;
            auto limited=advance(tick+1,.02,speed,false);
            assert(limited.valid && limited.rpm_limited && limited.requested_ma*speed<0. && limited.output_ma==0.);
            s.encoder_rpm=0.;
        }
    }
}
void return_work_and_lean_reference() {
    using namespace step_energy;
    for (int sign : {-1,1}) {
        // With zero lean and enough rear margin the energy is purely kinetic
        // above 40 deg/s. Use the actual three slots, never three stale values.
        Policy filtered; filtered.reset(sign);
        auto rate=[&](unsigned tick,double dps) {
            Sensors s{tick,int32_t(tick*5000),0.,sign*dps*kRad,0.,0.,0.,0.};
            return filtered.step(s,{NAN,0.f},tick*5000);
        };
        auto kinetic=[](double dps){return 500.*kInertia*kRad*kRad*dps*dps;};
        assert(rate(0,0.).valid);
        assert(near(rate(180,64.).energy_mj,kinetic(64.)));
        assert(near(rate(181,41.).energy_mj,kinetic(41.)));
        assert(near(rate(182,60.).energy_mj,kinetic(55.)));
        assert(!rate(182,-70.).valid);
        // A sudden fast reversal must brake immediately despite the average.
        auto brake=rate(183,-90.);
        assert(brake.output_ma*sign>0. && !(brake.event&ReturnFloor));
        assert(near(rate(185,44.).energy_mj,kinetic(44.)));
        assert(near(rate(186,47.).energy_mj,kinetic(47.)));
        assert(near(rate(187,59.).energy_mj,kinetic(50.)));
        // At equal lean, speed and wheel state, a rearward body prediction
        // cuts the outward allowance. At zero pitch the budget permits work.
        auto outward=[&](double next) {
            Policy p; p.reset(sign);
            assert(p.step({0,0,0.,0.,0.,0.,0.,0.},{NAN,0.f},0).valid);
            Sensors s{500,2500000,sign*4.*kRad,sign*46.*kRad,0.,0.,0.,0.};
            return p.step(s,{NAN,float(next)},2500000);
        };
        const auto flat=outward(0.), lean_back=outward(-.060);
        assert(flat.output_ma*sign>0. && lean_back.output_ma*sign<0.);
        assert(!(lean_back.event&ReturnFloor) && lean_back.work_mj>0.);
        const double fraction=(9.816+107.45*double(-.060f))/9.816;
        const double limit=1.12*kCruiseDeg;
        const double room_mj=500.*kOrbitStiffness*kRad*kRad*(limit*limit*fraction-16.)-kinetic(46.);
        assert(near(sign*lean_back.raw_ma,room_mj*.001*kMaxMa/(kWorkAngle*kMaxTorqueNm)));
        // At rest the requested start direction must survive mounting bias.
        // A stale observation must not set the working reference.
        for (int tenth=-60; tenth<=60; ++tenth) {
            Policy p; p.reset(sign);
            Sensors s{0,-1,-sign*.09,0.,0.,0.,0.,0.};
            assert(!p.step(s,{},0).valid);
            s.tick=51; s.capture_us=250000; s.angle_rad=.1*tenth*kRad;
            const auto a=p.step(s,{NAN,0.f},255000);
            assert(a.valid && a.output_ma*sign>0. && std::abs(a.output_ma)<=340.);
            assert(!(a.event&ReturnFloor));
        }
        // A 30 deg/s inward movement still needs work. No timing probe
        // or reserve current is allowed to masquerade as this correction.
        auto inward=[&](double angle,double rate,double rpm,float pitch,unsigned tick) {
            Policy p; p.reset(sign);
            assert(p.step({0,0,0.,0.,0.,0.,0.,0.},{NAN,0.f},0).valid);
            Sensors s{tick,int32_t(tick*5000),-sign*angle*kRad,sign*rate*kRad,0.,sign*rpm,0.,0.};
            return p.step(s,{NAN,pitch},tick*5000);
        };
        const auto a=inward(6.,30.,-516.,0.f,500);
        assert(a.valid && a.work_mj>0. && (a.event&ReturnFloor));
        assert(a.output_ma*sign>0. && !(a.event&(WheelReserve|ReturnWork)));
        const double lower=std::fmin(a.work_mj,kinetic(75.)-kinetic(30.));
        assert(near(sign*a.raw_ma,lower*.001*kMaxMa/(kWorkAngle*kMaxTorqueNm)));
        // No old 8-degree or -200 rpm switch. Both sides of those bounds
        // still count towards the same inward work margin.
        for (double rpm : {-201.,-200.,0.}) {
            for (double deg : {6.,8.,8.1}) {
                const auto d=inward(deg,30.,rpm,0.f,500);
                assert(d.valid && d.output_ma*sign>0. && d.work_mj>0.);
            }
        }
        for (const auto& x : {inward(7.5,30.,-516.,NAN,500),inward(7.5,30.,-516.,-.11f,500),
                              inward(7.5,-30.,-516.,0.f,500),inward(-1.,30.,-516.,0.f,500)})
            assert(x.valid && !(x.event&ReturnFloor));
        const auto limited=inward(7.5,30.,550.,0.f,500);
        assert(limited.rpm_limited && limited.requested_ma*sign>0. && limited.output_ma==0.);
        for (double rate_dps : {76.,85.}) {
            const auto fast=inward(7.5,rate_dps,0.,0.f,500);
            assert(fast.output_ma*sign<0. && !(fast.event&ReturnFloor));
        }
        // Equal angles on either side of the centre have the same kinetic
        // energy but only half the potential is credited before crossing.
        auto before=inward(4.,45.,0.,0.f,500);
        auto after=inward(-4.,45.,0.,0.f,500);
        assert(near(2.*(before.energy_mj-kinetic(45.)),after.energy_mj-kinetic(45.)));
        assert(near(after.energy_mj-kinetic(45.),500.*kOrbitStiffness*16.*kRad*kRad));
    }
}
void launch_schedule() {
    using namespace step_energy;
    for(int sign : {-1,1}) {
        Policy p; p.reset(sign);
        // The first 350 ms are deliberately quiet. Motion grows smoothly
        // through the next two seconds even if the camera was late to start.
        constexpr unsigned delay=230;
        for (unsigned k=0; k<=470; ++k) {
            const unsigned tick=delay+k;
            Sensors s{tick,int32_t(tick*5000),0.,0.,0.,0.,0.,0.};
            const auto d=p.step(s,{NAN,0.f},tick*5000);
            const double r=k<=70 ? 0. : (k-70)/400.;
            const double angle=(1.7+(kCruiseDeg-1.7)*r)*kRad;
            assert(d.valid && !(d.event&(WheelReserve|ReturnWork)));
            assert(near(d.target_mj,500.*kOrbitStiffness*angle*angle));
            assert(near(d.foot_goal_mm,2.5*r) && near(d.loss_mj,.06+.34*r));
            assert(std::abs(d.output_ma)<=340.+460.*r+1.e-7);
            if(k<=70) assert(d.swing_side==sign && d.output_ma*sign>0.);
        }
        // Braking must remain available even during the small start.
        p.reset(sign);
        auto brake=p.step({1,5000,0.,sign*95.*kRad,0.,0.,0.,0.},{NAN,0.f},5000);
        assert(brake.valid && sign*brake.output_ma<0. && std::abs(brake.output_ma)<=340.);
    }
}
void stationary_support_recovery() {
    using namespace step_energy;
    for (int sign : {-1, 1}) {
        Policy policy; policy.reset(sign);
        auto run = [&](unsigned tick,double roll,double rate,double rpm) {
            Sensors s{tick,int32_t(tick*5000),roll*kRad,rate*kRad,0.,rpm,0.,0.};
            return policy.step(s,whole_body::Motion{},tick*5000);
        };
        for (unsigned tick=0; tick<529; ++tick)
            assert(!(run(tick,-sign*5.,0.,0.).event & (WheelReserve|ReturnWork)));
        auto reserve=run(529,-sign*5.,0.,0.);
        assert((reserve.event&WheelReserve) && bool(reserve.event&ReturnLeft)==(sign<0));
        assert(near(reserve.raw_ma,-sign*160.));
        auto push=run(530,-sign*5.,0.,-sign*410.);
        assert((push.event&ReturnWork) && push.output_ma*sign>0. && near(push.work_mj,push.target_mj));
        auto away=run(531,-sign*5.,-sign*22.,-sign*410.);
        assert(away.work_mj>away.target_mj && away.output_ma*sign>0.);
        for (unsigned tick=532; tick<=594; ++tick)
            assert(!(run(tick,-sign*17.,0.,sign*500.).event&WheelReserve));
        auto passed=run(595,sign*4.1,sign*8.,0.);
        assert(!(passed.event&(WheelReserve|ReturnWork)));
        // An observation gap cannot count as a confirmed stop.
        assert(!(run(679,-sign*5.,0.,0.).event&(WheelReserve|ReturnWork)));
        for (unsigned tick=680; tick<=739; ++tick) reserve=run(tick,-sign*5.,0.,0.);
        assert(reserve.event&WheelReserve);
        assert(run(740,-sign*8.,-sign*20.,0.).event&ReturnWork);
    }
}
void observed_turns() {
    Trial t; auto& r=t.r; t.arm();
#if GRID_LINE_TRIAL
    unsigned used=0, different=0;
#endif
    for(unsigned tick=0;tick<610;++tick) {
        const double phase=tick*.005*2*step_energy::kPi;
        r.raw_mekf_pitch_abs_deg_=6*std::sin(phase);
        r.status_.physical_roll_rate_dps=6*2*step_energy::kPi*std::cos(phase);
#if GRID_LINE_TRIAL
        if(tick%5==0) {
            // 25 ms delivery delay. Keep the feet valid when the line disappears.
            t.frame(1+tick/5,5000*tick-(tick>5 ? 25000 : 0));
        }
        // A drifting heading after occlusion exercises the comparison
        // without letting its current flow to the actual driver.
        if(tick>=300) r.status_.steering.yaw_deg-=.06;
        // A black stripe to the right, every third frame. Hide it at tick 300.
        if(tick%15==1) {
            const auto& frame=r.walking_return_frame_;
            r.step_grid_.view={103.f,-.036f,13.f,uint8_t(tick<300 ? grid_line::View::Black : 0)};
            r.step_grid_.run_id=frame.run_id;
            r.step_grid_.frame_us=frame.image_us;
            r.step_grid_received_us_=t.origin+5000*tick;
            r.step_grid_.sequence=frame.sequence;
        }
        const auto& row=t.run(5000*tick);
        const auto& sh=row.shadow;
        assert(r.real_roller.seq==tick+1 && r.real_roller.current==row.submitted_ma);
        if(tick%15==1){
            assert(sh.sequence==r.step_grid_.sequence && sh.receipt_us==int(tick)*5000);
            assert(sh.result==(tick<300?grid_study::Match:grid_study::InvalidView));
        }else assert(!sh.sequence && sh.receipt_us==-1 && sh.result==grid_study::NoUpdate);
        if(sh.flags&grid_study::Used){
            assert(sh.mode==grid_study::Guide::Stripe && tick<301 && std::isfinite(sh.reference_rad));
            assert(std::abs(sh.reference_rad-row.yaw_mj)<1.e-6);
        }
        if(tick>=301) {
            assert(sh.mode==grid_study::Guide::Gyro && std::isnan(sh.reference_rad));
            different+=sh.ma!=row.submitted_ma;
        }
        // The v56 grid policy stores grid_target_rad in this legacy slot.
        if(tick>=301 || tick<31) assert(std::isnan(row.yaw_mj));
        if(std::isfinite(row.yaw_mj)) {
            ++used;
            // 103 px gives about +3.4 mm on the flat floor at x=128.
            assert(std::abs(row.yaw_mj-3.4f/130.f)<.003f);
        }
#else
        if(tick%5==0)t.frame(1+tick/5,5000*tick);
        t.run(5000*tick);
#endif
    }
#if GRID_LINE_TRIAL
    assert(used>80 && different>10);
#endif
    assert(r.gait_turn_run_.sides==std::vector<int>({1,-1,1,-1,1,-1}));
    for(unsigned i=0;i<6;++i) assert(r.gait_turn_run_.times[i]>=250+i*500 && r.gait_turn_run_.times[i]<=255+i*500);
}
int main() { startup_and_camera(); guards_and_stop(); delayed_first_observation(); measured_sagittal_axis(); duration_and_reverse(); foot_balance_and_surplus_work(); return_work_and_lean_reference(); launch_schedule(); stationary_support_recovery(); observed_turns(); std::cout<<"runner checks passed\n"; }
'''


def method(source, name):
    match = re.search(rf'^void ExperimentRunner::{name}\([^\n]*\) \{{.*?^\}}',source,re.M|re.S)
    if not match:
        raise AssertionError(f'Production method missing: {name}')
    return match.group(0)


@unittest.skipUnless(shutil.which('g++'),'needs C++17 compiler')
class StepRunnerTests(unittest.TestCase):
    def test_run_dispatch_and_measurement_to_motor_path(self):
        source = (ROOT/'src/experiment_runner.cpp').read_text(encoding='utf8')
        dispatch = method(source,'update').split('  if (status_.state == ExperimentState::START_SYNC) {',1)[1]
        dispatch = dispatch.split('  // Update after motion and logging.',1)[0]
        lifecycle = '\n'.join(method(source,name) for name in ('finishRun','stopMotor','beginEndSync','updateEndSync','requestEmergencyStop'))
        # Keep sync authorization and selection of the production start branch. The hardware
        # gyro estimation/diagnostic initialization is outside this test of the motor path.
        start = method(source,'updateStartSync')
        start = start[:start.index('stopMotor();')+len('stopMotor();')]+ '\n' + start[start.index('  if (updateSyncPattern('):]
        begin = method(source,'beginMeasurementRun')
        assignments = [re.search(rf'^  {name} = [^\n]+;',begin,re.M).group() for name in ('run_start_ms_','status_.state')]
        active = begin.rindex('  if (passive_capture_mode_ || q_ident_mode_ || energy_control_v0_mode_ || energy_control_autonomous_mode_) {')
        begin = 'void ExperimentRunner::beginMeasurementRun() {\n'+'\n'.join(assignments)+'\n'+begin[active:]
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root/'walking').mkdir()
            # The production runner is compiled byte-for-byte, with a host stand-in only for its device dependencies.
            shutil.copyfile(ROOT/'src/walking/step_energy_run.cpp',root/'walking/step_energy_run.cpp')
            (root/'experiment_runner.h').write_text(MOCK,encoding='utf8')
            (root/'esp_timer.h').write_text('#include <cstdint>\nint64_t esp_timer_get_time();\n',encoding='utf8')
            (root/'cases.cpp').write_text(CASES+'\n'+lifecycle+'\n'+start+'\n'+begin+'\nvoid ExperimentRunner::updateDispatch() {\n'
                'const uint32_t now_ms=millis(); const auto roller_snapshot=roller_->telemetrySnapshot();\n'
                '  if (status_.state == ExperimentState::START_SYNC) {'+dispatch+'}\n',encoding='utf8')
            binary = root/'checks.exe'
            for grid in (0, 1):
                subprocess.run(['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror','-DWALKING_STEP_ENERGY=1',
                                '-DPULSE_LIFECYCLE_FIX=1','-DWALKING_RECOVERY_V6=1',f'-DGRID_LINE_TRIAL={grid}',
                                '-I',str(root),'-I',str(ROOT/'src'),str(root/'walking/step_energy_run.cpp'),str(root/'cases.cpp'),
                                '-o',str(binary)],check=True)
                subprocess.run([str(binary)],check=True,timeout=20)


if __name__=='__main__':
    unittest.main()
