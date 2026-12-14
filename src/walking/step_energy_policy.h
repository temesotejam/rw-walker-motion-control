#pragma once

#include "whole_body_motion.h"
#include <cmath>
#include <cstdint>

namespace step_energy {
#if GRID_LINE_TRIAL
constexpr char kPolicyId[] = "step_energy_grid_v1";
#else
constexpr char kPolicyId[] = "step_energy_rocker_work_v5";
#endif
constexpr double kPi=3.14159265358979323846, kRad=kPi/180., kDt=.005;
constexpr double kInertia=1./(1000.*.24919524904456966), kStiffness=kInertia*113.73155224703181;
constexpr double kFootGoal=3.9, kHalfCyclePeriod=.425;
constexpr double kWorkAngle=5.*kRad, kMaxTorqueNm=.016, kMaxMa=800., kLimitRpm=550., kTaperRpm=95.;
constexpr double kSoleArmMm=80.8;
constexpr double kOrbitStiffness=kInertia*(kPi/kHalfCyclePeriod)*(kPi/kHalfCyclePeriod);
constexpr double kInitialTargetMj=500.*kOrbitStiffness*(4.*kRad)*(4.*kRad);

struct Sensors {
    uint32_t tick;
    int32_t capture_us;  // Latest jointly valid measured exposure, relative to run start.
    double angle_rad, rate_rad_s, yaw_right_rad, encoder_rpm, left_rad, right_rad;
};

enum Event : int8_t { NoEvent, BodyTurn, FootTravel, RollTarget, MissedTransfer };
// Higher bits record what the wheel did while the low three retain the support event.
enum RecoveryFlag : int8_t { WheelReserve=8, ReturnWork=16, ReturnLeft=32, TimingProbe=64 };
struct Decision {
    int8_t swing_side=0, event=NoEvent; // +1 commands right lean and unloads the left leg.
    bool torque_limited=false, rpm_limited=false, valid=false;
    double elapsed_s=0., foot_goal_mm=0., excursion_mm=0., target_mj=0., energy_mj=0.;
    double loss_mj=0., correction_mj=0., foot_ahead_mm=0., yaw_mj=0., work_mj=0.;
    double raw_ma=0., requested_ma=0., rpm_room=0., output_ma=0., work_cap_mj=0., commanded_stroke_work_mj=0.;
    whole_body::Motion body;
#if GRID_LINE_TRIAL
    float grid_target_rad=NAN;
#endif
};

inline double bound(double x, double lo, double hi) { return std::fmax(lo,std::fmin(hi,x)); }

// The slope changes from the fitted two-foot value to mg(R-h) on a single round sole.
inline double gravitySlope(double roll) {
    const double inner=bound(roll,-4.*kRad,4.*kRad);
    return kStiffness*inner + .059*(roll-inner);
}

class Policy {
#if GRID_LINE_TRIAL
    float grid_target_rad_=NAN;
    bool heading_lead_=false;
    double turn_delta_[2]{};
    uint32_t peak_tick_[2]{};
#endif
    int side_=1;
    bool started_=false, aligned_=false, departed_=false;
    uint32_t launch_tick_=0, turn_tick_=0, last_tick_=0;
    uint32_t last_moving_tick_=0, recovery_phase_tick_=0;
    int return_side_=0;
    bool reserving_=false;
    int32_t capture_=-1;
    double zero_[2]{}, feet_[2]{}, foot_work_[2]{}, heading_at_peak_[2]{};
    unsigned peaks_seen_=0;
    unsigned visits_[2]{};
    double foot_min_=0., excursion_mm_=0.;
    int unload_side_=0;
    unsigned frame_count_=0;
    double span_min_=0., span_max_=0., span_mm_[2]={kFootGoal,kFootGoal};
    int32_t span_us_[2]={-1,-1};

    void recoverFromStandstill(const Sensors& s, double kinetic_mj, Decision& d) {
        if (!started_ || s.tick-last_tick_>10u) {
            last_moving_tick_=s.tick;
            return_side_=0;
        }
        if (std::abs(s.rate_rad_s)>4.*kRad) last_moving_tick_=s.tick;
        const bool still=(s.tick-last_moving_tick_)*kDt>=.30;
        if (!return_side_ && still) {
            if (std::abs(s.angle_rad)>1.5*kRad) return_side_=s.angle_rad>0. ? -1 : 1;
            else if (std::abs(s.encoder_rpm)>300.) return_side_=s.encoder_rpm>0. ? -1 : 1;
            else return_side_=side_;
            reserving_=true;
            recovery_phase_tick_=s.tick;
        }
        if (!return_side_) return;
        if (return_side_*s.angle_rad>=4.*kRad) {
            return_side_=0; last_moving_tick_=s.tick;
            return;
        }
        const double inward=return_side_*s.rate_rad_s, rpm=return_side_*s.encoder_rpm;
        const double elapsed=(s.tick-recovery_phase_tick_)*kDt;
        const bool can_reserve=inward>=-15.*kRad && std::abs(s.angle_rad)<=16.*kRad;
        if (reserving_ && (rpm<=-400. || !can_reserve || elapsed>.60)) {
            reserving_=false; recovery_phase_tick_=s.tick;
        } else if (!reserving_ && can_reserve && rpm>=460. && still && elapsed>.25) {
            reserving_=true; recovery_phase_tick_=s.tick;
        }
        d.event |= (reserving_ ? WheelReserve : ReturnWork) | (return_side_<0 ? ReturnLeft : 0);
        // Motion away must first be removed before the return energy can be built.
        d.target_mj=500.*kInertia*(50.*kRad)*(50.*kRad);
        d.energy_mj=kinetic_mj;
        d.loss_mj=d.correction_mj=0.;
        d.work_mj=d.target_mj+(inward<0. ? kinetic_mj : -kinetic_mj);
        if (reserving_) {
            d.raw_ma=-return_side_*160.;
            return;
        }
        const double torque=bound(.001*d.work_mj/kWorkAngle,-kMaxTorqueNm,kMaxTorqueNm);
        d.raw_ma=return_side_*torque*kMaxMa/kMaxTorqueNm+.08*s.encoder_rpm;
    }

    void observeSwing(const Sensors& s, uint32_t now_us) {
        const int32_t previous=capture_;
        capture_=s.capture_us;
        feet_[0]=s.left_rad-zero_[0]; feet_[1]=s.right_rad-zero_[1];
        const uint32_t age=now_us-uint32_t(capture_);
        if (age>75000 || (previous>=0 && capture_-previous>75000)) {
            frame_count_=0; unload_side_=0; span_us_[0]=span_us_[1]=-1;
            if (age>75000) return;
        }
        // Compare each new exposure with the IMU lean at exposure, including camera delay.
        const double lean=s.angle_rad-s.rate_rad_s*(age*1.e-6);
        const int side=lean>2.*kRad ? 1 : (lean< -2.*kRad ? -1 : unload_side_);
        if (side!=unload_side_) {
            if (unload_side_) {
                const int foot=unload_side_>0 ? 0 : 1;
                span_mm_[foot]=kSoleArmMm*(span_max_-span_min_);
                span_us_[foot]=frame_count_>=3 ? previous : -1;
            }
            unload_side_=side; frame_count_=0;
        }
        if (!side) return;
        const double value=feet_[side>0 ? 0 : 1];
        if (!frame_count_) span_min_=span_max_=value;
        span_min_=std::fmin(span_min_,value); span_max_=std::fmax(span_max_,value);
        ++frame_count_;
    }

public:
#if GRID_LINE_TRIAL
    void enableHeadingLead() { heading_lead_=true; }
    void setGridReference(float right_rad, bool fresh) {
        grid_target_rad_=fresh && std::isfinite(right_rad) ? right_rad : NAN;
    }
#endif
    void reset(int sign) {
        *this=Policy{};
        side_=sign>0 ? 1 : -1;
    }
    void setAlignedFeet(double left, double right) {
        if (!started_ && std::isfinite(left) && std::isfinite(right)) {
            zero_[0]=left; zero_[1]=right; aligned_=true;
        }
    }

    Decision step(const Sensors& s, const whole_body::Motion& body, uint32_t now_us) {
        Decision d;
        d.body=body;
        if ((started_ && s.tick<=last_tick_) || s.capture_us<0 || uint32_t(s.capture_us)>now_us ||
            now_us-uint32_t(s.capture_us)>250000 || !std::isfinite(s.angle_rad) || !std::isfinite(s.rate_rad_s) ||
            !std::isfinite(s.yaw_right_rad) || !std::isfinite(s.encoder_rpm) || !std::isfinite(s.left_rad) ||
            !std::isfinite(s.right_rad)) return d;
        if (!aligned_) setAlignedFeet(s.left_rad,s.right_rad);
        if (!started_) launch_tick_=turn_tick_=s.tick;
        if (capture_<s.capture_us) observeSwing(s,now_us);

        const double ramp=bound((s.tick-launch_tick_)*kDt/.90,0.,1.);
        double course=peaks_seen_==3 ? .5*(heading_at_peak_[0]+heading_at_peak_[1]) : 0.;
#if GRID_LINE_TRIAL
        // Half a cycle ahead, from the mean same-side yaw change over
        // a full cycle. Limit this term alone to 5 deg (0.7 deg centre).
        if (heading_lead_ && peaks_seen_==3 &&
            s.tick-peak_tick_[0]<=240 && s.tick-peak_tick_[1]<=240)
            course+=bound(.25*(turn_delta_[0]+turn_delta_[1]),-5.*kRad,5.*kRad);
        if (peaks_seen_==3 && std::isfinite(grid_target_rad_)) {
            course-=grid_target_rad_;
            d.grid_target_rad=grid_target_rad_;
        }
#endif
        const double centre=ramp*(-3.*kRad+.14*course);
        const double angle=s.angle_rad-centre, speed=s.rate_rad_s;
        int foot=side_>0 ? 0 : 1;
        const double elapsed=(s.tick-turn_tick_)*kDt;
        foot_min_=std::fmin(foot_min_,feet_[foot]);
        excursion_mm_=std::fmax(excursion_mm_,kSoleArmMm*(feet_[foot]-foot_min_));
        departed_|=side_*speed>.18;
        const bool reversed=elapsed>.075 && side_*speed<-.13;
        const bool wheel_spent=elapsed>.25 && side_*s.encoder_rpm>kLimitRpm-kTaperRpm && std::abs(speed)<.11;
        if (reversed || wheel_spent) {
            d.event=reversed && departed_ ? BodyTurn : MissedTransfer;
            if (side_*angle>2.*kRad) {
#if GRID_LINE_TRIAL
                const uint32_t period=s.tick-peak_tick_[foot];
                turn_delta_[foot]=(peaks_seen_&(1u<<foot)) && period>=80 && period<=240
                    ? s.yaw_right_rad-heading_at_peak_[foot] : 0.;
                peak_tick_[foot]=s.tick;
#endif
                heading_at_peak_[foot]=s.yaw_right_rad; peaks_seen_|=1u<<foot;
            }
            if (now_us-uint32_t(capture_)<=75000 && int64_t(capture_)>=int64_t(turn_tick_)*5000) {
                foot_work_[foot]=bound(.85*foot_work_[foot]+.15*(kFootGoal-excursion_mm_),-.8,1.5);
            }
            side_=-side_; foot=1-foot; turn_tick_=s.tick;
            ++visits_[foot];
            foot_min_=feet_[foot]; excursion_mm_=0.; departed_=false;
        }

        // When one foot hardly moved and the other did, give the weaker foot more sway.
        // Using the two complete camera windows prevents normal alternating motion looking like a deficit.
        const int stronger=span_mm_[0]>span_mm_[1] ? 0 : 1;
        const bool recent_spans=span_us_[0]>=0 && span_us_[1]>=0 &&
            now_us-uint32_t(span_us_[0])<=1500000 && now_us-uint32_t(span_us_[1])<=1500000;
        const double deficit=recent_spans && now_us-uint32_t(capture_)<=75000
            ? bound(std::fmin(2.-span_mm_[1-stronger],span_mm_[stronger]-2.)/1.2,0.,1.) : 0.;
        const double amplitude=(4.+ramp*(8.+(foot==stronger ? -5. : 1.)*deficit))*kRad;
        // Shape the roll potential into a quadratic. Feedback is linear in the energy error.
        const double kinetic=500.*kInertia*speed*speed;
        d.energy_mj=kinetic+500.*kOrbitStiffness*angle*angle;
        d.target_mj=500.*kOrbitStiffness*amplitude*amplitude;
        d.loss_mj=.50; d.correction_mj=foot_work_[foot];
        d.work_mj=d.target_mj-d.energy_mj+d.loss_mj+d.correction_mj;
        const double work_direction=std::abs(speed)>.13 ? std::copysign(1.,speed) : side_;
        const double torque=gravitySlope(s.angle_rad)-kOrbitStiffness*angle
            +work_direction*bound(.001*d.work_mj/kWorkAngle,-kMaxTorqueNm,kMaxTorqueNm);
        d.raw_ma=torque*kMaxMa/kMaxTorqueNm+.08*s.encoder_rpm;
        recoverFromStandstill(s,kinetic,d);

        // Enough kinetic energy for a useful crossing was observed below this speed.
        // Above it, a change of the intended support must not turn braking into assistance.
        const double crossing_speed=(75.-(foot==stronger ? 22.*deficit : 0.))*kRad;
        const double surplus=kinetic-500.*kInertia*crossing_speed*crossing_speed;
        if (surplus>0.) {
            const double motion=std::copysign(1.,speed);
            const double braking_ma=surplus*.001*kMaxMa/(kWorkAngle*kMaxTorqueNm);
            d.raw_ma=motion*std::fmin(motion*d.raw_ma,-braking_ma);
        }
        const double start_limit=580.+220.*ramp;
        d.torque_limited=std::abs(d.raw_ma)>kMaxMa;
        d.requested_ma=bound(d.raw_ma,-start_limit,start_limit);
        // A-B-control crossover per leg. Remove 10% of an assisting command only.
        // No added drive, braking, recovery or startup excitation.
        const unsigned visit=(visits_[foot]+foot)%6u;
        const bool before=visit==1u || visit==4u;
        const bool after=visit==2u || visit==3u;
        const double phase=side_*s.angle_rad;
        const bool in_window=(before && phase>=-6.*kRad && phase<0.) ||
                             (after && phase>=0. && phase<6.*kRad);
        if (in_window && s.tick-launch_tick_>=600u && !return_side_ &&
            now_us-uint32_t(capture_)<=75000u && side_*speed>.13 &&
            side_*d.requested_ma>0. && side_*s.encoder_rpm<kLimitRpm) {
            d.requested_ma*=.90;
            d.event|=TimingProbe;
        }
        d.rpm_room=std::fmax(0.,kLimitRpm-std::copysign(1.,d.requested_ma)*s.encoder_rpm);
        d.rpm_limited=d.requested_ma!=0. && d.rpm_room<kTaperRpm;
        d.output_ma=d.requested_ma*bound(d.rpm_room/kTaperRpm,0.,1.);
        d.swing_side=side_; d.elapsed_s=(s.tick-turn_tick_)*kDt;
        d.foot_goal_mm=kFootGoal; d.excursion_mm=excursion_mm_; d.foot_ahead_mm=kSoleArmMm*feet_[foot];
        d.work_cap_mj=1000.*kWorkAngle*kMaxTorqueNm;
        d.commanded_stroke_work_mj=side_*d.requested_ma*d.work_cap_mj/kMaxMa;
        last_tick_=s.tick; started_=d.valid=true;
        return d;
    }
};
} // namespace step_energy
