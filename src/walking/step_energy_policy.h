#pragma once

#include "whole_body_motion.h"
#include <cmath>
#include <cstdint>

namespace step_energy {
#if GRID_LINE_TRIAL
constexpr char kPolicyId[] = "step_energy_grid_v3";
#else
constexpr char kPolicyId[] = "step_energy_rocker_work_v7";
#endif
constexpr double kPi=3.14159265358979323846, kRad=kPi/180., kDt=.005;
constexpr double kInertia=1./(1000.*.24919524904456966);
constexpr double kFootGoal=1.25, kHalfCyclePeriod=0.32;
constexpr double kLaunchDeg=1.7, kWorkAngle=kLaunchDeg*kRad;
constexpr double kMaxTorqueNm=.016, kMaxMa=800., kLimitRpm=550., kTaperRpm=95.;
constexpr double kStartLimitMa=260., kCurrentLimitMa=400., kSlewMa=30., kLossMj=.075;
constexpr uint32_t kTransferTicks=60;
constexpr double kSoleArmMm=80.8;
constexpr double kOrbitStiffness=kInertia*(kPi/kHalfCyclePeriod)*(kPi/kHalfCyclePeriod);
constexpr double kInitialTargetMj=500.*kOrbitStiffness*(kLaunchDeg*kRad)*(kLaunchDeg*kRad);

struct Sensors {
    uint32_t tick;
    int32_t capture_us;  // Latest jointly valid measured exposure, relative to run start.
    double angle_rad, rate_rad_s, yaw_right_rad, encoder_rpm, left_rad, right_rad;
};

enum Event : int8_t { NoEvent, BodyTurn, FootTravel, RollTarget, MissedTransfer };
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

class Policy {
#if GRID_LINE_TRIAL
    float grid_target_rad_=NAN;
    bool heading_lead_=false;
    double turn_delta_[2]{};
    uint32_t peak_tick_[2]{};
#endif
    int side_=1;
    bool started_=false, aligned_=false, departed_=false;
    uint32_t turn_tick_=0, last_tick_=0;
    double last_ma_=0.;
    int32_t capture_=-1;
    double zero_[2]{}, feet_[2]{}, foot_work_[2]{}, heading_at_peak_[2]{};
    unsigned peaks_seen_=0;
    int moving_side_=0;
    double initial_roll_=0.;
    double previous_rate_=0., older_rate_=0.;
    uint8_t previous_count_=0;
    double foot_min_=0., excursion_mm_=0.;
    unsigned frames_=0;

    // Reject rapid changes of sign from a single gyro sample. Do not carry a
    // rate across a missed control slot. The overspeed check still uses raw.
    double motionRate(const Sensors& s) {
        if (!started_ || s.tick!=last_tick_+1u) previous_count_=0;
        const double rate=previous_count_==2 ?
            (s.rate_rad_s+previous_rate_+older_rate_)/3. : s.rate_rad_s;
        older_rate_=previous_rate_;
        previous_rate_=s.rate_rad_s;
        if (previous_count_<2) ++previous_count_;
        return rate;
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
        if (!started_) {
            turn_tick_=s.tick;
            initial_roll_=bound(s.angle_rad,-4.*kRad,4.*kRad);
        }
        // Trace the selected foot only on new exposures. An old image or
        // a tracking gap must not create a false step or a learned loss.
        if (capture_<s.capture_us) {
            const int32_t previous=capture_;
            capture_=s.capture_us;
            feet_[0]=s.left_rad-zero_[0]; feet_[1]=s.right_rad-zero_[1];
            if (previous<0 || capture_-previous>75000) {
                frames_=0; excursion_mm_=0.; foot_min_=feet_[side_>0 ? 0 : 1];
            }
            if (now_us-uint32_t(capture_)<=75000 && int64_t(capture_)>=int64_t(turn_tick_)*5000) {
                const double pos=feet_[side_>0 ? 0 : 1];
                if (!frames_) foot_min_=pos;
                ++frames_;
                foot_min_=std::fmin(foot_min_,pos);
                excursion_mm_=std::fmax(excursion_mm_,kSoleArmMm*(pos-foot_min_));
            }
        }
        const double goal=kFootGoal;
        // Use measured reversals for heading, even if a command timed out
        // before the body reached the peak. The two can be out of phase.
        const double speed=motionRate(s);
        const int moving=std::abs(speed)>4.*kRad ? (speed>0. ? 1 : -1) : moving_side_;
        if (moving_side_ && moving!=moving_side_ &&
            moving_side_*(s.angle_rad-initial_roll_)>.6*kRad) {
            const int foot=moving_side_>0 ? 0 : 1;
#if GRID_LINE_TRIAL
            const uint32_t period=s.tick-peak_tick_[foot];
            turn_delta_[foot]=(peaks_seen_&(1u<<foot)) && period>=80 && period<=240
                ? s.yaw_right_rad-heading_at_peak_[foot] : 0.;
            peak_tick_[foot]=s.tick;
#endif
            heading_at_peak_[foot]=s.yaw_right_rad; peaks_seen_|=1u<<foot;
        }
        moving_side_=moving;
        double course=peaks_seen_==3 ? .5*(heading_at_peak_[0]+heading_at_peak_[1]) : 0.;
#if GRID_LINE_TRIAL
        // Half a cycle ahead, from the mean same-side yaw change over
        // a full cycle. Limit this term alone to 5 deg before scaling.
        if (heading_lead_ && peaks_seen_==3 &&
            s.tick-peak_tick_[0]<=240 && s.tick-peak_tick_[1]<=240)
            course+=bound(.25*(turn_delta_[0]+turn_delta_[1]),-5.*kRad,5.*kRad);
        if (peaks_seen_==3 && std::isfinite(grid_target_rad_)) {
            course-=grid_target_rad_;
            d.grid_target_rad=grid_target_rad_;
        }
#endif
        const double kinetic=500.*kInertia*speed*speed;
        const double centre=initial_roll_+bound(0.045*course,-kRad,kRad);
        const double angle=s.angle_rad-centre;
        int foot=side_>0 ? 0 : 1;
        const uint32_t span=s.tick-turn_tick_;
        departed_|=side_*speed>.18;
        // Reverse on a resolved peak. If support never changes, reverse the
        // request at the same energy instead of winding up the wheel.
        const bool reversed=span>40 && departed_ && side_*speed<-.13 &&
            side_*(s.angle_rad-initial_roll_)>1*kRad;
        if (reversed || span>=kTransferTicks) {
            d.event=reversed ? BodyTurn : MissedTransfer;
            if (frames_>=3 && now_us-uint32_t(capture_)<=75000) {
                foot_work_[foot]=bound(.85*foot_work_[foot]+0.006*(goal-excursion_mm_),-.12,.12);
            }
            side_=-side_; foot=1-foot; turn_tick_=s.tick;
            frames_=0; excursion_mm_=0.; departed_=false;
        }

        // Only the outgoing side has gained height towards this target.
        // On the return, credit the energy actually recovered as speed.
        const double rise=std::fmax(0.,side_*angle);
        d.energy_mj=kinetic+500.*kOrbitStiffness*rise*rise;
        d.target_mj=kInitialTargetMj;
        d.loss_mj=kLossMj; d.correction_mj=foot_work_[foot];
        d.work_mj=d.target_mj-d.energy_mj+d.loss_mj+d.correction_mj;
        // Assist against the restoring moment and add the missing work per
        // radian. Fade both as the predicted roll approaches the fixed goal.
        const double fraction=bound(1.-side_*(angle+0.055*speed)/kWorkAngle,0.,1.);
        const double assist=0.55*kOrbitStiffness*kWorkAngle;
        const double extra=bound(.001*d.work_mj/kWorkAngle,0.,kMaxTorqueNm);
        double torque=side_*(assist+extra)*fraction;
        if (std::abs(speed)>42.*kRad && speed*torque>0.) torque=0.;
        // Raw overspeed braking and RPM reduction take priority over slew.
        constexpr double brake_rate=45.*kRad;
        const bool brake=std::abs(s.rate_rad_s)>brake_rate;
        if (brake) {
            const double excess=.5*kInertia*(s.rate_rad_s*s.rate_rad_s-brake_rate*brake_rate);
            torque=-std::copysign(std::fmin(kMaxTorqueNm,excess/kWorkAngle),s.rate_rad_s);
        }
        d.raw_ma=torque*kMaxMa/kMaxTorqueNm+(brake ? 0. : .08*s.encoder_rpm);
        const double last=started_ && last_tick_+1==s.tick ? last_ma_ : 0.;
        // A timeout is not proof that a foot unloaded. Keep the lower
        // ceiling until both IMU reversals have actually been observed.
        const double limit=peaks_seen_==3 ? kCurrentLimitMa : kStartLimitMa;
        const double limited=bound(d.raw_ma,-limit,limit);
        d.requested_ma=brake ? limited : bound(limited,last-kSlewMa,last+kSlewMa);
        d.torque_limited=d.raw_ma!=d.requested_ma;
        d.rpm_room=std::fmax(0.,kLimitRpm-std::copysign(1.,d.requested_ma)*s.encoder_rpm);
        d.rpm_limited=d.requested_ma!=0. && d.rpm_room<kTaperRpm;
        d.output_ma=d.requested_ma*bound(d.rpm_room/kTaperRpm,0.,1.);
        last_ma_=d.output_ma;
        d.swing_side=side_; d.elapsed_s=(s.tick-turn_tick_)*kDt;
        d.foot_goal_mm=goal; d.excursion_mm=excursion_mm_; d.foot_ahead_mm=kSoleArmMm*feet_[foot];
        d.work_cap_mj=1000.*kWorkAngle*kMaxTorqueNm*limit/kMaxMa;
        d.commanded_stroke_work_mj=side_*d.requested_ma*d.work_cap_mj/limit;
        last_tick_=s.tick; started_=d.valid=true;
        return d;
    }
};
} // namespace step_energy
