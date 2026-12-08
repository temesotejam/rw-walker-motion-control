#pragma once

#include "whole_body_motion.h"
#include <cmath>
#include <cstdint>

namespace step_energy {
constexpr char kPolicyId[] = "step_energy_support_work_v4";
constexpr double kPi=3.14159265358979323846, kRad=kPi/180., kDt=.005;
constexpr double kInertia=1./(1000.*.24919524904456966), kStiffness=kInertia*113.73155224703181;
constexpr double kRollGoal=4.9, kFootGoal=3.9, kLossGain=.18, kMissedS=.54;
constexpr double kWorkAngle=5.*kRad, kMaxTorqueNm=.016, kMaxMa=800., kLimitRpm=550., kTaperRpm=95.;
constexpr double kSoleArmMm=80.8, kTargetMj=500.*kStiffness*(kRollGoal-1.)*(kRollGoal-1.)*kRad*kRad;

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
};

inline double bound(double x, double lo, double hi) { return std::fmax(lo,std::fmin(hi,x)); }

class Policy {
    int side_;
    int32_t last_capture_;
    uint32_t first_tick_, last_tick_, launch_tick_;
    bool have_tick_, aligned_, departed_, moving_, retrying_transfer_;
    double start_roll_, max_travel_, minimum_, excursion_, initial_roll_, start_excursion_, yaw_, yaw_rate_;
    double zero_[2], foot_[2], loss_[2];

    void feet(const Sensors& s) {
        if (!aligned_) setAlignedFeet(s.left_rad,s.right_rad);
        if (s.capture_us<=last_capture_) return;
        foot_[0]=s.left_rad-zero_[0];
        foot_[1]=s.right_rad-zero_[1];
        last_capture_=s.capture_us;
    }

    double startingCurrent(double current, double now, double angle, double rate) {
        if (moving_) return current;
        if (!have_tick_) initial_roll_=angle;
        start_excursion_=std::fmax(start_excursion_,std::abs(angle-initial_roll_));
        const double lean=start_excursion_/kRad;
        const double travel=kSoleArmMm*std::fmax(0.,std::fmax(foot_[0],foot_[1]));
        const double ready=bound(std::fmin(lean/3.,travel/2.),0.,1.);
        moving_=ready>=1.;
        if (current*rate<0. && std::abs(rate)>.12) return current;
        double limit=580.+135.*ready;
        if (now>.5 && lean<1. && travel<1.) limit+=std::fmin(130.,200.*(now-.5));
        return bound(current,-limit,limit);
    }

public:
    Policy() { reset(1); }
    void reset(int start_sign) {
        side_=start_sign>0 ? 1 : -1;
        have_tick_=aligned_=departed_=moving_=retrying_transfer_=false;
        first_tick_=last_tick_=launch_tick_=0; last_capture_=-1;
        start_roll_=max_travel_=minimum_=excursion_=initial_roll_=start_excursion_=yaw_=yaw_rate_=0.;
        for (int i=0;i<2;++i) zero_[i]=foot_[i]=loss_[i]=0.;
    }
    void setAlignedFeet(double left, double right) {
        if (!have_tick_ && std::isfinite(left) && std::isfinite(right)) { zero_[0]=left; zero_[1]=right; aligned_=true; }
    }

    Decision step(const Sensors& s, const whole_body::Motion& body, uint32_t decision_us) {
        Decision d;
        d.body=body;
        if ((have_tick_ && s.tick<=last_tick_) || s.capture_us<0 || uint32_t(s.capture_us)>decision_us ||
            decision_us-uint32_t(s.capture_us)>250000 || !std::isfinite(s.angle_rad) || !std::isfinite(s.rate_rad_s) ||
            !std::isfinite(s.yaw_right_rad) || !std::isfinite(s.encoder_rpm) || !std::isfinite(s.left_rad) ||
            !std::isfinite(s.right_rad)) return d;
        if (!have_tick_) first_tick_=launch_tick_=s.tick;
        feet(s);
        const double dt=(have_tick_ ? s.tick-last_tick_ : 1u)*kDt;
        yaw_rate_+=(s.yaw_right_rad-yaw_-dt*yaw_rate_)/(.2+dt);
        yaw_=s.yaw_right_rad;
        const double steer=bound(-.20*(yaw_+.24*yaw_rate_)/kRad,-2.8,2.8);
        const double angle=s.angle_rad-bound(-.16*yaw_,-3.4*kRad,3.4*kRad);
        if (!have_tick_) start_roll_=angle;
        const double v=std::isfinite(body.hip_mm_s) ? body.hip_mm_s : 0.;
        const double posture=std::isfinite(body.pitch_ahead_rad) ? bound((7.-std::abs(body.pitch_ahead_rad)/kRad)/4.,0.,1.) : 0.;
        auto foot=side_>0 ? 0 : 1;
        double goal=kFootGoal-side_*steer;
        const bool fresh=decision_us-uint32_t(s.capture_us)<=75000;
        minimum_=std::fmin(minimum_,foot_[foot]);
        excursion_=std::fmax(excursion_,kSoleArmMm*(foot_[foot]-minimum_));
        max_travel_=std::fmax(max_travel_,side_*(angle-start_roll_));
        departed_|=side_*s.rate_rad_s>.12;
        double elapsed=(s.tick-first_tick_)*kDt;
        if (elapsed>.10) {
            if (departed_ && side_*s.rate_rad_s<-.045 && max_travel_>kRad)
                d.event=side_*angle<0. ? MissedTransfer : BodyTurn;
            else if (side_*angle>1.8*kRad && fresh && excursion_>=goal+bound(.10*v,0.,3.)) d.event=FootTravel;
            else if (side_*angle>1.8*kRad && side_*angle>=(kRollGoal-.40*side_*steer)*kRad) d.event=RollTarget;
            else if (elapsed>kMissedS && max_travel_<1.2*kRad) d.event=MissedTransfer;
        }
        if (d.event) {
            if (fresh && int64_t(s.capture_us)>=int64_t(first_tick_)*5000)
                loss_[foot]=bound(.9*loss_[foot]+kLossGain*(goal-excursion_),-.6,1.6);
            // When the wheel can still accelerate in this direction, finish the missed transfer.
            const bool wheel_can_assist=side_*s.encoder_rpm<kLimitRpm-kTaperRpm;
            retrying_transfer_=d.event==MissedTransfer && side_*angle<0. && wheel_can_assist;
            if (!retrying_transfer_) side_=-side_;
            foot=side_>0 ? 0 : 1; goal=kFootGoal-side_*steer;
            first_tick_=s.tick; start_roll_=angle; minimum_=foot_[foot]; departed_=false;
            max_travel_=excursion_=elapsed=0.;
        }

        d.swing_side=side_; d.elapsed_s=elapsed; d.foot_goal_mm=goal; d.excursion_mm=excursion_;
        d.energy_mj=500.*(kInertia*s.rate_rad_s*s.rate_rad_s+kStiffness*angle*angle);
        // A failed transfer needs lateral work even while the hip has no forward speed.
        const double transfer_gain=retrying_transfer_ ? 1. : bound(v/16.,0.,1.);
        const double reference=(kRollGoal-1.+2.*transfer_gain*posture)*kRad;
        d.target_mj=500.*kStiffness*reference*reference;
        const bool outward=side_*angle>0. && side_*s.rate_rad_s>0.;
        d.foot_ahead_mm=kSoleArmMm*foot_[foot]; // Measured reach, reported on the camera clock.
        double room=bound(.80+.10*std::fmax(0.,goal-excursion_)+std::fmax(0.,loss_[foot]),.70,1.40);
        if (outward) room*=std::fmax(.35,posture);
        else room=std::fmax(room,1.25);
        d.loss_mj=.95+(!outward && elapsed>.3 ? .55 : 0.);
        d.correction_mj=loss_[foot]; d.yaw_mj=-.20*side_*steer;
        d.work_mj=d.target_mj-d.energy_mj+d.loss_mj+d.correction_mj+d.yaw_mj;
        d.work_cap_mj=room;
        // Requested work over a virtual 5-degree stroke toward the selected support.
        // Mechanical power on the actual moving torso has sign torque * measured roll rate.
        d.commanded_stroke_work_mj=bound(d.work_mj,-std::fmin(.55,d.energy_mj),room);
        d.raw_ma=side_*d.commanded_stroke_work_mj*.001*kMaxMa/(kWorkAngle*kMaxTorqueNm);
        d.torque_limited=std::abs(d.raw_ma)>kMaxMa;
        d.requested_ma=bound(d.raw_ma,-kMaxMa,kMaxMa);
        d.rpm_room=std::fmax(0.,kLimitRpm-std::copysign(1.,d.requested_ma)*s.encoder_rpm);
        d.rpm_limited=d.requested_ma!=0. && d.rpm_room<kTaperRpm;
        d.output_ma=startingCurrent(d.requested_ma*bound(d.rpm_room/kTaperRpm,0.,1.),(s.tick-launch_tick_)*kDt,s.angle_rad,s.rate_rad_s);
        have_tick_=d.valid=true; last_tick_=s.tick;
        return d;
    }
};
} // namespace step_energy
