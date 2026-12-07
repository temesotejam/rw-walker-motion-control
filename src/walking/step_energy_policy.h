#pragma once

#include <cmath>
#include <cstdint>

// Port of robust_step_energy.TRANSFER_V2. All angles are radians. Output is signed
// driver current (mA). Call once per 5 ms control sample after reset().
namespace step_energy {

constexpr char kPolicyId[] = "step_energy_transfer_v2";
constexpr double kPi = 3.14159265358979323846;
constexpr double kRad = kPi / 180.0;
constexpr double kDt = .005;
constexpr double kHalfPeriod = .417;
constexpr double kStartHalfPeriod = .47;
constexpr double kYawWorkShare = .50;
constexpr double kLead = .067;
constexpr double kPeakRad = 7.3 * kRad;
constexpr double kPhaseFeedback = 4.6;
constexpr double kLossMj = 1.5;
constexpr double kFootMjPerMm = .15;
constexpr double kYawMjPerDeg = .12;
constexpr double kResidualGain = .19;
constexpr double kTurnTimingPerDeg = -.040;
constexpr double kInertia = 1.0 / (1000.0 * .24919524904456966);
constexpr double kStiffness = kInertia * 113.73155224703181;
constexpr double kTargetMj = 500.0 * kStiffness * (kPeakRad * kPeakRad);
constexpr double kTargetMm = 8.0;
constexpr double kSoleArmMm = 80.81111;
constexpr double kWorkAngle = 5.0 * kRad;
constexpr double kMaxTorqueNm = .016;
constexpr double kMaxMa = 800.0;
constexpr double kLimitRpm = 550.0;
constexpr double kTaperRpm = 95.0;

struct Sensors {
    uint32_t tick;
    int32_t capture_us;        // Latest jointly valid measured frame, relative to run start; -1 before first.
    double angle_rad;          // Positive right lean, unloading the left foot.
    double rate_rad_s;
    double yaw_right_rad;      // Relative unwrapped yaw, right positive.
    double encoder_rpm;        // Roller driver sign.
    double left_rad;           // Both foot angles positive forwards; hold last measured frame.
    double right_rad;
};

struct Decision {
    int8_t swing_side, input_side;
    bool torque_limited, rpm_limited;
    double phase_rad, phase_rate_rad_s, step_mm;
    double target_mj, energy_mj, loss_mj, correction_mj, foot_mj, yaw_mj, work_mj;
    double raw_ma, requested_ma, rpm_room, output_ma;
    bool valid;
};

inline double clip(double value, double limit) {
    return value < -limit ? -limit : (value > limit ? limit : value);
}

class Policy {
public:
    Policy() { reset(1); }

    void reset(int start_sign) {
        phase_ = start_sign > 0 ? 0.0 : kPi;
        side_ = 0;
        previous_roll_ = peak_ = peak_lead_ = return_lead_ = 0.0;
        reached_ = has_return_ = have_feet_ = false;
        for (int i = 0; i < 2; ++i) {
            length_[i] = kTargetMm;
            loss_correction_[i] = 0.0;
            completed_motion_[i] = 0.;
            motion_tick_[i] = 0;
        }
        last_capture_us_ = -1;
        initial_left_ = initial_right_ = foot_lead_ = foot_lead_rate_ = 0.0;
        previous_yaw_ = yaw_rate_ = 0.0;
        have_tick_ = false;
        last_tick_ = 0;
        last_phase_rate_ = kPi / kStartHalfPeriod;
        cross_tick_ = 0;
        motion_capture_us_ = -1;
        have_minimum_ = false;
        minimum_foot_ = previous_foot_ = motion_mm_ = 0.;
    }

    void setAlignedFeet(double left_rad, double right_rad) {
        if (!have_tick_ && std::isfinite(left_rad) && std::isfinite(right_rad)) {
            initial_left_ = left_rad;
            initial_right_ = right_rad;
            have_feet_ = true;
        }
    }

    Decision step(const Sensors& s) {
        Decision d{};
        if ((have_tick_ && s.tick <= last_tick_) || !std::isfinite(s.angle_rad) || !std::isfinite(s.rate_rad_s) || !std::isfinite(s.yaw_right_rad)
                || !std::isfinite(s.encoder_rpm) || !std::isfinite(s.left_rad) || !std::isfinite(s.right_rad)) {
            return d;
        }
        // Only phase coasts across unobserved ticks. Keep one decision per live observation.
        const uint32_t skipped = have_tick_ ? s.tick - last_tick_ - 1U : s.tick;
        const double elapsed_s = (static_cast<double>(skipped) + 1.0) * kDt;
        if (skipped) phase_ = std::fmod(phase_ + last_phase_rate_ * (skipped * kDt), 2.0 * kPi);
        const int old_side = side_;
        const bool new_image = s.capture_us > last_capture_us_;
        observe_swing(s.angle_rad, measured_lead(s));
        const double progress = observe_transfer(s, new_image, old_side);
        const double half_period = kStartHalfPeriod + (kHalfPeriod - kStartHalfPeriod)*progress;
        const double nominal_rate = kPi / half_period;
        const double sine = std::sin(phase_);
        const double phase_error = (s.angle_rad * std::cos(phase_) - s.rate_rad_s * sine / nominal_rate) / kPeakRad;
        yaw_rate_ += (s.yaw_right_rad - previous_yaw_ - elapsed_s * yaw_rate_) / (.25 + elapsed_s);
        previous_yaw_ = s.yaw_right_rad;
        const double projected_yaw_deg = (s.yaw_right_rad + .4 * yaw_rate_) / kRad;
        d.phase_rad = phase_;
        d.phase_rate_rad_s = (nominal_rate + kPhaseFeedback*(kHalfPeriod/half_period)*clip(phase_error, 1.0))
                        * (1.0 + sine*clip(kTurnTimingPerDeg * projected_yaw_deg, .50));
        const double push = std::cos(phase_ + d.phase_rate_rad_s * kLead);
        d.swing_side = side_;
        d.input_side = push >= 0.0 ? 1 : -1;
        const int index = index_for(d.input_side);
        d.step_mm = length_[index];
        d.target_mj = kTargetMj;
        d.energy_mj = 500.0 * (kInertia * (s.rate_rad_s * s.rate_rad_s) + kStiffness * (s.angle_rad * s.angle_rad));
        if (d.input_side*s.rate_rad_s > 0. && s.angle_rad*s.rate_rad_s > 0.) {
            const double future = s.angle_rad + kLead*s.rate_rad_s;
            const double further_rise = 500.*kStiffness*(future*future - s.angle_rad*s.angle_rad);
            // Outward work adds to the rise already expected over the drive lead.
            d.energy_mj += (1.-progress)*std::fmax(0.,further_rise);
        }
        d.loss_mj = kLossMj;
        d.correction_mj = loss_correction_[index];
        d.foot_mj = kFootMjPerMm * clip(kTargetMm - d.step_mm, 10.0);
        const double base = d.target_mj - d.energy_mj + d.loss_mj + d.correction_mj + d.foot_mj;
        const double late = std::fmax(0.,std::fmin(1.,(s.tick-cross_tick_)*kDt/kStartHalfPeriod-1.));
        const double kinetic = 500.*kInertia*(s.rate_rad_s*s.rate_rad_s);
        // A late return must cover the measured model's crossing loss. Braking
        // can use kinetic energy; gravity at a motionless stance is not itself free drive.
        const double floor = (d.input_side*s.angle_rad < 0. ? kLossMj : 0.) - kinetic;
        const double recovery = late*std::fmax(0.,floor-base);
        d.loss_mj += recovery;
        const double yaw_work = d.input_side*kYawMjPerDeg*clip(s.yaw_right_rad/kRad,35.);
        const double limited_yaw = clip(yaw_work,kYawWorkShare*std::abs(base+recovery));
        d.yaw_mj = yaw_work + late*(limited_yaw-yaw_work);
        d.work_mj = d.target_mj - d.energy_mj + d.loss_mj + d.correction_mj + d.foot_mj + d.yaw_mj;
        const double torque = .001 * d.work_mj * push / kWorkAngle;
        d.torque_limited = std::abs(torque) > kMaxTorqueNm;
        d.raw_ma = kMaxMa * (torque / kMaxTorqueNm);
        d.requested_ma = kMaxMa * clip(torque / kMaxTorqueNm, 1.0);
        const int drive_sign = d.requested_ma >= 0.0 ? 1 : -1;
        d.rpm_room = std::fmax(0.0, kLimitRpm - drive_sign * s.encoder_rpm);
        d.rpm_limited = d.requested_ma != 0.0 && d.rpm_room < kTaperRpm;
        d.output_ma = d.requested_ma * std::fmin(1.0, d.rpm_room / kTaperRpm);
        d.valid = true;
        phase_ = std::fmod(phase_ + d.phase_rate_rad_s * kDt, 2.0 * kPi);
        last_tick_ = s.tick;
        have_tick_ = true;
        last_phase_rate_ = d.phase_rate_rad_s;
        return d;
    }

private:
    static int index_for(int side) { return side > 0 ? 0 : 1; }

    double observe_transfer(const Sensors& s, bool new_image, int old_side) {
        if (old_side != side_) {
            if (old_side) {
                const int i = index_for(old_side);
                completed_motion_[i] = std::fmax(0.,std::fmin(1.,(motion_mm_-1.)/(kTargetMm-1.)));
                motion_tick_[i] = s.tick;
            }
            cross_tick_ = s.tick;
            motion_mm_ = 0.;
            motion_capture_us_ = -1;
            have_minimum_ = false;
        }
        const int64_t at = int64_t(s.tick)*5000;
        if (side_ && new_image && int64_t(cross_tick_)*5000 <= s.capture_us
                && s.capture_us <= at && at-s.capture_us <= 75000) {
            const double foot = side_ > 0 ? s.left_rad : s.right_rad;
            if (motion_capture_us_ < 0 || s.capture_us-motion_capture_us_ > 75000) {
                have_minimum_ = false;
            } else {
                // A single anomalous image cannot supply the minimum or the peak.
                const double trough = std::fmax(previous_foot_,foot);
                minimum_foot_ = have_minimum_ ? std::fmin(minimum_foot_,trough) : trough;
                have_minimum_ = true;
                const double advance = std::fmin(previous_foot_,foot) - minimum_foot_;
                motion_mm_ = std::fmax(motion_mm_,kSoleArmMm*advance);
            }
            previous_foot_ = foot;
            motion_capture_us_ = s.capture_us;
        }
        const uint32_t oldest = motion_tick_[0] < motion_tick_[1] ? motion_tick_[0] : motion_tick_[1];
        const double recent = std::fmax(0.,std::fmin(1.,3.-(s.tick-oldest)*kDt/kStartHalfPeriod));
        return recent*std::fmin(completed_motion_[0],completed_motion_[1]);
    }

    double measured_lead(const Sensors& s) {
        if (!have_feet_) {
            initial_left_ = s.left_rad;
            initial_right_ = s.right_rad;
            have_feet_ = true;
        }
        if (s.capture_us > last_capture_us_) {
            const double gap = kSoleArmMm * ((s.left_rad - initial_left_) - (s.right_rad - initial_right_));
            if (last_capture_us_ >= 0) {
                const double elapsed = (s.capture_us - last_capture_us_) * 1.e-6;
                foot_lead_rate_ = clip((gap - foot_lead_) / elapsed, 160.0);
            }
            foot_lead_ = gap;
            last_capture_us_ = s.capture_us;
        }
        const double age = std::fmin(.050, std::fmax(0.0, (5000.0 * s.tick - last_capture_us_) * 1.e-6));
        return foot_lead_ + age * foot_lead_rate_;
    }

    void observe_swing(double angle, double gap) {
        const int crossed = (previous_roll_ <= 0.0 && angle > 0.0) ? 1 :
                            ((previous_roll_ >= 0.0 && angle < 0.0) ? -1 : 0);
        if (crossed && (!side_ || (reached_ && crossed != side_))) {
            if (side_) {
                const int index = index_for(side_);
                const double observed = .5 * (peak_lead_ + (has_return_ ? return_lead_ : side_ * gap));
                length_[index] += .5 * (observed - length_[index]);
                const double measured_energy = 500.0 * kStiffness * (peak_ * peak_);
                loss_correction_[index] = clip(.85 * loss_correction_[index]
                                            + kResidualGain * (kTargetMj - measured_energy), 3.0);
            }
            side_ = static_cast<int8_t>(crossed);
            peak_ = peak_lead_ = 0.0;
            has_return_ = reached_ = false;
        }
        if (side_) {
            peak_ = std::fmax(peak_, side_ * angle);
            peak_lead_ = std::fmax(peak_lead_, side_ * gap);
            reached_ = reached_ || peak_ >= 1.5 * kRad;
            if (side_ * previous_roll_ > 2.5 * kRad && side_ * angle <= 2.5 * kRad) {
                return_lead_ = side_ * gap;
                has_return_ = true;
            }
        }
        previous_roll_ = angle;
    }

    double phase_, previous_roll_, peak_, peak_lead_, return_lead_;
    int8_t side_;
    bool reached_, has_return_, have_feet_;
    double length_[2], loss_correction_[2];
    int32_t last_capture_us_;
    double initial_left_, initial_right_, foot_lead_, foot_lead_rate_, previous_yaw_, yaw_rate_;
    bool have_tick_;
    uint32_t last_tick_;
    double last_phase_rate_;
    double completed_motion_[2], minimum_foot_, previous_foot_, motion_mm_;
    uint32_t motion_tick_[2], cross_tick_;
    int32_t motion_capture_us_;
    bool have_minimum_;
};

}  // namespace step_energy
