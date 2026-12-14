#pragma once
#include "walking/grid_line.h"

// PC experiment. Not linked into the firmware. Exposure times and right-positive
// gyro angles are relative to the start of the run. No external camera inputs.
namespace grid_study {
class Guide {
public:
    enum Mode { Gyro, Bearing, Stripe };

    Mode mode(int32_t now) const {
        if (directions_ < 2 || now < bearingUs_ || now-bearingUs_ > grid_line::kFreshUs)
            return Gyro;
        return !lost_ && matches_ >= 3 && now >= last_ &&
               now-last_ <= grid_line::kFreshUs ? Stripe : Bearing;
    }
    float reference(int32_t now) const {
        // A 130 mm lateral look-ahead instead of 65 mm halves the lateral
        // command relative to the reference estimated from line orientation.
        switch (mode(now)) {
        case Stripe: return grid_line::limit(.5f*(aim_+bias_),.26f);
        case Bearing: return bias_;
        default: return 0;
        }
    }
    // Diagnostic only. The most recent match is not necessarily usable.
    float row() const { return row_; }
    void invalidate() { matches_=directions_=0; }

    void observe(int32_t us, const grid_line::View& v, float yaw, float roll) {
        if (us<0 || us<=seen_) return;
        seen_=us;
        if (!v.valid() || !std::isfinite(v.y) || !std::isfinite(v.slope) ||
            !std::isfinite(yaw) || !std::isfinite(roll)) { invalidate(); return; }

        // Use the detector's perspective correction for parallel stripes.
        // 0.636 rad per unit slope from the earlier run. Anchor the relative
        // direction at launch, correcting for motion before the third image.
        const float residual=yaw+.636f*(v.slope-(v.y-113.f)/450.f);
        if (anchors_<3) {
            if (us>500000) return;
            if (anchors_ && std::fabs(residual-origin_)>kAngleGate) { invalidate(); return; }
            origin_+=(residual-origin_)/float(++anchors_);
        }
        if (std::fabs(residual-origin_)>kAngleGate) { invalidate(); return; }
        if (anchors_==3) {
            if (bearingUs_<0 || us-bearingUs_>grid_line::kFreshUs) directions_=0;
            bias_+= (directions_ ? .22f : 1.f)*(residual-origin_-bias_);
            bearingUs_=us;
            if (directions_<2) ++directions_;
        }
        // Failure to identify the starting stripe never disables bearing.
        if (lost_) return;
        const int32_t gap=last_<0 ? 0 : us-last_;
        if (gap>grid_line::kIdentityUs || (last_<0 && us>500000)) { lost_=true; return; }
        if (gap>grid_line::kFreshUs) matches_=0;

        // 10 mm grid. For rolling without slip, the first-order camera
        // translation cancels ray rotation at the floor. R*(r-sin r)/10
        // is approximately 2.5*r^3 for a 150 mm radius and small roll r.
        const float dyaw=last_<0 ? 0 : yaw-yaw_;
        const float drift=last_<0 ? 0 : 2.5f*(roll*roll*roll-roll_*roll_*roll_);
        const float prediction=ratio_+6.5f*dyaw+drift;
        const float centre=(v.y-113.f)/v.period;
        const float k=std::round(prediction-centre);
        const float distance=std::fabs(centre+k-prediction);
        // Distance to the adjacent stripe is 1-distance, even if hidden.
        // Pivot uncertainty within the sole is +/-28 mm. The test envelope
        // adds 4 mm of slip and 1.6 mm for projection and measurement errors.
        if (last_>=0 && 1.f-distance<=2.8f*std::fabs(dyaw)+.56f) { lost_=true; return; }
        const float gate=last_<0 ? .45f : (gap>grid_line::kFreshUs ? .25f : .38f);
        if (std::fabs(k)>3 || !(v.mask & (1u<<(3+int(k)))) || distance>gate ||
            std::fabs((centre+k)*v.period)>103.f) { matches_=0; return; }
        ratio_=centre+k;
        row_=v.y+k*v.period;
        yaw_=yaw; roll_=roll; last_=us;
        const float aim=yaw+grid_line::limit(-ratio_/6.5f,.45f);
        aim_+= (matches_ ? .22f : 1.f)*(aim-aim_);
        if (matches_<3) ++matches_;
    }

private:
    static constexpr float kAngleGate=.05236f; // 3 deg, provisional gyro consistency test
    int32_t last_=-1, seen_=-1, bearingUs_=-1;
    int anchors_=0, directions_=0, matches_=0;
    float origin_=0, bias_=0, ratio_=0, yaw_=0, roll_=0, row_=0, aim_=0;
    bool lost_=false;
};
} // namespace grid_study
