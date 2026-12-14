#pragma once
#include "grid_line.h"
#include "step_energy_policy.h"

// One live guide and one comparison policy. Exposure times and right-positive
// gyro angles are relative to the start of the run. No external camera inputs.
namespace grid_study {
// Appended only to revision 3 grid decisions. Keep the original 160 bytes
// verbatim. Sequence, receipt and result refer to a new grid only.
enum Result : uint8_t { NoUpdate, Late, InvalidView, NoAttitude, OutOfOrder,
                        NoAnchor, Inconsistent, Lost, Timeout, Ambiguous, NoMatch, Match };
enum Flag : uint8_t { Evaluated=1, Valid=2, Used=4, TorqueLimited=8, RpmLimited=16 };
struct Record {
    uint32_t sequence=0;
    int32_t receipt_us=-1;
    float reference_rad=NAN, matched_y_px=NAN;
    int16_t ma=0;
    uint16_t cost_us=0;
    uint8_t mode=0, flags=0;
    int8_t event=0;
    Result result=NoUpdate;
};
static_assert(sizeof(Record)==24,"grid comparison layout");
// Direction of a measured line in the floor plane. Differentiate the
// pinhole floor intersection along image tangent (1,slope) at x=128.
// The search hint is not used here. Assumes flat mat, 45 deg, f=425 px.
inline float floorDirection(const grid_line::View& v,float roll) {
    constexpr float c=.70710678f, u=(128.f-159.5f)/425.f;
    const float y=(v.y-119.5f)/425.f;
    const float nx=c*(y-(1.f+u)*v.slope);
    const float ny=std::cos(roll)-std::sin(roll)*c*(y+(1.f-u)*v.slope);
    return std::atan2(nx,ny);
}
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

    Result observe(int32_t us, const grid_line::View& v, float yaw, float roll) {
        if (us<0 || us<=seen_) return OutOfOrder;
        seen_=us;
        if (!v.valid() || !std::isfinite(v.y) || !std::isfinite(v.slope)) {
            invalidate(); return InvalidView;
        }
        if (!std::isfinite(yaw) || !std::isfinite(roll)) { invalidate(); return NoAttitude; }

        // The first three consistent views set the initial line direction.
        const float residual=yaw-floorDirection(v,roll);
        const bool black=v.mask==grid_line::View::Black;
        // A unique band can be confirmed across one missed exposure. An
        // old steering command still expires at 110 ms in mode().
        const int continuity=black ? 180000 : grid_line::kFreshUs;
        if (black && std::fabs(residual)>.14f) {invalidate();return Inconsistent;}
        if (anchors_<3) {
            if (!black && us>500000) return NoAnchor;
            if (black && (!matches_ || us-last_>continuity)) anchors_=0;
            if (anchors_ && std::fabs(residual-origin_)>kAngleGate) { invalidate(); return Inconsistent; }
            origin_+=(residual-origin_)/float(++anchors_);
        }
        if (std::fabs(residual-origin_)>kAngleGate) { invalidate(); return Inconsistent; }
        if (anchors_==3) {
            if (bearingUs_<0 || us-bearingUs_>continuity) directions_=0;
            bias_+= (directions_ ? .22f : 1.f)*(residual-origin_-bias_);
            bearingUs_=us;
            if (directions_<2) ++directions_;
        }
        if (black) {
            // A unique stripe can be found again without tracking a grid
            // index. Project its centre at x=128 onto the flat floor (mm).
            constexpr float c=.70710678f, u=(128.f-159.5f)/425.f;
            const float y=(v.y-119.5f)/425.f, a=std::sin(roll), b=std::cos(roll);
            const float t=(89*b+1.9f*a)/(b*c*(1+u)-a*y);
            if (!std::isfinite(t) || t<75 || t>220) { invalidate(); return InvalidView; }
            const float right=-1.9f*b+89*a+t*(-b*y-a*c*(1+u));
            const float forward=t*c*(1-u)-16.5f;
            const float psi=yaw-bias_;
            const float offset=std::cos(psi)*right+std::sin(psi)*forward;
            if (last_<0 || us-last_>continuity) matches_=0;
            if (matches_ && std::fabs(offset-ratio_)>10.f) {invalidate();return Inconsistent;}
            ratio_=offset;
            const float target=bias_+grid_line::limit(offset/65.f,.45f);
            aim_+=(matches_ ? .22f : 1.f)*(target-aim_);
            last_=us; row_=v.y;
            if (matches_<3) ++matches_;
            return Match;
        }
        // Failure to identify the starting stripe never disables bearing.
        if (lost_) return Lost;
        const int32_t gap=last_<0 ? 0 : us-last_;
        if (gap>grid_line::kIdentityUs || (last_<0 && us>500000)) { lost_=true; return Timeout; }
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
        if (last_>=0 && 1.f-distance<=2.8f*std::fabs(dyaw)+.56f) { lost_=true; return Ambiguous; }
        const float gate=last_<0 ? .45f : (gap>grid_line::kFreshUs ? .25f : .38f);
        if (std::fabs(k)>3 || !(v.mask & (1u<<(3+int(k)))) || distance>gate ||
            std::fabs((centre+k)*v.period)>103.f) { matches_=0; return NoMatch; }
        ratio_=centre+k;
        row_=v.y+k*v.period;
        yaw_=yaw; roll_=roll; last_=us;
        const float aim=yaw+grid_line::limit(-ratio_/6.5f,.45f);
        aim_+= (matches_ ? .22f : 1.f)*(aim-aim_);
        if (matches_<3) ++matches_;
        return Match;
    }

private:
    static constexpr float kAngleGate=.05236f; // 3 deg, provisional gyro consistency test
    int32_t last_=-1, seen_=-1, bearingUs_=-1;
    int anchors_=0, directions_=0, matches_=0;
    float origin_=0, bias_=0, ratio_=0, yaw_=0, roll_=0, row_=0, aim_=0;
    bool lost_=false;
};

// Both policies use a single observation and the same reference. Only
// the normal live policy sends a command; comparison runs after submission.
class Steering {
    Guide guide_;
    step_energy::Policy policy_;
public:
    void begin(int sign, double left, double right) {
        guide_=Guide{};
        policy_.reset(sign);
        policy_.enableHeadingLead();
        policy_.setAlignedFeet(left,right);
    }

    void observe(Record& out, const grid_line::Observation& grid, uint64_t received,
                 uint64_t epoch, uint64_t now, const whole_body::Observer& history) {
        out.sequence=grid.sequence;
        if (received>=epoch && received<=now) out.receipt_us=int32_t(received-epoch);
        if (grid.frame_us<epoch || grid.frame_us>received || received>now ||
            now-grid.frame_us>grid_line::kFreshUs) {
            guide_.invalidate();
            out.result=Late;
            return;
        }
        const int32_t stamp=int32_t(grid.frame_us-epoch);
        float roll=NAN;
        const float yaw=history.yawRightAt(stamp,&roll);
        out.result=guide_.observe(stamp,grid.view,yaw,roll);
        if (out.result==Match) out.matched_y_px=guide_.row();
    }

    void reference(Record& out,step_energy::Policy& live,uint32_t now) const {
        out.mode=guide_.mode(now);
        if (out.mode) out.reference_rad=guide_.reference(now);
        live.setGridReference(out.reference_rad,out.mode!=Guide::Gyro);
    }

    void evaluate(Record& out, const step_energy::Sensors& sensors,
                  const whole_body::Motion& body, uint32_t now, bool enabled) {
        if (!enabled) return;
        policy_.setGridReference(out.reference_rad,out.mode!=Guide::Gyro);
        const auto d=policy_.step(sensors,body,now);
        out.flags=Evaluated;
        if (!d.valid || !std::isfinite(d.output_ma)) return;
        out.flags|=Valid;
        if (std::isfinite(d.grid_target_rad)) out.flags|=Used;
        if (d.torque_limited) out.flags|=TorqueLimited;
        if (d.rpm_limited) out.flags|=RpmLimited;
        out.ma=int16_t(std::lround(d.output_ma));
        out.event=d.event;
    }
};
} // namespace grid_study
