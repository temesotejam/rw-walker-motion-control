#pragma once

#include <cmath>
#include <cstdint>

namespace whole_body {

// Both values are logged at the precision consumed by the control law.
// A missing speed means the 600 ms window does not have continuous coverage.
struct Motion {
    float hip_mm_s = NAN, pitch_ahead_rad = NAN;
};

class Observer {
    struct Attitude { int32_t us; float roll, rate, yaw_left, pitch; };
    struct Pose { Attitude body; float left, right; };
    struct Point { float x, y, z; };
    struct Sample { int32_t us; float distance; };
    static constexpr unsigned historySize = 32, windowSize = 128;
    static constexpr int32_t maxGapUs = 75000, maxAgeUs = 110000, windowUs = 600000;
    Attitude history_[historySize];
    Sample window_[windowSize];
    unsigned next_ = 0, count_ = 0, first_ = 0, samples_ = 0;
    Pose previous_{};
    int32_t capture_ = -1, lastPose_ = -1;
    float pitchZero_ = NAN, pitchRate_ = 0.f, leftZero_ = NAN, rightZero_ = NAN;
    float speed_ = NAN;

    static float bound(float x, float low, float high) { return std::fmax(low, std::fmin(x, high)); }

    // Lowest material point on the CAD sole. X is right, Y is rear, Z is up (mm).
    static Point sole(bool right, float sr, float cr, float sf, float cf) {
        const float cx = right ? 1.f : -1.f;
        const float x = cx + bound(150.f*sr/std::sqrt(sr*sr+cr*cr*cf*cf),
                                   right ? 5.f : -45.f, right ? 45.f : -5.f);
        return {x, sf >= 0.f ? -28.f : 27.f, 67.09089f-std::sqrt(22500.f-(x-cx)*(x-cx))};
    }

    static float increment(const Pose& a, const Pose& b, float dt) {
        const float r0 = a.body.roll, r1 = b.body.roll;
        const float sr0=std::sin(r0), cr0=std::cos(r0), sr1=std::sin(r1), cr1=std::cos(r1);
        const float phi = r1-.01745329252f, sp=std::sin(phi), cp=std::cos(phi);
        const float halfYaw=.5f*std::remainder(b.body.yaw_left-a.body.yaw_left,6.28318530718f);
        const float sy=std::sin(halfYaw), cy=std::cos(halfYaw);
        float dx[2], height[2], lateral[2];
        for (int side=0; side<2; ++side) {
            const float old = a.body.pitch-(side ? a.right : a.left);
            const float now = b.body.pitch-(side ? b.right : b.left);
            const float sa=std::sin(old), ca=std::cos(old), sb=std::sin(now), cb=std::cos(now);
            // Keep the same sole point in both poses when estimating hip displacement.
            const Point p=sole(side,sr0,cr0,sa,ca);
            const float x0=cr0*p.x+sr0*(sa*p.y+ca*p.z), x1=cr1*p.x+sr1*(sb*p.y+cb*p.z);
            dx[side]=cy*((cb-ca)*p.y-(sb-sa)*p.z)-sy*(x1+x0);
            const Point loaded=sole(side,sp,cp,sb,cb);
            const float z=cb*loaded.z+sb*loaded.y;
            lateral[side]=cp*loaded.x+sp*z;
            height[side]=-sp*loaded.x+cp*z;
        }
        const float span=lateral[1]-lateral[0];
        if (!(span>1.f)) return NAN;
        const float centre=(37.17424f*sp-.5f*(lateral[0]+lateral[1]))/span;
        // Same fit as roll_stride_physics.support_share on simulated reactions during recorded
        // IMU motion. Share = intercept + normalized COM offset + height difference (mm)
        // + sole closing speed (mm/s) - inertial roll moment / (weight * sole spacing).
        // The roll inertia is kg m². The real walker has no force sensor.
        const float inertia=.42857143f*(.004f-.1997f*.120f*.120f);
        const float share=bound(.28107527f+1.19235023f*centre+.13548387f*(height[0]-height[1])
            +.05335177f*span*b.body.rate-inertia*(b.body.rate-a.body.rate)/(dt*.1997f*9.80665f*span*.001f),0,1);
        return (1.f-share)*dx[0]+share*dx[1];
    }

    void addPose(int32_t us, const Pose& pose) {
        const int32_t gap=us-lastPose_;
        const float delta=lastPose_>=0 && gap>0 && gap<=maxGapUs ? increment(previous_,pose,gap*1e-6f) : NAN;
        previous_=pose; lastPose_=us; speed_=NAN;
        if (!std::isfinite(delta)) { first_=0; samples_=1; window_[0]={us,0.f}; return; }
        if (samples_==windowSize) { first_=(first_+1)%windowSize; --samples_; }
        const float distance = window_[(first_+samples_-1)%windowSize].distance+delta;
        window_[(first_+samples_)%windowSize]={us,distance}; ++samples_;
        const int32_t cutoff=us-windowUs;
        while (samples_>2 && window_[(first_+1)%windowSize].us<=cutoff) {
            first_=(first_+1)%windowSize; --samples_;
        }
        const Sample& a=window_[first_];
        const Sample& b=window_[(first_+1)%windowSize];
        if (a.us<=cutoff && cutoff<=b.us) {
            const float atCut=a.distance+(b.distance-a.distance)*(cutoff-a.us)/(b.us-a.us);
            speed_=(distance-atCut)/.6f;
        }
    }

public:
#if GRID_LINE_TRIAL
    // The floor needs the absolute forward pitch at exposure. Body energy
    // and foot motion keep their existing launch-relative pitch reference.
    float yawRightAt(int32_t us, float* roll=nullptr, float* pitchForward=nullptr) const {
        if (roll) *roll=NAN;
        if (pitchForward) *pitchForward=NAN;
        for (unsigned i=1; i<=count_; ++i) {
            const auto& p=history_[(next_+historySize-i)%historySize];
            if (p.us>us) continue;
            if (us-p.us>10000) return NAN;
            if (roll) *roll=p.roll;
            if (pitchForward) *pitchForward=p.pitch+pitchZero_;
            return -p.yaw_left;
        }
        return NAN;
    }
#endif
    void reset(float pitchForwardRad, float alignedLeftRad, float alignedRightRad) {
        next_=count_=first_=samples_=0; capture_=lastPose_=-1;
        pitchZero_=pitchForwardRad; leftZero_=alignedLeftRad; rightZero_=alignedRightRad;
        pitchRate_=0.f; speed_=NAN;
    }

    void attitude(int32_t us, float roll, float rate, float yawLeft, float pitchForward) {
        if (!std::isfinite(roll) || !std::isfinite(rate) || !std::isfinite(yawLeft) || !std::isfinite(pitchForward)) return;
        if (!std::isfinite(pitchZero_)) pitchZero_=pitchForward;
        const float pitch=pitchForward-pitchZero_;
        if (count_) {
            const auto& prev=history_[(next_+historySize-1)%historySize];
            const int32_t gap=us-prev.us;
            if (gap<=0) return;
            const float dt=gap*1.e-6f;
            pitchRate_=gap<=25000 ? pitchRate_+(pitch-prev.pitch-dt*pitchRate_)/(.060f+dt) : 0.f;
        }
        history_[next_]={us,roll,rate,yawLeft,pitch};
        next_=(next_+1)%historySize; if (count_<historySize) ++count_;
    }

    void feet(int32_t us, float left, float right) {
        if (us<=capture_ || !std::isfinite(left) || !std::isfinite(right)) return;
        if (!std::isfinite(leftZero_) || !std::isfinite(rightZero_)) { leftZero_=left; rightZero_=right; }
        left-=leftZero_; right-=rightZero_;
        capture_=us;
        for (unsigned i=1; i<=count_; ++i) {
            const auto& pose=history_[(next_+historySize-i)%historySize];
            if (pose.us>us) continue;
            if (us-pose.us<=25000) addPose(us,Pose{pose,left,right});
            break;
        }
    }

    Motion motion(int32_t now) const {
        Motion m;
        if (count_) {
            const auto& a=history_[(next_+historySize-1)%historySize];
            if (now>=a.us && now-a.us<=25000) m.pitch_ahead_rad=a.pitch+.10f*pitchRate_;
        }
        if (lastPose_>=0 && now>=lastPose_ && now-lastPose_<=maxAgeUs) m.hip_mm_s=speed_;
        return m;
    }
};
} // namespace whole_body
