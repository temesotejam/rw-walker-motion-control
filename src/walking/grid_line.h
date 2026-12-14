#pragma once
#include <cmath>
#include <cstdint>

namespace grid_line {
// 320x240 logical frame. Forward is decreasing X, right is decreasing Y.
// At X=128 the mat's continuous lines are ~32 pixels apart. Dotted half-lines
// do not span the view. Values are image observations, not measured distances.
struct View {
    float y=0, slope=0, period=0;
    uint8_t mask=0; // bits 0..6: observed lines -3..+3 about y
    bool valid() const { return mask && period>=24 && period<=42; }
};

// One camera-task owner. Stage sparse columns before returning the frame;
// the slower ridge and line tests use only owned bytes.
class Detector {
    static constexpr int N=15, H=240;
    uint8_t column_[N][H];
    struct Line { float y, m; int score; };
    static int x(int i) { return (i-7)*12; }
    static int roundPixel(float v) { return int(v+.5f); }

    // Each byte becomes the offset to a nearby bright ridge, encoded as 1..5.
    // The other bits distinguish strong and weak evidence.
    void ridges(int i) {
        auto a=column_[i];
        uint8_t out[H]={};
        for (int y=14;y<226;++y) {
            if (a[y]<a[y-1] || a[y]<=a[y+1]) continue;
            const int l=a[y-3]+a[y-4], r=a[y+3]+a[y+4];
            const int d=2*a[y]-(l>r?l:r);
            if (d<44) continue;
            for (int k=-2;k<=2;++k) {
                const int w=(d>=86?8:5)-(k<0?-k:k);
                if ((out[y+k]>>3)<w) out[y+k]=uint8_t((w<<3)+3-k);
            }
        }
        for (int j=0;j<H;++j) a[j]=out[j];
    }

    Line fit(int seed, int row) const {
        int best=0;
        float intercept=0, slope=0;
        for (int j=-20;j<=20;++j) {
            // 0.025 px/px slopes. Fixed-point votes keep the cost bounded.
            int score=0;
            for (int i=0;i<N;++i) {
                const int y=row+(j*(i-seed)*3+505)/10-50;
                if (y>=0 && y<H) score+=column_[i][y]>>3;
            }
            if (score>best) {
                best=score; slope=j*.025f; intercept=row-slope*x(seed);
            }
        }
        if (best<49) return {};
        int count=0, sx=0, sy=0, sxx=0, sxy=0, score=0;
        for (int i=0;i<N;++i) {
            const int xx=x(i), y=roundPixel(intercept+slope*xx);
            if (y<0 || y>=H || !column_[i][y]) continue;
            const int yy=y+(column_[i][y]&7)-3;
            ++count; sx+=xx; sy+=yy; sxx+=xx*xx; sxy+=xx*yy;
            score+=column_[i][y]>>3;
        }
        if (count<9 || count*sxx-sx*sx<90000) return {};
        slope=float(count*sxy-sx*sy)/(count*sxx-sx*sx);
        return {(sy-slope*sx)/count,slope,score};
    }

public:
    void capture(const uint8_t* raw, int rowOrigin) {
        for (int y=10;y<230;++y) {
            const uint8_t* p=raw+320*(y+rowOrigin)+44;
            for (int i=0;i<N;++i,p+=12)
                column_[i][y]=uint8_t((p[-1]+2*p[0]+p[1]+2)>>2);
        }
    }

    View measure() {
        for (int i=0;i<N;++i) ridges(i);
        Line lines[12]={};
        int n=0;
        for (int seed=4;seed<=10;seed+=3) {
            int candidates=0;
            for (int y=26;y<=211 && candidates<18;++y) {
                if ((column_[seed][y]&7)!=3) continue;
                ++candidates;
                const Line a=fit(seed,y);
                if (!a.score) continue;
                int k=0;
                while (k<n && std::fabs(a.y-lines[k].y)>5) ++k;
                if (k==n) { if (n>=12) continue; ++n; }
                if (lines[k].score<a.score) lines[k]=a;
            }
        }
        View result;
        float best=-1e5f;
        for (int i=0;i<n;++i) {
            const Line a=lines[i];
            if (std::fabs(a.y-113)>43) continue;
            float d=0; int adjacent=0;
            for (int j=0;j<n;++j) {
                const float dy=lines[j].y-a.y;
                if (std::fabs(dy)<24 || std::fabs(dy)>42 ||
                    std::fabs(lines[j].m-a.m-dy/450.f)>.047f) continue;
                d+=std::fabs(dy); ++adjacent;
            }
            if (!adjacent) continue;
            d/=adjacent;
            int count=0,score=0;
            uint8_t mask=0;
            for (int j=0;j<n;++j) {
                const float dy=lines[j].y-a.y;
                const int k=roundPixel(dy/d+3)-3;
                if (k<-3 || k>3 || std::fabs(dy-k*d)>4 ||
                    std::fabs(lines[j].m-a.m-dy/450.f)>.047f) continue;
                if (mask & (1u<<(k+3))) continue;
                mask |= 1u<<(k+3);
                ++count; score+=lines[j].score;
            }
            // A line plus at least two parallel neighbours identifies the grid.
            const float merit=score-3*std::fabs(a.y-113);
            if (count>=3 && merit>best) {
                best=merit; result.y=a.y; result.slope=a.m; result.period=d; result.mask=mask;
            }
        }
        return result;
    }
};

inline float limit(float v,float hi) { return v<-hi?-hi:(v>hi?hi:v); }

// A rightward target is positive. Track one physically observed stripe.
// A missing centre stripe cannot be replaced by an inferred neighbour.
class Guide {
    int32_t last_=-1, seen_=-1;
    float target_=0, heading_=0, row_=0, size_=0;
    unsigned good_=0;
    bool lost_=false;
public:
    void observe(int32_t us,const View& v,float yaw) {
        if (us<0 || us<=seen_ || lost_) return;
        seen_=us;
        if ((last_>=0 && us-last_>150000) || (last_<0 && us>500000)) { lost_=true; return; }
        if (!v.valid() || !std::isfinite(yaw)) { good_=0; return; }
        // Project the camera-time gyro change over ~65 mm to associate the
        // same stripe, even when a different grid line is now nearest.
        const float centre=113.f;
        const float prediction=last_<0?centre:centre+v.period*((row_-centre)/size_+6.5f*(yaw-heading_));
        float distance=1e6f, selected=0;
        for (int k=-3;k<=3;++k) if (v.mask&(1u<<(k+3))) {
            const float y=v.y+k*v.period;
            const float error=std::fabs(y-prediction);
            if (error<distance) { distance=error; selected=y; }
        }
        if (distance>v.period*(last_<0?.51f:.38f) || std::fabs(selected-centre)>103) {
            good_=0; return;
        }
        // 10 mm main squares. Pursuit point at the intersection of the
        // forward row and the selected stripe. Add the camera-time heading
        // once, so the normal gyro loop also covers the delivery delay.
        const float aim=yaw+limit((centre-selected)/(6.5f*v.period),.45f);
        target_=last_<0?aim:target_+.22f*(aim-target_);
        last_=us; heading_=yaw; row_=selected; size_=v.period;
        if (good_<3) ++good_;
    }
    void invalidate() { good_=0; }
    bool fresh(int32_t now) const { return locked() && now>=last_ && now-last_<=110000; }
    float reference(int32_t now) const { return fresh(now) ? limit(target_,.26f) : 0.f; }
    bool locked() const { return good_>=3 && !lost_; }
    float row() const { return row_; }
};
} // namespace grid_line
