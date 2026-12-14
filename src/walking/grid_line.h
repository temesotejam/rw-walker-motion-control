#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <atomic>

namespace grid_line {
// 320x240 logical frame. Forward is decreasing X, right is decreasing Y.
// At X=128 the mat's continuous lines are ~32 pixels apart. Dotted half-lines
// do not span the view. Values are image observations, not measured distances.
struct View {
    float y=0, slope=0, period=0;
    static constexpr uint8_t Black=0x80; // period stores mean band width in pixels
    uint8_t mask=0; // grid bits 0..6 or a single Black band
    bool valid() const { return mask==Black ? period>=6 && period<=28 : mask && mask<Black && period>=24 && period<=42; }
};

// Bind the grid to its own camera exposure, even when the feet have advanced.
struct Observation {
    View view;
    uint64_t frame_us=0;
    uint32_t sequence=0, processing_us=0;
    uint16_t run_id=0;
};
// Normally alternate frames at ~48 Hz. Leave margin for delivery and
// processing inside the guide's 110 ms age limit if an image is dropped.
constexpr uint32_t kGridIntervalUs=36000;
constexpr int32_t kFreshUs=110000;
// Below a nominal half swing (425 ms). Only the stripe identity survives
// a short gap. Its steering command always expires at kFreshUs.
constexpr int32_t kIdentityUs=400000;

// These are the only samples needed from a 320-pixel row, for either path.
template<int Origin, int Length>
inline void sampleRows(uint8_t (&out)[15][Length],const uint8_t* raw,
                       int rowOrigin,int first,int end) {
    for (int y=first;y<end;++y) {
        const uint8_t* p=raw+320*(y+rowOrigin)+44;
        for (int i=0;i<15;++i,p+=12)
            out[i][y+Origin]=uint8_t((p[-1]+2*p[0]+p[1]+2)>>2);
    }
}
struct Samples { uint8_t column[15][220]; };

// One camera-task owner. The slower ridge and line tests use only owned bytes.
class Detector {
    static constexpr int N=15, H=240;
    // The farthest query is 10 columns from the seed: 10 * 12 * .5 = 60 px.
    // Seeds are rows 26..211. The zero margins cover -34..271 without a
    // bounds test on every vote. No camera pixels are read in the margins.
    static constexpr int Pad=36;
    uint8_t column_[N][H+2*Pad]={};
    struct Offsets {
        int8_t delta[41][21];
        Offsets() {
            // Same integer division and tie order as grid45a.
            for (int j=-20;j<=20;++j) for (int dx=-10;dx<=10;++dx)
                delta[j+20][dx+10]=int8_t((j*dx*3+505)/10-50);
        }
    };
    struct Line { float y, m; int score; };
    static int x(int i) { return (i-7)*12; }
    static int roundPixel(float v) { return int(v+.5f); }

    // Each byte becomes the offset to a nearby bright ridge, encoded as 1..5.
    // The other bits distinguish strong and weak evidence.
    void ridges(int i) {
        auto a=column_[i]+Pad;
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
        std::memcpy(a,out,H);
    }

    Line fit(int seed, int row, int margin) const {
        static const Offsets offsets;
        int best=0;
        int index=0;
        for (int j=margin;j<41-margin;++j) {
            const int8_t* offset=offsets.delta[j]+10-seed;
            int score=0;
#if defined(__GNUC__) && __GNUC__ >= 8
#pragma GCC unroll 15
#endif
            for (int i=0;i<N;++i) score+=column_[i][Pad+row+offset[i]]>>3;
            if (score>best) { best=score; index=j; }
        }
        if (best<49) return {};
        float slope=(index-20)*.025f;
        const float intercept=row-slope*x(seed);
        int count=0, sx=0, sy=0, sxx=0, sxy=0, score=0;
        for (int i=0;i<N;++i) {
            const int xx=x(i), y=roundPixel(intercept+slope*xx);
            const uint8_t ridge=column_[i][Pad+y];
            if (!ridge) continue;
            const int yy=y+(ridge&7)-3;
            ++count; sx+=xx; sy+=yy; sxx+=xx*xx; sxy+=xx*yy;
            score+=ridge>>3;
        }
        if (count<9 || count*sxx-sx*sx<90000) return {};
        slope=float(count*sxy-sx*sy)/(count*sxx-sx*sx);
        return {(sy-slope*sx)/count,slope,score};
    }

public:
    void capture(const uint8_t* raw, int rowOrigin) {
        sampleRows<Pad>(column_,raw,rowOrigin,10,230);
    }
    void capture(const Samples& staged) {
        for (int i=0;i<N;++i)
            std::memcpy(column_[i]+Pad+10,staged.column[i],220);
    }

    // A single 4 mm dark band on light paper. Each column must have two
    // bright shoulders. Parallel dark stripes and clipped edges do not vote.
    View blackBand() const {
        int mid[N]={}, width[N]={};
        for (int i=0;i<N;++i) {
            const auto* p=column_[i]+Pad;
            int paper=0;
            for(int y=10;y<230;++y) if(p[y]>paper)paper=p[y];
            if (paper<80) continue;
            const int cut=paper*5/8;
            for (int y=10;y<230;) {
                if (p[y]>cut) {++y;continue;}
                const int first=y;
                while (y<230 && p[y]<=cut) ++y;
                const int w=y-first;
                if (first<14 || y>226 || w<6 || w>28) continue;
                const int lo=(p[first-3]+p[first-4])/2, hi=(p[y+2]+p[y+3])/2;
                const int center=(first+y-1)/2;
                const int ink=(p[center-1]+p[center]+p[center+1])/3;
                if (lo-ink<45 || hi-ink<45 || std::abs(lo-hi)>60 || ink*2>paper) continue;
                if (mid[i]) { mid[i]=0; break; }
                mid[i]=first+y-1; // twice the centre in image pixels
                width[i]=w;
            }
        }
        // One least-squares line, then require agreement across the image.
        int count=0,sx=0,sy=0,sxx=0,sxy=0,sw=0;
        for(int i=0;i<N;++i) if(mid[i]) {
            int dx=x(i); ++count; sx+=dx; sy+=mid[i]; sxx+=dx*dx; sxy+=dx*mid[i]; sw+=width[i];
        }
        const int det=count*sxx-sx*sx;
        if(count<7 || det<27000) return {};
        const float slope=.5f*(count*sxy-sx*sy)/det;
        const float y=(.5f*sy-slope*sx)/count;
        if (y<12 || y>227 || std::fabs(slope)>1.5f) return {};
        for(int i=0;i<N;++i) if(mid[i] &&
            (std::fabs(.5f*mid[i]-y-slope*x(i))>2.5f ||
             std::abs(count*width[i]-sw)>count*6)) return {};
        View band;
        band.y=y; band.slope=slope; band.period=float(sw)/count; band.mask=View::Black;
        return band;
    }

    // Align existing columns to the estimated slope. The final slope
    // still comes from measured ridges, in original camera coordinates.
    View measure(float yaw=NAN) {
        const bool guided=std::isfinite(yaw);
        if (guided && std::fabs(yaw)>.75f) return {}; // avoid the transverse family
        const float slope=guided ? -std::tan(yaw)/.636f : 0;
        if (guided) {
            for (int i=0;i<N;++i) {
                const int shift=int(std::round(slope*x(i)));
                auto* a=column_[i]+Pad+10;
                if (shift>0) {
                    std::memmove(a,a+shift,220-shift);
                    std::memset(a+220-shift,0,shift);
                } else if (shift<0) {
                    std::memmove(a-shift,a,220+shift);
                    std::memset(a,0,-shift);
                }
            }
        }
        for (int i=0;i<N;++i) ridges(i);
        Line lines[12]={};
        int n=0;
        for (int seed=4;seed<=10;seed+=3) {
            int candidates=0;
            for (int y=26;y<=211 && candidates<18;++y) {
                if ((column_[seed][y+Pad]&7)!=3) continue;
                ++candidates;
                const Line a=fit(seed,y,guided ? 9 : 0);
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
        if (result.valid()) result.slope+=slope;
        return result;
    }
};

// A single nonblocking slot. Only the HAL producer extends a prefix. It
// never keeps the camera buffer. A delayed consumer must match the timestamp
// or skip the grid. No callbacks run on the control task.
class Staging {
    enum State : unsigned { Empty, Writing, Ready, Reading };
    std::atomic<unsigned> state_{Empty};
    std::atomic<unsigned> interval_{kGridIntervalUs};
    Samples samples_;
    uint64_t stamp_=0;
    int next_=10;
    uint32_t copy_us_=0;
public:
    // Decimate to three sensor periods while walking, four if already late.
    void prioritizeFeet(bool walking, uint64_t age) {
        interval_.store(walking ? (age>40000 ? 76000u : 56000u) : kGridIntervalUs,
                        std::memory_order_relaxed);
    }
    // HAL producer only. A partial DMA frame never defers a new attempt.
    // Keep a complete set of columns through the intervening foot frames.
    template<class Clock>
    void offerScheduled(const uint8_t* raw,int rows,int origin,uint64_t stamp,Clock clock) {
        if (stamp<stamp_) return;
        const unsigned interval=interval_.load(std::memory_order_relaxed);
        if (next_==230 && stamp-stamp_<interval) {
            if (interval!=kGridIntervalUs) return; // no catch-up copy during a walk
            // The driver may discard a completed image before delivery.
            // If its slot is still unclaimed late in the next frame, retry
            // on that new exposure rather than skipping another image.
            if (stamp==stamp_ || rows-origin<190 || !pending()) return;
        }
        offer(raw,rows,origin,stamp,clock);
    }
    template<class Clock>
    void offer(const uint8_t* raw,int completedRows,int origin,uint64_t stamp,Clock clock) {
        int end=completedRows-origin;
        if (end>230) end=230;
        if (!raw || !stamp || end<=10 || stamp<stamp_) return;
        if (stamp!=stamp_) {
            unsigned state=state_.load(std::memory_order_acquire);
            // The next frame can start before the previous one is handed to
            // the observer. Give it the first quarter of this frame to take
            // the slot. A later offer includes all earlier rows of its frame.
            if (state==Ready && end<60) return;
            if (state==Reading || !state_.compare_exchange_strong(state,Writing)) return;
            stamp_=stamp;
            next_=10;
            copy_us_=0;
        }
        if (end<=next_) return;
        const uint32_t begin=clock();
        sampleRows<-10>(samples_.column,raw,origin,next_,end);
        copy_us_+=uint32_t(clock()-begin);
        next_=end;
        if (end==230) state_.store(Ready,std::memory_order_release);
    }
    bool pending() const { return state_.load(std::memory_order_acquire)==Ready; }
    // One observer, no waiting. Only the staged columns are claimed.
    bool claim(uint64_t stamp) {
        unsigned ready=Ready;
        if (!state_.compare_exchange_strong(ready,Reading)) return false;
        if (stamp==stamp_) return true;
        state_.store(Ready,std::memory_order_release);
        return false;
    }
    void discard() { state_.store(Empty,std::memory_order_release); }
    void consume(Detector& detector,uint32_t& copy_us) {
        detector.capture(samples_);
        copy_us=copy_us_;
        discard();
    }
    bool take(uint64_t stamp,Detector& detector,uint32_t& copy_us) {
        if (!claim(stamp)) return false;
        consume(detector,copy_us);
        return true;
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
        const int32_t gap=last_<0 ? 0 : us-last_;
        if (gap>kIdentityUs || (last_<0 && us>500000)) { lost_=true; return; }
        if (gap>kFreshUs) invalidate();
        if (!v.valid() || !std::isfinite(v.y) || !std::isfinite(yaw)) { invalidate(); return; }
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
        // Reject midpoints at start. Across a gap accept only a quarter
        // pitch around the gyro prediction and require three fresh matches.
        const float gate=last_<0 ? .45f : (gap>kFreshUs ? .25f : .38f);
        if (distance>v.period*gate || std::fabs(selected-centre)>103) {
            invalidate(); return;
        }
        // 10 mm main squares. Pursuit point at the intersection of the
        // forward row and the selected stripe. Add the camera-time heading
        // once, so the normal gyro loop also covers the delivery delay.
        const float aim=yaw+limit((centre-selected)/(6.5f*v.period),.45f);
        target_=good_==0?aim:target_+.22f*(aim-target_);
        last_=us; heading_=yaw; row_=selected; size_=v.period;
        if (good_<3) ++good_;
    }
    void invalidate() { good_=0; }
    bool fresh(int32_t now) const { return locked() && now>=last_ && now-last_<=kFreshUs; }
    float reference(int32_t now) const { return fresh(now) ? limit(target_,.26f) : 0.f; }
    bool locked() const { return good_>=3 && !lost_; }
    float row() const { return row_; }
};
} // namespace grid_line
