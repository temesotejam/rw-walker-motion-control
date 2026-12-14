// Exercise the firmware's sparse detector, gyro association and energy policy.
#define GRID_LINE_TRIAL 1
#include "walking/grid_line.h"
#include "walking/grid_shadow.h"
#include "step_energy_log.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <random>

namespace {
grid_line::Detector detector;
uint8_t raw[236*320];
const float rad=.01745329252f;

// Horizontal floor seen by a pinhole camera. The fixture generates intensities
// only at the sampled columns. No recorded walking image is assumed.
grid_line::View sample(float right, float yaw, float roll, float advance,
                       bool missing=false, bool single=false, bool keep=false) {
    std::memset(raw,110,sizeof(raw));
    const float a=std::sin(roll), b=std::cos(roll);
    const float c=std::cos(40.4f*rad), s=std::sin(40.4f*rad);
    const float cy=std::cos(yaw), sy=std::sin(yaw);
    for (int x=44; x<=212; x+=12) for (int y=10; y<230; ++y) {
        const float u=(x-159.5f)/425, v=(y-119.5f)/425;
        const float dz=-c-u*s;
        const float t=(89*b+1.9f*a)/(-a*v-b*dz);
        const float X=-1.9f*b+89*a+t*(-b*v+a*dz), F=t*(s-u*c)-16.5f;
        const float across=cy*X+sy*F-right, along=cy*F-sy*X+advance;
        const float w=std::fabs(single ? across : std::remainder(across,10.f));
        const bool dot=std::fabs(std::remainder(across+5,10.f))<.2f &&
                       std::fabs(std::remainder(along,1.7f))<.27f;
        const bool bar=std::fabs(std::remainder(along,10.f))<.16f;
        const float contrast=bar ? 125 : dot ? 80 : missing ? 0 : 125*std::exp(-14.f*w*w);
        for (int k=-1;k<=1;++k) raw[320*(y-2)+x+k]=uint8_t(110+contrast);
    }
    detector.capture(raw,-2);
    if (!keep) std::memset(raw,0,sizeof(raw)); // driver can overwrite it before detection
    return detector.measure();
}

void blackBandStudy() {
    using namespace grid_study;
    using namespace grid_line;
    auto band=[](int y,int w,bool twin=false,int paper=205,int ink=32) {
        Samples s{};
        for (auto& col:s.column) for(int j=0;j<220;++j) {
            bool dark=(j+10>=y-w/2 && j+10<y-w/2+w) ||
                      (twin && j+10>=165 && j+10<178);
            col[j]=uint8_t(dark?ink:paper);
        }
        detector.capture(s);
        return detector.blackBand();
    };
    assert(!band(110,0).valid() && !band(110,13,true).valid());
    assert(!band(110,45).valid() && !band(110,13,false,200,148).valid());
    assert(!band(10,13).valid() && !band(229,13).valid());
    const auto mid=band(113,13),left=band(137,13),right=band(89,13);
    assert(mid.mask==View::Black && mid.period==13 && mid.y==113);
    assert(band(113,9,false,115,21).valid() && band(113,18).valid());
    grid_study::Guide delayed;
    for(int i=0;i<4;++i) assert(delayed.observe(900000+i*80000,mid,0,0)==Match);
    assert(delayed.mode(1140000)==grid_study::Guide::Stripe);
    assert(delayed.mode(1250001)==grid_study::Guide::Gyro);
    assert(delayed.observe(1300000,mid,0,0)==Match);
    assert(delayed.mode(1300000)==grid_study::Guide::Stripe);
    assert(delayed.observe(1460000,right,0,0)==Match);
    assert(delayed.observe(1520000,left,0,0)==Inconsistent);
    // Keep gyro and line direction aligned as a lateral translation
    // changes the apparent image slope under perspective.
    for (const auto& v:{left,right}) {
        grid_study::Guide guide;
        for(int i=0;i<5;++i) {
            assert(guide.observe(i*60000,mid,0,0)==Match);
            if(i<3) assert(guide.mode(i*60000)==grid_study::Guide::Gyro);
        }
        assert(guide.mode(240000)==grid_study::Guide::Stripe);
        assert(guide.observe(300000,{},0,0)==InvalidView);
        assert(guide.mode(300000)==grid_study::Guide::Gyro);
        auto translated=v;
        translated.slope=(v.y-mid.y)/457.f;
        for(int i=0;i<3;++i) {
            const int now=840000+i*60000;
            assert(guide.observe(now,translated,0,0)==Match);
            assert((guide.mode(now)==grid_study::Guide::Stripe)==(i==2));
        }
        assert(guide.reference(960000)*(113-v.y)>0);
        assert(guide.mode(1070001)==grid_study::Guide::Gyro);
        assert(guide.observe(1080000,mid,.22f,0)==Inconsistent);
    }
    puts("black band: edges, contrast, initial anchor, loss, reacquisition, sign and expiry PASS");
}

void tracking() {
    for (int mode=0;mode<4;++mode) {
        grid_line::Guide guide;
        unsigned active=0;
        float max_error=0;
        for (int i=0;i<160;++i) {
            const float off=mode==1 ? 14.f*std::sin(i*.065f) : 0;
            const float yaw=mode>=2 ? (mode==2 ? 10 : 20)*rad*std::sin(i*.075f) : 0;
            const auto view=sample(off,yaw,10*rad*std::sin(i*.23f),i*.33f);
            const int us=i*30000;
            guide.observe(us,view,yaw);
            if (guide.fresh(us)) {
                ++active;
                const float expected=off-70*std::tan(yaw);
                const float error=std::fabs(10*(113-guide.row())/view.period-expected);
                max_error=std::fmax(max_error,error);
                assert(error<5); // half the distance to the next continuous line
                if (mode==0) assert(std::fabs(guide.reference(us))<.02f);
                if (mode==3) assert(std::fabs(guide.reference(us))<.06f);
            }
        }
        std::printf("mode %d active %u/160 max lateral error %.2f mm\n",mode,active,max_error);
        assert(active>=140);
    }
    assert(!sample(0,0,0,0,true).valid());  // only dotted lines and cross bars
    assert(!sample(0,0,0,0,false,true).valid());
}

void staging() {
    grid_line::Staging slot;
    uint32_t tick=UINT32_MAX-2, elapsed=0;
    const auto clock=[&](){ return tick++; };
    std::memset(raw,0,sizeof(raw));
    slot.offer(raw,132,-2,1,clock);
    assert(!slot.take(1,detector,elapsed));
    for (unsigned i=2;i<120;++i) {
        const auto expected=sample(3*std::sin(.1f*i),18*rad*std::sin(.3f*i),7*rad,i*.25f,false,false,true);
        // A new stamp cancels the partial first image. Repeated and
        // decreasing prefixes are inert.
        const int chunks[]={0,7,42,42,30,109,186,227};
        for (int end : chunks) {
            slot.offer(raw,end,-2,i,clock);
            assert(!slot.take(i,detector,elapsed));
        }
        slot.offer(raw,228,-2,i,clock);
        std::memset(raw,0,sizeof(raw));
        slot.offer(raw,236,-2,i,clock);
        slot.offer(raw,36,-2,i+1,clock); // next DMA has started before take
        assert(!slot.take(i-1,detector,elapsed));
        assert(slot.take(i,detector,elapsed) && elapsed==5);
        assert(!slot.take(i,detector,elapsed));
        const auto got=detector.measure();
        assert(expected.y==got.y && expected.slope==got.slope &&
               expected.period==got.period && expected.mask==got.mask);
    }
    // An abandoned slot must not block a fresh frame or mix their prefixes.
    slot.offer(raw,236,-2,121,clock);
    const auto expected=sample(2,0,0,0,false,false,true);
    assert(expected.valid());
    slot.offer(raw,40,-2,122,clock);
    slot.offer(raw,100,-2,122,clock);
    assert(!slot.take(121,detector,elapsed));
    slot.offer(raw,236,-2,122,clock);
    assert(slot.take(122,detector,elapsed));
    const auto got=detector.measure();
    assert(expected.y==got.y && expected.slope==got.slope &&
           expected.period==got.period && expected.mask==got.mask);

    // A long foot recognition may span the next two DMA completions.
    // Only the columns of the delivered frame are held, never its raw buffer.
    const auto first=sample(1,0,0,0,false,false,true);
    slot.offerScheduled(raw,236,-2,200000,clock);
    assert(slot.claim(200000));
    sample(-3,0,0,0,false,false,true);
    slot.offerScheduled(raw,236,-2,220000,clock);
    slot.offerScheduled(raw,236,-2,240000,clock);
    assert(!slot.pending());
    slot.consume(detector,elapsed);
    assert(detector.measure().y==first.y);
    slot.offerScheduled(raw,236,-2,260000,clock);
    assert(slot.claim(260000));
    slot.discard();
    assert(!slot.pending());
    slot.offerScheduled(raw,236,-2,300000,clock);
    assert(slot.take(300000,detector,elapsed));
}

void walkingPriority() {
    using namespace grid_line;
    Staging slot;
    auto timer=[](){return 0u;};
    uint32_t copy=0;
    for (int phase=0;phase<3;++phase) {
        const int frames=phase==2?2:phase+3;
        slot.prioritizeFeet(phase!=2,phase==1?45000:32000);
        for (int i=0;i<12;++i) {
            uint64_t stamp=1000000+phase*500000+i*20000;
            slot.offerScheduled(raw,236,-2,stamp,timer);
            assert(slot.take(stamp,detector,copy)==(i%frames==0));
        }
    }
    int seen=0, baseline=0, missing=0, wrong=0, total=0;
    for (int psi=-36;psi<=36;psi+=3)
    for (int tilt : {-12,0,12})
    for (int shift : {-3,0,3})
    for (int p=0;p<8;++p) {
        const float estimate=(psi+shift)*rad;
        const auto orig=sample(p*1.25f,psi*rad,tilt*rad,p*.75f,false,false,true);
        baseline+=orig.valid();
        detector.capture(raw,-2);
        const auto actual=detector.measure(estimate);
        if (actual.valid()) {
            ++seen;
            wrong+=std::fabs(grid_study::projectFloor(actual,tilt*rad,0.f).direction-psi*rad)>3*rad;
        }
        sample(p*1.25f,psi*rad,tilt*rad,p*.75f,true,false,true);
        detector.capture(raw,-2);
        missing+=detector.measure(estimate).valid();
        ++total;
    }
    std::printf("guided %d/%d baseline %d over3deg %d false %d\n",seen,total,baseline,wrong,missing);
    assert(seen>baseline && seen*10>=9*total && wrong*100<seen && missing*100<total);
    detector.capture(raw,-2);
    assert(!detector.measure(1.3f).valid());
}

void sparse() {
    // Skip the stale image if it was dropped by the camera driver.
    grid_line::Staging missed;
    uint32_t cost=0;
    const auto timer=[](){return uint32_t(0);};
    sample(1,0,0,0,false,false,true);
    missed.offerScheduled(raw,236,-2,100000,timer);
    const auto other=sample(-2,0,0,0,false,false,true);
    missed.offerScheduled(raw,130,-2,120000,timer);
    missed.offerScheduled(raw,236,-2,120000,timer);
    assert(!missed.take(100000,detector,cost));
    assert(missed.take(120000,detector,cost));
    assert(detector.measure().y==other.y);
    for (int interval : {20000,22000,25000,30000}) {
        grid_line::Staging slot;
        grid_line::Guide guide;
        uint32_t tick=0, copy=0;
        const auto clock=[&](){ return ++tick; };
        int taken=0,active=0;
        const uint64_t base=UINT32_MAX-90000ull;
        for (int i=0;i<180;++i) {
            const int us=i*interval;
            const float yaw=10*rad*std::sin(us*.0000025f);
            const auto expected=sample(0,yaw,8*rad*std::sin(us*.000007f),i*.22f,false,false,true);
            const uint64_t stamp=base+us;
            const bool due=i%((grid_line::kGridIntervalUs+interval-1)/interval)==0;
            const auto before=tick;
            slot.offerScheduled(raw,132,-2,stamp,clock);
            slot.offerScheduled(raw,236,-2,stamp,clock);
            assert(slot.pending()==due);
            assert(slot.take(stamp,detector,copy)==due);
            if (due) {
                const auto actual=detector.measure();
                assert(actual.mask==expected.mask && actual.y==expected.y);
                guide.observe(us,actual,yaw);
                ++taken;
            } else assert(before==tick); // skipped the pixel reads too
            if (guide.fresh(us+35000)) ++active;
        }
        assert(taken>=60 && taken<=90 && active>160);
        std::printf("%d us: %d/180 grid observations, %d active\n",interval,taken,active);
    }
}

void expiry() {
    const auto v=sample(3,0,0,0);
    grid_line::Guide g;
    g.observe(0,v,0);g.observe(0,v,0);g.observe(30000,v,0);
    assert(!g.locked());
    g.observe(60000,v,0);
    assert(g.reference(60000)>0 && g.reference(171000)==0);
    g.observe(90000,{},0);
    assert(!g.locked() && g.reference(90000)==0);
    for(int i=1;i<=3;++i) g.observe(90000+30000*i,v,0);
    assert(g.locked());
    for(int i=0;i<6;++i) g.observe(580001+30000*i,v,0);
    assert(!g.locked()); // no silent reassignment after an ambiguous gap
    g=grid_line::Guide{};
    for(int i=0;i<6;++i) g.observe(600000+30000*i,v,0);
    assert(!g.locked()); // no late acquisition
}

void recovery() {
    using namespace grid_line;
    const View start{113,0,32,62};
    Guide g;
    for (int us : {0,40000,80000}) g.observe(us,start,0);
    assert(g.fresh(190000) && !g.fresh(190001));
    // Gyro prediction moved the original stripe a full period. The line
    // now at the centre is its neighbour and must not be substituted.
    for (int us : {284000,324000,364000}) {
        g.observe(us,start,1.f/6.5f);
        assert(g.fresh(us)==(us==364000));
        assert(g.row()==145.f && std::fabs(g.reference(us))<1e-5f);
    }
    View absent=start;
    absent.mask &= ~(1u<<4);
    for (int us : {405000,445000,485000}) {
        g.observe(us,absent,1.f/6.5f);
        assert(!g.locked());
    }
    g.observe(550000,start,NAN);
    assert(!g.fresh(550000));
    // No acquisition on a midpoint even if it persists.
    Guide ambiguous;
    for(int i=0;i<8;++i) ambiguous.observe(i*40000,{129,0,32,62},0);
    assert(!ambiguous.locked());
    // At the initial observed 204 ms gap, do not permanently latch loss.
    Guide startup;
    startup.observe(16000,{118,0,32,62},0);
    startup.observe(220000,{152,0,32,62},0);
    startup.observe(260000,{120,0,32,62},0);
    startup.observe(260000,{120,0,32,62},0);
    assert(!startup.locked());
    startup.observe(301000,{120,0,32,62},0);
    assert(startup.fresh(301000) && startup.reference(301000)<0);
    // A >1/4 pitch innovation after loss cannot pull the anchor along.
    for (int us : {510000,550000,590000}) startup.observe(us,{130,0,32,62},0);
    assert(!startup.locked() && startup.row()==120);
    for(int i=0;i<3;++i) startup.observe(701001+40000*i,{120,0,32,62},0);
    assert(!startup.locked());
}

void projectedGaps() {
    // Known original stripe on a plane. Move the camera enough to bring
    // its neighbour closer to centre, keeping lateral drift below 2 mm.
    unsigned recovered=0, bad=0;
    float worst=0.f;
    for(int gap : {160000,204000,300000,390000})
    for(int yaw : {-12,-8,-4,0,4,8,12})
    for(int roll : {-10,0,10})
    for(int offset : {-2,0,2}) {
        grid_line::Guide g;
        for(int j=0;j<3;++j) g.observe(j*40000,sample(0,0,0,0),0);
        assert(g.locked());
        for (int j=0;j<4;++j) {
            const auto v=sample(offset,yaw*rad,roll*rad,3.f+.4f*j);
            const int t=80000+gap+40000*j;
            g.observe(t,v,yaw*rad);
            if(j<2)assert(!g.fresh(t+40000));
            if(j==3 && g.fresh(t+40000)) {
                ++recovered;
                const float expected=offset-70*std::tan(yaw*rad);
                const float error=std::fabs(10*(113-g.row())/v.period-expected);
                if(error>=5)++bad;
                worst=std::fmax(worst,error);
            }
        }
    }
    std::printf("planar camera gaps: %u/252 recovered, %u errors >=5 mm, max %.2f mm\n",recovered,bad,worst);
    assert(recovered>120 && !bad);
}

float stripeError(float row, float angle, float tilt, float offset) {
    const float u=(128-159.5f)/425, v=(row-119.5f)/425;
    const float b=std::cos(tilt),h=std::sin(tilt),z=-std::cos(40.4f*rad)-u*std::sin(40.4f*rad);
    const float ray=(89*b+1.9f*h)/(-h*v-b*z);
    const float x=-1.9f*b+89*h+ray*(-b*v+h*z);
    const float f=ray*(std::sin(40.4f*rad)-u*std::cos(40.4f*rad))-16.5f;
    return std::fabs(std::cos(angle)*x+std::sin(angle)*f-offset);
}

void randomGuidance() {
    std::mt19937 rng(171430);
    auto noise=[&](float limit){return limit*std::uniform_real_distribution<float>(-1,1)(rng);};
    int total=0,tracked[2]={},wrong[2]={},direction=0;
    for (int i=0;i<3600;++i) {
        grid_study::Guide study;
        grid_line::Guide baseline;
        const float start=noise(2.5f),yaw=noise(12)*rad,roll=noise(11)*rad,arm=noise(27);
        const float slip=noise(4.f);
        const int gap=int(245000+noise(125000));
        const float offset=start+slip-arm*std::sin(yaw)-150.f*(roll-std::sin(roll));
        const float measured=yaw+noise(.55f)*rad;
        for (int j=0;j<4;++j) {
            auto v=sample(start,0,0,float(j));
            v.y+=noise(.9f); v.slope+=noise(.01f);
            study.observe(j*40000,v,0,0);
            baseline.observe(j*40000,v,0);
        }
        if (study.mode(120000)!=grid_study::Guide::Stripe || !baseline.fresh(120000)) continue;
        ++total;
        for (int j=0;j<4;++j) {
            auto v=sample(offset,yaw,roll,4.f+.4f*j);
            v.y+=noise(.9f); v.slope+=noise(.01f);
            const int t=120000+gap+40000*j;
            study.observe(t,v,measured,roll+noise(1)*rad);
            baseline.observe(t,v,measured);
        }
        const int us=120000+gap+160000;
        direction+=study.mode(us)==grid_study::Guide::Bearing;
        for (int j=0;j<2;++j) {
            if (j ? study.mode(us)!=grid_study::Guide::Stripe : !baseline.fresh(us)) continue;
            ++tracked[j];
            const float row=j ? study.row() : baseline.row();
            if (stripeError(row,yaw,roll,offset)>=5) ++wrong[j];
        }
    }
    std::printf("PC random %d: baseline %d wrong %d, study %d wrong %d bearing %d\n",
                total,tracked[0],wrong[0],tracked[1],wrong[1],direction);
    assert(total>=3500 && tracked[1]>900 && direction>1500 && wrong[1]<wrong[0]);
}

// This observer has no path to the driver.
void compareGuidance() {
    using Study = grid_study::Guide;
    using grid_line::View;
    const View centred{113,0,32,62};
    Study steady;
    for (int t : {0,40000,80000,120000}) steady.observe(t,centred,0,0);
    assert(steady.mode(120000)==Study::Stripe);
    assert(steady.mode(230000)==Study::Stripe && steady.mode(230001)==Study::Gyro);
    steady.observe(160000,{},0,0);
    assert(steady.mode(160000)==Study::Gyro);
    // The camera returns half a pitch from the prediction after two
    // missing images. Both alternatives remain possible. Direction survives.
    const float yaw=.132f;
    const float y=113+32*(6.5f*yaw-.5f);
    // An independently chosen line with the same initial direction.
    // Invert the flat-floor tangent at the new camera roll.
    const float a=-.05f, c=.70710678f, u=(128.f-159.5f)/425.f, vy=(y-119.5f)/425.f;
    const float tangent=std::tan(yaw+std::atan(c*(113-119.5f)/425));
    const float slope=(c*vy-tangent*(std::cos(a)-std::sin(a)*c*vy))/
                      (c*(1+u)-tangent*std::sin(a)*c*(1-u));
    const View both{y,slope,32,62};
    for (int t : {240000,280000,320000,360000}) steady.observe(t,both,yaw,-.05f);
    assert(steady.mode(360000)==Study::Bearing);
    assert(std::fabs(steady.reference(360000))<1.e-5f);
    steady.observe(400000,{113,NAN,32,62},yaw,0);
    assert(steady.mode(400000)==Study::Gyro);
    steady.observe(440000,centred,0,0);
    steady.observe(440000,centred,0,0);
    assert(steady.mode(440000)==Study::Gyro);
    steady.observe(480000,centred,0,0);
    assert(steady.mode(480000)==Study::Bearing);
    steady.observe(520000,centred,.2f,0);
    assert(steady.mode(520000)==Study::Gyro);
    Study late;
    for (int t : {510000,550000,590000,630000}) late.observe(t,centred,0,0);
    assert(late.mode(630000)==Study::Gyro);
    Study heading;
    for (int t : {0,40000,80000,120000}) heading.observe(t,centred,0,0);
    // After a long gap only orientation remains. A positive gyro bias
    // should reduce rightward course error by the same amount.
    for (int t : {600000,640000,680000}) heading.observe(t,centred,.015f,0);
    assert(heading.mode(680000)==Study::Bearing);
    assert(std::fabs(heading.reference(680000)-.015f)<1.e-5f);
    assert(heading.reference(790001)==0.f);

    int identified=0, wrong=0, bearing=0, gyro=0, total=0;
    for (int pivot : {-28,0,27})
    for (int gap : {120000,200000,300000,380000})
    for (int psi=-12;psi<=12;psi+=2)
    for (int tilt : {-10,0,10})
    for (int slip : {-4,-3,-2,0,2,3,4}) {
        Study guide;
        const float a=psi*rad, r=tilt*rad;
        const float off=slip-pivot*std::sin(a)-150.f*(r-std::sin(r));
        for (int j=0;j<3;++j) guide.observe(j*40000,sample(0,0,0,float(j)),0,0);
        for (int j=0;j<4;++j)
            guide.observe(80000+gap+j*40000,sample(off,a,r,3.f+.4f*j),a,r);
        ++total;
        const auto mode=guide.mode(80000+gap+160000);
        if (mode==Study::Gyro) { ++gyro; continue; }
        if (mode==Study::Bearing) { ++bearing; continue; }
        ++identified;
        // Intersect the chosen ray with the simulated floor independently
        // of the linear predictor. A 5 mm error reaches half the grid pitch.
        if (stripeError(guide.row(),a,r,off)>=5) ++wrong;
    }
    std::printf("PC direction study %d: stripe %d wrong %d bearing %d gyro %d\n",
                total,identified,wrong,bearing,gyro);
    assert(total==3276 && identified>500 && bearing>1400 && !wrong);
}

// Independent check: start with two points in the world. Move them into
// the camera coordinate system and only then form an image observation.
void floorPose() {
    using namespace grid_study;
    using View=grid_line::View;
    int seen=0;
    float worst=0, withoutPitch=0;
    for (int rd : {-12,-6,0,6,12}) for (int pd : {-6,-3,0,3,6})
    for (int yd : {-10,-5,0,5,10}) for (float X : {-10.f,0.f,10.f}) {
        const double r=rd*rad, p=pd*rad, h=yd*rad;
        struct Pixel { double x,y; };
        auto image=[&](double forward) {
            double x=X*std::cos(h)-forward*std::sin(h);
            double y=X*std::sin(h)+forward*std::cos(h);
            double z=x*std::sin(r)-82.90911;
            double right=x*std::cos(r)+1.9;
            double front=y*std::cos(p)-z*std::sin(p)+16.5;
            double up=y*std::sin(p)+z*std::cos(p)-(89.-82.90911);
            return Pixel{159.5-425.*(front+up)/(front-up),
                         119.5-425.*std::sqrt(2.)*right/(front-up)};
        };
        const auto a=image(55.), b=image(115.);
        const auto m=(b.y-a.y)/(b.x-a.x);
        View v{float(a.y+m*(128.-a.x)),float(m),13.f,View::Black};
        if (v.y<13.f || v.y>226.f) continue;
        const auto line=projectFloor(v,r,p);
        assert(std::isfinite(line.direction) && std::fabs(line.direction-h)<1.e-5);
        auto error=[&](FloorLine l) {
            return float(std::fabs(l.right*std::cos(h)+l.forward*std::sin(h)-X));
        };
        worst=std::fmax(worst,error(line));
        withoutPitch=std::fmax(withoutPitch,error(projectFloor(v,r,0)));
        ++seen;
    }
    assert(seen>=300 && worst<.0001f && withoutPitch>1.f);
    std::printf("Ideal floor: %d views, max mm without/with pitch %.3f/%.6f\n",seen,withoutPitch,worst);
    // The youngest pose before exposure wins, even at a non-zero start pitch.
    whole_body::Observer history;
    history.reset(.04f,0,0);
    history.attitude(5000,.1f,0,-.08f,-.03f);
    history.attitude(10000,-.2f,0,.02f,.07f);
    float r,p;
    assert(history.yawRightAt(9100,&r,&p)==.08f && r==.1f && std::fabs(p+.03f)<1.e-6);
    assert(std::isnan(history.yawRightAt(20001,&r,&p)) && std::isnan(p) && std::isnan(r));
    grid_study::Guide guide;
    assert(guide.observe(30000,{113.f,0.f,13.f,View::Black},0,0,NAN)==NoAttitude);
}
void energy() {
    whole_body::Observer history;
    history.reset(0,0,0);
    history.attitude(25000,0,0,-.1f,0);
    history.attitude(30000,0,0,-.2f,0);
    assert(history.yawRightAt(29000)==.1f && std::isnan(history.yawRightAt(19000)));
    assert(std::isnan(history.yawRightAt(50000)));
    step_energy::Policy base, trial;
    base.reset(1);trial.reset(1);
    int changed=0;
    for (int i=0;i<500;++i) {
        const float phase=i*.005f*7.4f;
        step_energy::Sensors s{unsigned(i),5000*i,.12*std::sin(phase),.888*std::cos(phase),0,0,0,0};
        const auto d0=base.step(s,{},i*5000);
        trial.setGridReference(.08f,i>=300);
        const auto d1=trial.step(s,{},i*5000);
        if (i<300) assert(d0.output_ma==d1.output_ma && std::isnan(d1.grid_target_rad));
        else {
            assert(d1.grid_target_rad==.08f);
            if (std::fabs(d1.output_ma-d0.output_ma)>1.) ++changed;
        }
        assert(d1.valid && std::fabs(d1.output_ma)<=800.);
    }
    assert(changed>0);
    std::printf("changed by >1 mA in %d/200 ticks after acquisition\n",changed);
}
}
int main() {
    blackBandStudy(); floorPose();
    tracking(); staging(); walkingPriority(); sparse(); expiry(); recovery(); projectedGaps(); energy();
    compareGuidance(); randomGuidance();
    std::puts("grid and staged rows checks passed");
    return 0;
}
