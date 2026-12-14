// Exercise the same sparse detector, gyro association and energy policy as grid45a.
#define GRID_LINE_TRIAL 1
#include "walking/grid_line.h"
#include "step_energy_log.h"
#include <cassert>
#include <cstdio>
#include <cstring>

namespace {
grid_line::Detector detector;
uint8_t raw[236*320];
const float rad=.01745329252f;

// Horizontal floor seen by a pinhole camera. The fixture generates intensities
// only at the sampled columns. No recorded walking image is assumed.
grid_line::View sample(float right, float yaw, float roll, float advance,
                       bool missing=false, bool single=false) {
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
    std::memset(raw,0,sizeof(raw)); // driver can overwrite it before detection
    return detector.measure();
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
    for(int i=0;i<6;++i) g.observe(350000+30000*i,v,0);
    assert(!g.locked()); // no silent reassignment after an ambiguous gap
    g=grid_line::Guide{};
    for(int i=0;i<6;++i) g.observe(600000+30000*i,v,0);
    assert(!g.locked()); // no late acquisition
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
    tracking(); expiry(); energy();
    std::puts("grid45a checks passed");
    return 0;
}
