#include "phase_bounds.h"
#include <array>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
using namespace phase_bounds;

static void require(bool test, const char* why) {
    if (!test) {
        std::cerr << "FAIL " << why << '\n';
        std::exit(1);
    }
}
static Vec signal(Basis mat, Vec x) {
    Vec z = mat.project(x);
    return {wrap(z.x), wrap(z.y)};
}
static Basis axes(double angle, double oblique = 0.) {
    const double c = std::cos(angle), s = std::sin(angle);
    return {{c, s}, {-s+oblique*c, c+oblique*s}};
}

static void corners() {
    Basis m = axes(0.);
    const Vec z{};
    require(decode(m, {.5,0.}, z,.5,0.).state == State::ambiguous, "half cycle tie");
    require(decode(m, {.49,0.}, z,.5,.02).state == State::ambiguous, "phase noise tie");
    require(decode(m, {.41,.41}, z,.52,.01).state == State::impossible, "disk vs square");
    require(decode(m, {.41,.41}, z,.55,.03).state == State::unique, "box intersects disk");
    require(decode(m, {.5,.5}, z,.75,.0).count == 4, "four choices");
    require(decode(m, {.4,.4}, z,.6,.0).state == State::unique, "diagonal over half a period");
    require(decode(m, {.1,.1}, z,2.,0.).state == State::broad, "too wide");
    require(decode(m, z, z,-1.,0.).state == State::invalid, "negative prior");
    require(decode(m, z, z,.5,-.1).state == State::invalid, "negative noise");
    require(decode(m, {std::numeric_limits<double>::quiet_NaN(),0}, z,.5,0.).state
             == State::invalid, "missing signal");
    require(decode({{1,0},{1,1e-10}}, z,z,.5,0.).state == State::invalid, "dependent axes");
    const Vec sig = signal(m,{1.,0.});
    require(length(sig-signal(m,z))==0., "a whole period is invisible");
    require(decode(m, sig,z,1.,0.).state == State::ambiguous, "ambiguity remains");
    // A wrong prior can create a false unique result. Preserve the counterexample.
    auto wrong = decode(m,sig,z,.2,0.);
    require(wrong.state==State::unique && length(wrong.motion)==0., "conditional on bound");
}

static void clean_oracle() {
    // Independent enumeration over a wide lattice, including oblique and mirrored axes.
    std::uint64_t tests = 0;
    for(int d=0;d<360;d+=3) for(double skew : {-.4,0.,.55}) for(double mirror : {-1.,1.}){
        auto b=axes(d*std::acos(-1.)/180.,skew);
        b.a=b.a*mirror;
        const Vec estimate{.68,-.24};
        for (int j=-7;j<=7;++j) for (int i=-7;i<=7;++i) {
            const Vec phase{.07*i,.07*j};
            for(double r : {.11,.43,.57,.96}) {
                int n=0; Vec result{};
                for(int u=-3;u<=3;++u)for(int v=-3;v<=3;++v) {
                    const Vec a=b.invert(phase+Vec{double(u),double(v)});
                    if (length(a-estimate)<=r+1e-11) {++n;result=a;}
                }
                const Result got=decode(b,phase,estimate,r,0.);
                require(got.count==n, "winding count");
                require(got.state==(n>1?State::ambiguous:n?State::unique:State::impossible),
                        "winding state");
                if(n==1)require(length(got.motion-result)<1e-9,"unique motion");
                ++tests;
            }
        }
    }
    std::cout << "Wide enumeration checks: " << tests << "\n\n";
}

static void sweep() {
    std::cout << "| Prior radius / pitch | Tested | Unique | Ambiguous | Wrong unique |\n"
                 "|---:|---:|---:|---:|---:|\n";
    for(double radius : {.25,.45,.5,.55,.65,.8,1.}) {
        int unique=0,ambiguous=0,wrong=0;
        for (int angle=0;angle<360;angle+=5) for(int d=0;d<360;d+=15)
        for(double frac : {0.,.25,.5,.75,1.}) for(double skew : {0.,.22})
        for(double nx : {-.015,0.,.015}) for(double ny : {-.015,0.,.015}) {
            Basis b=axes(angle*std::acos(-1.)/180.,skew);
            const double alpha=d*std::acos(-1.)/180.;
            const Vec estimate{.25,-.6};
            const Vec true_motion = estimate+Vec{std::cos(alpha),std::sin(alpha)}*(radius*frac);
            const Vec noise{nx,ny};
            const Vec phase=signal(b,true_motion)+noise;
            const Result out=decode(b,phase,estimate,radius,.015);
            if(out.state==State::unique) {
                ++unique;
                if(length(out.motion-true_motion-b.invert(noise))>1e-9)++wrong;
            } else {
                require(out.state==State::ambiguous,"true candidate inside bound was lost");
                ++ambiguous;
            }
        }
        std::cout << "| " << radius << " | " << unique+ambiguous << " | " << unique
                  << " | " << ambiguous << " | " << wrong << " |\n";
        require(!wrong,"incorrect confident winding");
        if(radius<=.45)require(!ambiguous,"tight bound");
        if(radius>=.5)require(ambiguous>0,"loose bound");
    }
}
int main() {
    corners();
    clean_oracle();
    sweep();
}
