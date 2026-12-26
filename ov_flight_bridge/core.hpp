#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

using V=std::array<double,3>;
using Q=std::array<double,4>;
inline double dot(Q a,Q b){return std::inner_product(a.begin(),a.end(),b.begin(),0.);}
inline Q mul(Q a,Q b){
    auto [w,x,y,z]=a; auto [r,i,j,k]=b;
    return {w*r-x*i-y*j-z*k,w*i+x*r+y*k-z*j,w*j-x*k+y*r+z*i,w*k+x*j-y*i+z*r};
}
inline Q unit(Q q){
    double d=std::sqrt(dot(q,q));
    if(!(d>=.99 && d<=1.01)) return {};
    for(auto& x:q) x/=d;
    return q;
}
inline double yaw(Q q){
    auto [w,x,y,z]=q;
    return std::atan2(2*(w*z+x*y),1-2*(y*y+z*z));
}
inline Q heading(double a){return {std::cos(a/2),0,0,std::sin(a/2)};}
inline V frd(V p,double a){
    return {p[0]*cos(a)+p[1]*sin(a),p[0]*sin(a)-p[1]*cos(a),-p[2]};
}
inline double dist(V a,V b){return std::hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);}
inline double angle(Q a,Q b){return 2*std::acos(std::min(1.,std::abs(dot(a,b))));}

struct Sample {
    // Steady seconds. stamp is image acquisition mapped to the same clock.
    double now=0,stamp=0,att_age=0;
    V p{};
    Q vision{},fc{};
    int state=0;
    bool healthy=false,endpoints=false,reset=false;
};

struct Gate {
    bool active=false,locked=false;
    const char* reason="init";
    Sample last{},anchor{};
    double alignment=0,last_valid=0;
    int streak=0;
    bool stop(const char* why){
        if(!locked) reason=why;
        locked=true;
        return false;
    }
    bool skip(const char* why){
        streak=0;
        reason=why;
        return false;
    }
    bool tick(double now){
        if(locked) return false;
        if(active && (now<last.now || now-last_valid>.160)) return stop("time_gap");
        return true;
    }
    bool accept(const Sample& s){
        if(!tick(s.now)) return false;
        if(!std::isfinite(s.now+s.stamp+s.att_age) ||
           !std::all_of(s.p.begin(),s.p.end(),[](double v){ return std::isfinite(v); }))
            return stop("nonfinite");
        if(s.reset) return stop("reset");
        if(!active && s.state==2) return stop("armed_start");
        if(!s.endpoints) return active?stop("endpoint"):skip("discovery");
        if(!s.healthy) return active?stop("tracking"):skip("waiting");
        if(s.state!=1 && s.state!=2) return active?stop("status"):skip("status");
        if(active && s.stamp<=last.stamp) return stop("source_time");
        double age=s.now-s.stamp;
        if(s.att_age>.160 || age>.160 || s.att_age<-.002 || age<0)
            return active?stop("clock_gap"):skip("sync");
        if(s.att_age>.040 || age>.120) return skip("stale");
        if(dot(unit(s.fc),unit(s.fc))<.99 || dot(unit(s.vision),unit(s.vision))<.99)
            return stop("rotation");
        if(active){
            double dt=s.stamp-last.stamp;
            if(dt<=0 || dt>.160) return stop("source_time");
            if(dist(s.p,last.p)>.025+3.5*dt || angle(last.vision,s.vision)>.05+4*dt)
                return stop("jump");
        } else {
            if(!streak) anchor=s;
            else if(s.stamp<=last.stamp || s.stamp-last.stamp>.075 ||
                    dist(s.p,anchor.p)>.03 || angle(anchor.vision,s.vision)>.05 ||
                    angle(anchor.fc,s.fc)>.05) return skip("not_stationary");
            alignment=yaw(s.fc)-yaw(s.vision);
        }
        if(angle(mul(heading(alignment),s.vision),s.fc)>.261799)
            return active?stop("attitude"):skip("alignment");
        last=s;
        if(streak<30) ++streak;
        if(streak<(active?3:30)){reason="warmup";return false;}
        last_valid=s.now;
        active=true;
        reason="valid";
        return true;
    }
};
