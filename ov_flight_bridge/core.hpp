#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <map>
#include <numeric>
#include <ostream>
#include <semaphore.h>
#include <string>
#include <thread>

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
    // Name of the failed input check or of the FC clock reset; null when clear.
    const char *fault="unchecked",*reset=nullptr;
};

struct Health {
    int outputs=0,readers=0,sources=0;
    double low=0,high=0,stereo_dt=0,image_dt=0;
    bool cov=false,frame=false,synced=false,failsafe=false;
    double var=0,status=0,local=0,flags=0,boot=0;
    int quality=0;
};
// Comparisons are written so that NaN fails them.
inline const char* fault(const Health& h,bool active){
    if(h.outputs!=1) return "output_publishers";
    if(h.readers!=1) return "output_subscribers";
    if(h.sources!=1) return "vision_publishers";
    if(!(h.low>=1.8)) return "texture_low";
    if(!(h.high>=2.5)) return "texture_pair";
    if(!(h.stereo_dt<.05)) return "stereo_skew";
    if(!(h.image_dt<.09)) return "image_pose_skew";
    if(!h.cov) return "covariance";
    if(!(h.var>0)) return "covariance_zero";
    if(h.quality<50) return "quality";
    if(!h.frame) return "frame_id";
    if(!h.synced) return "clock_unsynced";
    if(!(h.status<1.1)) return "status_old";
    if(!(h.local<.16)) return "local_old";
    if(!(h.flags<2.2)) return "flags_old";
    if(!(h.boot>1 && h.boot<1e9)) return "boot_range";
    if(!active && h.failsafe) return "failsafe";
    return nullptr;
}

struct Gate {
    bool active=false,locked=false;
    const char *reason="init",*prior="init";
    Sample last{},anchor{};
    double alignment=0,last_valid=0;
    int streak=0;
    bool stop(const char* why){
        if(!locked){prior=reason; reason=why;}
        locked=true;
        return false;
    }
    bool skip(const char* why){
        streak=0;
        reason=why;
        return false;
    }
    // True when this frame must not be published.
    bool stale(double age,double att_age){
        if(age>.120){skip("vision_stale");return true;}
        if(att_age>.040){
            // Attitude only cross-checks vision, so a late one drops this frame without
            // restarting recovery. tick() still bounds the total gap.
            if(active && streak>=3) reason="attitude_stale";
            else skip("attitude_stale");
            return true;
        }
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
        if(s.reset) return stop(s.reset);
        if(!active && s.state==2) return stop("armed_start");
        if(s.fault) return active?stop(s.fault):skip(s.fault);
        if(s.state!=1 && s.state!=2) return active?stop("arming_state"):skip("arming_state");
        if(active && s.stamp<=last.stamp) return stop("source_time");
        double age=s.now-s.stamp;
        const char* clock=s.att_age>.160?"attitude_gap":age>.160?"vision_gap":
            s.att_age<-.002?"attitude_future":age<0?"vision_future":nullptr;
        if(clock) return active?stop(clock):skip(clock);
        if(stale(age,s.att_age)) return false;
        if(dot(unit(s.fc),unit(s.fc))<.99) return stop("rotation_fc");
        if(dot(unit(s.vision),unit(s.vision))<.99) return stop("rotation_vision");
        if(active){
            double dt=s.stamp-last.stamp;
            if(dt<=0 || dt>.160) return stop("source_gap");
            if(dist(s.p,last.p)>.025+3.5*dt) return stop("jump_position");
            if(angle(last.vision,s.vision)>.05+4*dt) return stop("jump_rotation");
        } else {
            if(!streak) anchor=s;
            else if(s.stamp<=last.stamp || s.stamp-last.stamp>.075) return skip("warmup_gap");
            else if(dist(s.p,anchor.p)>.03 || angle(anchor.vision,s.vision)>.05 ||
                    angle(anchor.fc,s.fc)>.05) return skip("not_stationary");
            alignment=yaw(s.fc)-yaw(s.vision);
        }
        if(angle(mul(heading(alignment),s.vision),s.fc)>.261799)
            return active?stop("attitude"):skip("alignment");
        last=s;
        if(streak<30) ++streak;
        if(streak<(active?3:30)){reason=active?"recovering":"warmup";return false;}
        last_valid=s.now;
        active=true;
        reason="valid";
        return true;
    }
};

// Decides which skipped frames get their own line. The rest are counted by reason.
struct SkipLog {
    double tokens=20,last=0;
    long total=0;
    std::string prev;
    std::map<std::string,long> unlogged;
    bool note(const char* why,bool active,double now){
        ++total;
        tokens=std::min(20.,tokens+2*std::max(0.,now-last)); last=now;
        const bool changed=prev!=why;
        prev=why;
        if((active || changed) && tokens>=1){--tokens;return true;}
        ++unlogged[why];
        return false;
    }
    std::string summary(){
        std::string text;
        for(auto& [why,count]:unlogged) text+=" "+why+"="+std::to_string(count);
        unlogged.clear();
        return text;
    }
};

// One producer. put() never waits for the output; a full queue drops the line.
class AsyncLog {
    static constexpr size_t size=128,reserve=8;
    std::array<std::array<char,768>,size> ring{};
    std::atomic<size_t> head{0},tail{0};
    std::atomic<bool> done{false};
    sem_t ready;
    std::ostream& out;
    std::thread writer;
    void drain(){
        for(;;){
            // Read before head, so lines queued just before shutdown are still written.
            const bool stopping=done;
            const size_t i=tail.load(std::memory_order_relaxed);
            if(i==head.load(std::memory_order_acquire)){
                if(stopping) return;
                while(sem_wait(&ready)!=0){}
                continue;
            }
            out<<ring[i%size].data()<<std::endl;
            out.clear();
            tail.store(i+1,std::memory_order_release);
        }
    }
public:
    long dropped=0;
    explicit AsyncLog(std::ostream& o):out(o){
        sem_init(&ready,0,0);
        writer=std::thread([this]{drain();});
    }
    ~AsyncLog(){
        done=true; sem_post(&ready); writer.join(); sem_destroy(&ready);
    }
    AsyncLog(const AsyncLog&)=delete;
    // Lock lines may use the reserved slots, so a stalled disk does not lose them first.
    __attribute__((format(printf,3,4))) bool put(bool lock,const char* format,...){
        const size_t i=head.load(std::memory_order_relaxed);
        if(i-tail.load(std::memory_order_acquire)>=size-(lock?0:reserve)){++dropped;return false;}
        va_list args;
        va_start(args,format);
        std::vsnprintf(ring[i%size].data(),ring[i%size].size(),format,args);
        va_end(args);
        head.store(i+1,std::memory_order_release);
        sem_post(&ready);
        return true;
    }
};
