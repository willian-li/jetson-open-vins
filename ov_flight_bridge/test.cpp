#include <cassert>
#include <chrono>
#include <cstring>
#include <iostream>
#include <mutex>
#include <sstream>
#include "core.hpp"

struct Bench {
    Gate g;
    Sample s{};
    bool step(double dt=.033) {
        s.now+=dt; s.stamp+=dt;
        return g.accept(s);
    }
    Bench() {
        s.now=10; s.stamp=9.97;
        s.vision={1,0,0,0}; s.fc=s.vision;
        s.fault=nullptr; s.state=1;
        for(int i=0;i<29;i++) assert(!step());
        assert(step());
    }
    bool because(const char* why) const {return !std::strcmp(g.reason,why);}
};

// 30 Hz vision, 100 Hz attitude and the 10 ms watchdog. Attitude goes silent for `pause`
// seconds, starting `phase` seconds after a vision frame, `count` times every `period`.
struct Run {bool locked=false; double gap=0; int sent=0; std::string reason;};
Run attitude_pause(double pause,double phase,int count=1,double period=1){
    Gate g;
    Sample s{};
    s.vision={1,0,0,0}; s.fc=s.vision; s.fault=nullptr; s.state=1;
    Run r;
    double att=10,sent=0;
    int frame=0;
    for(int ms=0;ms<3000+int(count*period*1000);ms++){
        const double now=10+ms*.001,t=now-12-phase;
        const int k=int(std::floor(t/period));
        const bool silent=t>0 && k<count && t-k*period<pause-1e-9;
        if(ms%10==0 && !silent) att=now;
        if(t>0) s.state=2;
        if(ms%10==0) g.tick(now);
        if(now+1e-9<10+frame/30.) continue;
        ++frame;
        s.now=now; s.stamp=now-.03; s.att_age=now-att;
        if(g.accept(s)){
            assert(s.att_age<=.040);
            if(sent) r.gap=std::max(r.gap,now-sent);
            sent=now; ++r.sent;
        }
    }
    r.locked=g.locked; r.reason=g.reason;
    return r;
}

void stale_attitude(){
    for(int bad=1;bad<=4;bad++){
        Bench b;
        b.s.state=2;
        b.s.att_age=.041;
        for(int i=0;i<bad;i++){
            assert(!b.step(1/30.));
            assert(!b.g.locked && b.because("attitude_stale"));
        }
        b.s.att_age=.005;
        // Three late frames resume on the next good one. The fourth exceeds 160 ms.
        assert(b.step(1/30.)==(bad<4) && b.g.locked==(bad==4));
        if(bad==4) assert(b.because("time_gap") && !std::strcmp(b.g.prior,"attitude_stale"));
    }
    Bench edge;
    edge.s.att_age=.040; assert(edge.step());
    edge.s.att_age=.0401; assert(!edge.step() && !edge.g.locked);
    for(double gap:{.159,.161}){
        Bench b;
        b.s.att_age=.05; assert(!b.step(.08));
        b.s.att_age=.005;
        assert(b.step(gap-.08)==(gap<.16) && b.g.locked==(gap>.16));
    }
    Bench permanent;
    permanent.s.att_age=.05;
    for(int i=0;i<5;i++) assert(!permanent.step());
    permanent.s.att_age=.005;
    for(int i=0;i<100;i++) assert(!permanent.step() && permanent.g.locked);

    // A late vision frame still needs three good ones, and late attitude restarts that count.
    Bench vision;
    vision.s.stamp-=.095;
    vision.g.last.stamp-=.095;
    assert(!vision.step(.030) && vision.because("vision_stale"));
    vision.s.stamp+=.095;
    assert(!vision.step(.030) && vision.because("recovering"));
    vision.s.att_age=.05; assert(!vision.step(.030) && vision.because("attitude_stale"));
    vision.s.att_age=.005;
    assert(!vision.step(.030) && !vision.step(.030) && vision.g.streak==2);

    // The same limits apply again just before publishing.
    Bench emit;
    assert(!emit.g.stale(.120,.040));
    assert(emit.step() && emit.g.stale(.03,.041) && emit.because("attitude_stale"));
    assert(emit.step() && emit.g.stale(.121,.005) && emit.because("vision_stale"));
    assert(!emit.step() && !emit.step() && emit.step());

    // A jump hidden by the pause is caught on the first good frame.
    Bench jump;
    jump.s.att_age=.05; assert(!jump.step());
    jump.s.p[0]=.5; jump.s.att_age=.005;
    assert(!jump.step() && jump.because("jump_position"));

    // Warm-up still needs 30 consecutive frames.
    Gate cold;
    Sample s=edge.s;
    s.state=1; s.att_age=.005;
    auto next=[&]{s.now+=.033; s.stamp+=.033; return cold.accept(s);};
    for(int i=0;i<29;i++) assert(!next());
    s.att_age=.05; assert(!next() && cold.streak==0);
    s.att_age=.005;
    for(int i=0;i<29;i++) assert(!next());
    assert(next());

    double worst=0;
    for(int phase=0;phase<34;phase++){
        const auto below=attitude_pause(.130,phase*.001),above=attitude_pause(.190,phase*.001);
        assert(!below.locked && below.gap<.16);
        assert(above.locked);
        worst=std::max(worst,below.gap);
        const auto repeated=attitude_pause(.090,phase*.001,50,.200);
        assert(!repeated.locked && repeated.gap<.16 && repeated.sent>200);
    }
    std::cout<<"attitude pause 130 ms: worst gap_ms="<<worst*1000<<std::endl;
}

void reasons(){
    const Health good=[]{
        Health h;
        h.outputs=h.readers=h.sources=1; h.low=h.high=5;
        h.cov=h.frame=h.synced=true; h.var=.0025; h.boot=100; h.quality=80;
        return h;
    }();
    assert(!fault(good,false) && !fault(good,true));
    struct {const char* why; void(*set)(Health&);} checks[]={
        {"output_publishers",[](Health& h){h.outputs=2;}},
        {"output_subscribers",[](Health& h){h.readers=0;}},
        {"vision_publishers",[](Health& h){h.sources=2;}},
        {"texture_low",[](Health& h){h.low=1.79;}},
        {"texture_pair",[](Health& h){h.low=h.high=2.4;}},
        {"stereo_skew",[](Health& h){h.stereo_dt=.05;}},
        {"image_pose_skew",[](Health& h){h.image_dt=.09;}},
        {"covariance",[](Health& h){h.cov=false;}},
        {"covariance_zero",[](Health& h){h.var=0;}},
        {"covariance_zero",[](Health& h){h.var=NAN;}},
        {"quality",[](Health& h){h.quality=49;}},
        {"frame_id",[](Health& h){h.frame=false;}},
        {"clock_unsynced",[](Health& h){h.synced=false;}},
        {"status_old",[](Health& h){h.status=1.1;}},
        {"local_old",[](Health& h){h.local=.16;}},
        {"flags_old",[](Health& h){h.flags=2.2;}},
        {"boot_range",[](Health& h){h.boot=1;}},
    };
    for(auto& c:checks){
        Health h=good;
        c.set(h);
        for(bool active:{false,true}) assert(!std::strcmp(fault(h,active),c.why));
        Bench b;
        b.s.fault=fault(h,true);
        assert(!b.step() && b.g.locked && b.because(c.why));
        Gate waiting;
        assert(!waiting.accept(b.s) && !waiting.locked && !std::strcmp(waiting.reason,c.why));
    }
    Health h=good;
    h.failsafe=true;
    assert(!std::strcmp(fault(h,false),"failsafe") && !fault(h,true));

    struct {const char* why; void(*set)(Bench&);} locks[]={
        {"nonfinite",[](Bench& b){b.s.p[1]=NAN;}},
        {"fc_boot_rollback",[](Bench& b){b.s.reset="fc_boot_rollback";}},
        {"arming_state",[](Bench& b){b.s.state=0;}},
        {"source_time",[](Bench& b){b.s.stamp-=.033;}},
        {"attitude_gap",[](Bench& b){b.s.att_age=.161;}},
        {"vision_gap",[](Bench& b){b.s.stamp-=.14; b.g.last.stamp-=.14;}},
        {"attitude_future",[](Bench& b){b.s.att_age=-.003;}},
        {"vision_future",[](Bench& b){b.s.stamp+=.031;}},
        {"rotation_fc",[](Bench& b){b.s.fc={};}},
        {"rotation_vision",[](Bench& b){b.s.vision={};}},
        {"source_gap",[](Bench& b){b.g.last.stamp-=.14;}},
        {"jump_position",[](Bench& b){b.s.p[2]=1;}},
        {"jump_rotation",[](Bench& b){b.s.vision=heading(.2);}},
        {"attitude",[](Bench& b){b.s.fc=heading(.3);}},
    };
    for(auto& c:locks){
        Bench b;
        c.set(b);
        assert(!b.step());
        if(!b.g.locked || !b.because(c.why)) std::cerr<<c.why<<" got "<<b.g.reason<<std::endl;
        assert(b.g.locked && b.because(c.why) && !std::strcmp(b.g.prior,"valid"));
    }
    Bench armed;
    Gate cold;
    armed.s.state=2;
    assert(!cold.accept(armed.s) && cold.locked && !std::strcmp(cold.reason,"armed_start"));

    Gate moving;
    Sample s=armed.s;
    s.state=1;
    assert(!moving.accept(s) && !std::strcmp(moving.reason,"warmup"));
    s.now+=.033; s.stamp+=.033; s.p[0]+=.04;
    assert(!moving.accept(s) && !std::strcmp(moving.reason,"not_stationary"));
    assert(!moving.accept(s));
    s.now+=.1; s.stamp+=.1;
    assert(!moving.accept(s) && !std::strcmp(moving.reason,"warmup_gap"));
    s.fc={std::cos(.15),std::sin(.15),0,0};
    assert(!moving.accept(s) && !std::strcmp(moving.reason,"alignment"));
}

void logging(){
    // Active skips log one line each until the budget runs out; the rest are counted.
    SkipLog flood;
    int lines=0;
    for(int i=0;i<3000;i++) lines+=flood.note("attitude_stale",true,100+i/30.);
    assert(lines>=200 && lines<=221 && flood.total==3000);
    assert(flood.summary()==" attitude_stale="+std::to_string(3000-lines) && flood.summary().empty());
    // Before activation only a change of reason is worth a line.
    SkipLog waiting;
    assert(waiting.note("status_old",false,1));
    for(int i=0;i<1000;i++) assert(!waiting.note("status_old",false,2+i/30.));
    assert(waiting.note("warmup",false,40) && waiting.summary()==" status_old=1000");

    std::ostringstream text;
    {
        AsyncLog log(text);
        for(int i=0;i<50;i++) assert(log.put(false,"line=%d",i));
    }
    assert(text.str().rfind("line=0\nline=1\n",0)==0 && text.str().find("line=49\n")!=std::string::npos);

    struct Stalled:std::stringbuf {
        std::mutex disk;
        int sync() override {std::lock_guard<std::mutex> wait(disk); return 0;}
    } stalled;
    std::ostream out(&stalled);
    {
        std::unique_lock<std::mutex> hang(stalled.disk);
        AsyncLog log(out);
        const auto start=std::chrono::steady_clock::now();
        for(int i=0;i<10000;i++) log.put(false,"skip=%d",i);
        assert(log.put(true,"lock=1"));
        assert(std::chrono::steady_clock::now()-start<std::chrono::seconds(1));
        assert(log.dropped>9000);
        hang.unlock();
    }
    assert(stalled.str().find("lock=1\n")!=std::string::npos);
}

int main(){
    Bench b;
    b.s.att_age=.070;
    assert(!b.step() && !b.g.locked);
    b.s.att_age=.005;
    assert(b.step());
    assert(!b.step(.340) && b.g.locked);
    for(int i=0;i<60;i++) assert(!b.step());
    Bench t;
    assert(!t.g.tick(t.s.now+.161) && t.g.locked);
    Bench m;
    m.s.state=2;
    for(int i=0;i<150;i++){ m.s.p[0]+=.02; assert(m.step()); }
    m.s.state=1; assert(m.step());
    Gate cold;
    m.s.state=2;
    assert(!cold.accept(m.s) && cold.locked);
    for(int k=0;k<9;k++){
        Bench f;
        switch(k){
        case 0:f.s.stamp-=1;break;
        case 1:f.s.p[1]=NAN;break;
        case 2:f.s.vision[0]=0;break;
        case 3:f.s.p[2]=1;break;
        case 4:f.s.fault="texture_low";break;
        case 5:f.s.fault="output_subscribers";break;
        case 6:f.s.reset="fc_clock_step";break;
        case 7:f.s.att_age=.34;break;
        case 8:f.s.fc={0,0,0,1};break;
        }
        const bool sent=f.step();
        if(sent || !f.g.locked) std::cerr<<"case "<<k<<" "<<f.g.reason<<std::endl;
        assert(!sent && f.g.locked);
    }
    Bench unstable;
    for(int i=0;i<6;i++){
        unstable.s.att_age=i%2 ? .01 : .07;
        assert(unstable.step()==bool(i%2));
    }
    assert(!unstable.g.locked);
    Bench rewind;
    rewind.s.stamp-=.14;
    assert(!rewind.step() && rewind.g.locked);
    Bench z;
    assert(!z.step(0));
    auto p=frd({1,2,3},0);
    assert(p[0]==1 && p[1]==-2 && p[2]==-3);
    p=frd({1,0,0},1.57079632679);
    assert(std::abs(p[1]-1)<1e-6);
    stale_attitude();
    reasons();
    logging();
    std::cout<<"PASS gate regression + FRD"<<std::endl;
}
