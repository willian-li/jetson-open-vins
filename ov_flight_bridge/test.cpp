#include <cassert>
#include <iostream>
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
        s.healthy=true; s.endpoints=true; s.state=1;
        for(int i=0;i<29;i++) assert(!step());
        assert(step());
    }
};

int main(){
    Bench b;
    b.s.att_age=.070;
    assert(!b.step() && !b.g.locked);
    b.s.att_age=.005;
    assert(!b.step()); assert(!b.step()); assert(b.step());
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
        case 4:f.s.healthy=false;break;
        case 5:f.s.endpoints=false;break;
        case 6:f.s.reset=true;break;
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
        assert(!unstable.step());
    }
    assert(unstable.g.locked);
    Bench rewind;
    rewind.s.stamp-=.14;
    assert(!rewind.step() && rewind.g.locked);
    Bench z;
    assert(!z.step(0));
    auto p=frd({1,2,3},0);
    assert(p[0]==1 && p[1]==-2 && p[2]==-3);
    p=frd({1,0,0},1.57079632679);
    assert(std::abs(p[1]-1)<1e-6);
    std::cout<<"PASS gate regression + FRD"<<std::endl;
}
