#include "controller.hpp"
#include "route_driver.hpp"
#include <array>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <stdexcept>

namespace {
unsigned allocations=0;bool watch=false;
void verify(bool ok,const char *failure) {if(!ok) throw std::runtime_error(failure);}
struct Robot {
    sab::Watchdog w;
    sab::Frame offer{},previous{},actual{};
    explicit Robot(unsigned id):w(id,1){}
};
sab::Frame make_probe(unsigned id,unsigned epoch,unsigned seq,int64_t t0) {
    sab::Frame f{};f.kind=sab::probe;f.robot=id;f.controller_epoch=epoch;f.seq=seq;f.t0=t0;
    return f;
}
sab::Frame create(Robot &r,unsigned id,unsigned e,unsigned seq,int t) {
    auto poll=make_probe(id,e,seq,t-1);
    sab::Frame f;
    verify(r.w.reply(poll,{},t,t,f),"exchange reply");
    r.offer=f;
    f.kind=sab::command;f.valid_until=t+12;
    return f;
}
unsigned scenarios() {
    unsigned n=0;
    for(unsigned sent=0;sent<4;++sent)
    for(unsigned ack=0;ack<4;++ack)
    for(unsigned reset=0;reset<4;++reset)
    for(unsigned stop=0;stop<4;++stop)
    for(unsigned t: {8u,16u,21u})
    for(unsigned order=0;order<2;++order) {
        std::array<Robot,2> actors{Robot(0),Robot(1)};
        for(unsigned id=0;id<2;++id) {
            auto &r=actors[id];
            auto cmd=create(r,id,1,1,1);
            verify(r.w.apply(cmd,2),"initial command");r.previous=cmd;
            r.actual=create(r,id,1,2,5);
            if(stop & (1u<<id)) r.actual.kind=sab::brake;
            if(reset & (1u<<id)) {
                // On local reboot the actuator enters hardware brake and changes its persisted epoch.
                r.w=sab::Watchdog(id,2);
                auto poll=make_probe(id,2,1,6);
                sab::Frame fresh{};verify(r.w.reply(poll,{},7,7,fresh),"reboot probe");
                auto replay=make_probe(id,1,500,7);
                verify(!r.w.reply(replay,{},7,7,fresh),"old controller epoch accepted");
            }
        }
        for(unsigned k=0;k<2;++k) {
            const auto id=(k+order)%2,bit=1u<<id;
            auto &r=actors[id];
            bool expected=(sent&bit) && !(reset&bit) && t<17;
            bool applied=(sent&bit) && r.w.apply(r.actual,t);
            verify(applied==expected,"delivery acceptance");
            verify(!r.w.apply(r.previous,t),"superseded request changed lease");
            if(applied) verify(!r.w.apply(r.actual,t),"duplicate lease");
            bool live=!(reset&bit) && ((applied && !(stop&bit)) || (!applied && t<13));
            verify(r.w.active(t)==live,"independent apply/retain/brake invariant");
            if(ack&bit) {
                auto poll=make_probe(id,(reset&bit)?2:1,3,t);
                sab::Frame report{};verify(r.w.reply(poll,{},t,t,report),"ACK path");
                verify(report.ack==((reset&bit)?0:(applied?2:1)),"wrong acknowledged command");
            }
            verify(r.w.active(t)==live,"ACK changed active lease");
            verify(!r.w.active(22),"lease extension without command");
        }
        ++n;
    }
    return n;
}
}
void *operator new(std::size_t n) {
    if(watch) ++allocations;
    if(auto p=std::malloc(n?n:1)) return p;
    throw std::bad_alloc();
}
void operator delete(void *p) noexcept {std::free(p);}
void operator delete(void *p,std::size_t) noexcept {std::free(p);}

int main() {
    try {
        using namespace sab;
        auto paths=scenarios();
        // Repeated fast renewals on a right-angle path must stop at its knot.
        RouteDriver route(1.,1.);double xs[]={0.,.2,.2},ys[]={0.,0.,.4};
        route.configure(xs,ys,3);
        Frame fwd{};fwd.kind=command;fwd.robot_epoch=fwd.controller_epoch=fwd.seq=1;
        fwd.flags=1;fwd.endpoint_mm=600;fwd.speed_limit_mm_s=1000;
        unsigned bends=0;double last_v=0;bool before=true;
        for(int i=0;i<250;++i) {
            const int64_t t=i*INT64_C(10000000);
            auto measured=route.sample(t);fwd.s1=fwd.s2=t;fwd.valid_until=t+max_lease;
            fwd.segment=measured.segment;
            if(before && measured.segment==1) {
                verify(last_v<.02,"moving corner switch");++bends;before=false;
            }
            const bool granted=route.permits(fwd,t);route.step(t,granted?&fwd:nullptr);
            last_v=route.velocity();
        }
        route.sample(INT64_C(5000000000));
        verify(bends==1 && route.progress()<=.60000001 && route.velocity()<1e-9,"corner and tail");
        Driver capped{};capped.vx=.8;Frame slow{};slow.speed_limit_mm_s=0;
        capped.step(&slow,.01,Limits{});
        verify(capped.vx>=.8-.0135-1e-12,"speed cap bypassed acceleration bound");
        Robot r(0);
        auto c=create(r,0,1,1,30);verify(r.w.apply(c,31),"clock precondition");
        verify(!r.w.active(20) && !r.w.active(31),"clock regression latch");
        Frame f;verify(!r.w.reply(make_probe(0,1,5,32),{},33,33,f),"unfenced recovery");
        Controller ctl(2,1);
        auto p=ctl.poll(0,5);Watchdog wd(0,1);
        Frame m{},z{},out{};m.x=-3000;
        verify(wd.reply(p,m,6,6,z) && ctl.receive(z,7,out) && out.kind==brake,"missing stream");
        verify(!ctl.receive(z,8,out),"reply replay");
        verify(!valid(ctl.poll(1,6)) && !valid(ctl.poll(1,12)),"central reset latch");
        Limits limits{};limits.xmin=-200000;limits.xmax=200000;
        limits.ymin=-200000;limits.ymax=200000;
        Controller all(64,3,limits);
        watch=true;
        auto *cal=::operator new(8);::operator delete(cal);
        watch=false;verify(allocations==1,"allocation probe insensitive");
        allocations=0;watch=true;unsigned issued=0;
        for(unsigned t=0;t<2048;++t) {
            auto id=t%64; const auto src=all.poll(id,t*10000);
            Frame truth=src;truth.kind=state;truth.robot_epoch=7;truth.s1=truth.s2=src.t0+3;
            truth.x=(int(id%8)-4)*6000;truth.y=(int(id/8)-4)*6000;truth.ax=100;
            const auto b=encode(truth);Frame msg;verify(decode(b.data(),b.size(),msg),"codec");
            verify(all.receive(msg,src.t0+6,out),"controller admission");
            issued+=out.kind==command;
        }
        watch=false;
        verify(allocations==0 && issued>1000,"hot path allocation or no command");
        std::printf("{\"route_corner_paths\":1,\"speed_cap_cases\":1,\"two_robot_paths\":%u,\"hot_ticks\":2048,\"issued_motion\":%u,"
                    "\"hot_cpp_new_calls\":%u,\"allocation_positive_control\":1,"
                    "\"controller_64_bytes\":%zu,\"watchdog_bytes\":%zu}\n",
                    paths,issued,allocations,sizeof(all),sizeof(wd));
    } catch(const std::exception &e) { std::fprintf(stderr,"%s\n",e.what());return 1; }
}
