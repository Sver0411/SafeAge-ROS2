#include "route_actuator.hpp"
#include "route_commission.hpp"
#include <cstdio>
#include <set>
#include <sstream>

static void check(bool pass,const char *test) {
    if(!pass) throw std::logic_error(test);
}
int main(int argc,char **argv) {
    if(argc!=3) return 2;
    int clocks=0,cells=0,epochs=0;
    // Exact lattice worlds with unequal endpoint rates. Integer division
    // quantizes the observation; the event truth is independently known.
    for (const auto a:{999900LL,1000000LL,1000100LL})
    for (const auto b:{999900LL,1000000LL,1000100LL})
    for (const auto off:{-30000000000LL,0LL,30000000000LL})
    for (const auto base:{-3000000LL,-1LL,0LL,1LL,3000000LL})
    for (const auto uplink:{0LL,1LL,130001LL})
    for (const auto downlink:{0LL,1LL,210003LL})
    for (const auto service:{0LL,1LL,774321LL})
    for (const auto delta:{-800000000LL,-1LL,0LL,1LL,800000000LL}) {
        const auto gateway=[a](long long t){return t*a/1000000;};
        const auto robot=[b,off](long long t){return t*b/1000000+off;};
        const auto arrival=base+downlink+service+uplink;
        sab::Frame f{};
        f.kind=sab::state; f.robot_epoch=f.controller_epoch=f.seq=1; f.flags=1;
        f.t0=gateway(base); f.s1=robot(base+downlink); f.s2=robot(base+downlink+service);
        sab::ClockWindow g{},r{};
        const auto event=base+delta;
        check(sab::gateway_stamp(f,gateway(arrival),robot(event),g),"forward clock");
        check(sab::robot_stamp(f,gateway(arrival),gateway(event),r),"reverse clock");
        check(g.low<=gateway(event) && gateway(event)<=g.high &&
              r.low<=robot(event) && robot(event)<=r.high,"clock oracle enclosure");
        ++clocks;
    }
    auto map=sab::load_map(argv[1]);
    // Replace one row with a synthetic occupied 40 mm cell. Boundary
    // classification is independent of the captured course geometry.
    auto &rt=map.routes[0];
    const auto n=rt.offsets.size();
    rt.peers={1};rt.bounds={0};
    rt.offsets.assign(n,1);rt.offsets[0]=rt.offsets[1]=0;
    using S=sab::GrantStatus;
    int32_t lo[64]{},hi[64]{};
    for(int start=38;start<=42;++start)
    for(int target=37;target<=43;++target) {
        const auto g=map.authorize(0,start,target,lo,hi);
        const auto expected=target<start?S::malformed:start>=40?S::blocked_start:
                            target==start?S::retained:S::granted;
        check(g.status==expected,"integer cell end or malformed start");
        if(start<40 && target>=40) check(g.end_mm==39,"inward last millimetre");
        ++cells;
    }
    lo[1]=1;
    check(map.authorize(0,0,0,lo,hi).status==S::malformed,"peer empty interval rejected");
    lo[1]=hi[1]=800;
    check(map.authorize(0,39,41,lo,hi).end_mm==41,"qualified adjacent cell");
    cells+=2;
    uint64_t first;
    {sab::Incarnation a(argv[2]);first=a.epoch();
     try {sab::Incarnation duplicate(argv[2]);check(false,"second writer");}
     catch(const std::system_error &) {++epochs;}}
    {sab::Incarnation a(argv[2]);check(a.epoch()==first+1,"incarnation rollback");++epochs;}
    sab::Watchdog wd(0,1);
    sab::Frame q{},state{},command{};
    q.kind=sab::probe;q.flags=1;q.controller_epoch=1;q.seq=UINT64_MAX;
    check(wd.reply(q,{},9,9,state),"last sequence reply");
    command=state;command.kind=sab::command;command.valid_until=15;
    check(wd.apply(command,10) && wd.active(14) && !wd.active(15) && !wd.active(16)
          && !wd.active(14),"inclusive expiry and backwards fault");
    epochs+=4;
    std::printf("%d,%d,%d\n",clocks,cells,epochs);
}
