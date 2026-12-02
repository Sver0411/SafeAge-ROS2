#include "route_actuator.hpp"
#include "route_commission.hpp"
#include <atomic>
#include <cstdio>
#include <dlfcn.h>
#include <memory>
#include <sys/resource.h>

static void *(*volatile allocate)(size_t) = std::malloc;

int main(int argc,char **argv) {
    if(argc!=3) return 2;
    const int workers=std::atoi(argv[2]);
    if(workers<0 || workers>16) return 2;
    const auto sa_probe_begin=reinterpret_cast<void (*)()>(dlsym(RTLD_DEFAULT,"sa_probe_begin"));
    const auto sa_probe_end=reinterpret_cast<void (*)(uint64_t *,uint64_t *)>(dlsym(RTLD_DEFAULT,"sa_probe_end"));
    if(!sa_probe_begin || !sa_probe_end) return 3;
    uint64_t calls=0,bytes=0;
    sa_probe_begin();
    auto mem=allocate(123);
    sa_probe_end(&calls,&bytes);
    std::free(mem);
    if(!calls || bytes<123) return 3;
    std::atomic<bool> stop{false};
    const auto map_start=sab::steady_ns();
    const auto map=sab::load_map(argv[1]);
    const auto map_time=sab::steady_ns()-map_start;
    if(map.count!=64) return 4;
    uint64_t entries=0, storage=sizeof(map);
    for(const auto &r:map.routes) {
        storage+=(r.x.capacity()+r.y.capacity())*sizeof(double)+r.offsets.capacity()*sizeof(uint32_t)
                 +r.peers.capacity()+r.bounds.capacity()*sizeof(uint32_t);
        entries+=r.peers.size();
    }
    auto gateway=std::make_unique<sab::RouteGateway>(map,1,1,sab::steady_ns(),false);
    std::array<std::unique_ptr<sab::RouteActuator>,64> actors;
    const auto launch=sab::steady_ns();
    for(unsigned i=0;i<map.count;++i) actors[i]=std::make_unique<sab::RouteActuator>(map,i,1,0);
    const auto actor_start=sab::steady_ns()-launch;
    std::vector<std::thread> threads;
    for(int i=0;i<workers;++i) threads.emplace_back([&stop,i]{
        volatile uint64_t x=i+1;
        while(!stop) for(int j=0;j<4096;++j) x=x*1664525+1013904223;
    });
    struct Tick {
        int64_t timer,poll,reply,decide,commit,chain;
        uint64_t calls,bytes;
        bool sent;
    };
    std::array<Tick,160> samples{};
    auto release=std::chrono::steady_clock::now();
    for(auto &record:samples) {
        std::this_thread::sleep_until(release);
        const auto t0=sab::steady_ns();
        sa_probe_begin();
        sab::Frame p=gateway->poll(t0),s{},c{},unused{};
        const auto wire=sab::encode(p);
        sab::Frame decoded;
        const auto t1=sab::steady_ns();
        const bool reply=sab::valid(p) && sab::decode(wire.data(),wire.size(),decoded) &&
                         actors[p.robot]->exchange(decoded,s);
        const auto t2=sab::steady_ns();
        const bool issued=reply && gateway->receive(s,t2,c);
        const auto t3=sab::steady_ns();
        if(issued) {
            const auto data=sab::encode(c);
            if(sab::decode(data.data(),data.size(),decoded)) actors[p.robot]->exchange(decoded,unused);
        }
        const auto t4=sab::steady_ns();
        sa_probe_end(&calls,&bytes);
        const auto scheduled=std::chrono::duration_cast<std::chrono::nanoseconds>(release.time_since_epoch()).count();
        record={t0-scheduled,t1-t0,t2-t1,t3-t2,t4-t3,t4-scheduled,calls,bytes,issued};
        release=std::chrono::steady_clock::time_point(std::chrono::nanoseconds(t0+sab::slot_ns));
    }
    stop=true;
    for(auto &thread:threads) thread.join();
    rusage usage{};
    getrusage(RUSAGE_SELF,&usage);
#ifdef __APPLE__
    const auto rss=usage.ru_maxrss;
#else
    const auto rss=usage.ru_maxrss*1024;
#endif
    std::printf("%lld,%lld,%llu,%llu,%zu,%zu,%ld\n",(long long)map_time,(long long)actor_start,
        (unsigned long long)entries,(unsigned long long)storage,sizeof(*gateway),sizeof(*actors[0]),long(rss));
    std::puts("wake_ns,poll_ns,report_ns,decision_ns,commit_ns,scheduled_chain_ns,heap_calls,heap_bytes,issued");
    for(auto r:samples)
        std::printf("%lld,%lld,%lld,%lld,%lld,%lld,%llu,%llu,%d\n",(long long)r.timer,(long long)r.poll,
            (long long)r.reply,(long long)r.decide,(long long)r.commit,(long long)r.chain,
            (unsigned long long)r.calls,(unsigned long long)r.bytes,int(r.sent));
}
