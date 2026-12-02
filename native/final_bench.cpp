#include "final_kernel.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <vector>

namespace {
using Begin = void (*)();
using End = void (*)(uint64_t *, uint64_t *);
constexpr int kMaxN = 64, kMaxCells = 65535;
struct Map {
    std::vector<uint32_t> offsets;
    std::vector<fb_interval> edges;
    size_t bytes() const { return sizeof(uint32_t)*offsets.size() + sizeof(fb_interval)*edges.size(); }
};
struct State {
    int32_t tick = 0, checksum = 0;
    std::vector<int32_t> last, reward, request, lower, upper;
    std::vector<uint8_t> mask;
    std::vector<double> speed;
    std::vector<Map> paths;
    explicit State(int n) : last(n), reward(n), request(n), lower(n+1), upper(n+1),
                            mask(n,1), speed(n), paths(n) {}
    size_t caller_bytes() const {
        const size_t n = mask.size();
        size_t total = sizeof(*this) + n * (5*sizeof(int32_t)
                     +sizeof(uint8_t)+sizeof(double)+sizeof(Map)) + 2*sizeof(int32_t);
        for (const auto &p : paths) total += p.bytes();
        return total;
    }
    int step() {
        const int n = static_cast<int>(mask.size());
        ++tick;
        for (int i=0; i<n; ++i) {
            reward[i] = fb_progress_value((tick+17*i)%250,tick%14,80000000,
                                          200+i,i==0,0,.84,40000000);
            request[i] = tick - (i%4);
            if (fb_reachable(40*((tick+i)%60),speed[i],3600,.1,.14,.36,
                             1.25,.84,.04,&lower[i],&upper[i])) return -1;
            lower[i] /= 40;
            upper[i] /= 40;
        }
        int id = fb_grant(n,last.data(),reward.data(),mask.data(),tick,1);
        if (id < 0) return -1;
        const int other = (id+1)%n;
        const int repeat = fb_copy(reward[id],reward[other],810,650,1);
        if (repeat && tick%5 == 0) id=other;
        last[id]=tick;
        const int holder = fb_token(n,request.data(),mask.data());
        if (holder<0) return -1;
        int end=0;
        // One delivered authority plus two compound-reservation checks.
        for (int actor : {id,holder,(holder+1)%n}) {
            const auto &p=paths[actor];
            const auto cells=static_cast<uint32_t>(p.offsets.size()-1);
            end=fb_authorize(40*lower[actor],40*(cells-1),40*(cells-1),40,
                             cells,p.offsets.data(),static_cast<uint32_t>(p.edges.size()),p.edges.data(),
                             n+1,lower.data(),upper.data());
            if (end < 0) return -1;
        }
        for (int i=0; i<n; ++i)
            speed[i]=fb_speed_step(speed[i],.002*(end%100+1),tick%13!=i%13 ? .84 : 0.,1.25,.04);
        checksum = (checksum + id + end) % 100000;
        return 0;
    }
};
void fail(const char *reason) { std::fprintf(stderr,"%s\n",reason); std::exit(2); }
void read_bytes(void *ptr,size_t size,size_t count) {
    if (count && std::fread(ptr,size,count,stdin)!=count) fail("incomplete benchmark map");
}
}
int main(int argc,char **argv) {
    if (argc==2 && std::strcmp(argv[1],"--load")==0) {
        volatile uint64_t k=1;
        for (;;) k=(k*48271u)%2147483647u;
    }
    if (argc!=2) fail("expected repetitions");
    const int reps=std::atoi(argv[1]);
    if (reps<1 || reps>100000) fail("invalid repetitions");
    int32_t n;
    read_bytes(&n,sizeof(n),1);
    if (n<2 || n>kMaxN) fail("bad actor count");
    State s(n);
    for (auto &p:s.paths) {
        uint32_t cells,entries;
        read_bytes(&cells,sizeof(cells),1);
        read_bytes(&entries,sizeof(entries),1);
        if (!cells || cells>kMaxCells || entries>kMaxCells*kMaxN) fail("bad map extents");
        p.offsets.resize(cells+1);
        p.edges.resize(entries);
        read_bytes(p.offsets.data(),sizeof(uint32_t),p.offsets.size());
        read_bytes(p.edges.data(),sizeof(fb_interval),entries);
    }
    auto begin=reinterpret_cast<Begin>(dlsym(RTLD_DEFAULT,"sa_probe_begin"));
    auto end=reinterpret_cast<End>(dlsym(RTLD_DEFAULT,"sa_probe_end"));
    if (!begin || !end) fail("allocation probe missing");
    uint64_t calls,bytes;
    void *(*volatile allocate)(size_t)=std::malloc;
    begin();
    void *control=allocate(37);
    end(&calls,&bytes);
    std::free(control);
    if (!calls || bytes<37) fail("probe missed calibration");
    std::printf("calibration,%llu,%llu\n",(unsigned long long)calls,(unsigned long long)bytes);
    std::vector<int64_t> elapsed(reps+1);
    uint64_t events=0,requested=0;
    for (int r=0; r<=reps; ++r) {
        begin();
        const auto t0=std::chrono::steady_clock::now();
        if (s.step()!=0) fail("bad decision");
        const auto t1=std::chrono::steady_clock::now();
        end(&calls,&bytes);
        elapsed[r]=std::chrono::duration_cast<std::chrono::nanoseconds>(t1-t0).count();
        events+=calls;
        requested+=bytes;
    }
    if (events || requested) fail("nonzero step allocations");
    size_t maps=0;
    for (const auto &p:s.paths) maps+=p.bytes();
    std::printf("state,%zu,%zu,%llu,%llu,%d\n",s.caller_bytes(),maps,
                (unsigned long long)events,(unsigned long long)requested,s.checksum);
    for (auto t:elapsed) std::printf("%lld\n",static_cast<long long>(t));
}
