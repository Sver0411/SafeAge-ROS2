#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

namespace sab {
constexpr unsigned capacity=64, frame_size=112;
constexpr int64_t billion=1000000000, max_lease=800000000, stamp_limit=INT64_C(1)<<60;
using Wide = __int128;
enum Kind : uint8_t { probe=1, state=2, command=3, brake=4 };
using Bytes=std::array<uint8_t,frame_size>;
struct Frame {
    uint8_t kind{}, robot{}, flags{};
    uint64_t controller_epoch{}, robot_epoch{}, seq{}, ack{};
    int64_t t0{}, s1{}, s2{}, valid_until{};
    int32_t x{},y{},vx{},vy{},ax{},ay{},endpoint_mm{};
    uint16_t segment{},speed_limit_mm_s{};
    int32_t progress_mm{};
};
inline bool stamp(int64_t s) { return s>=-stamp_limit && s<=stamp_limit; }
inline bool valid(const Frame &f) {
    if (f.kind<probe || f.kind>brake || f.robot>=capacity || f.flags>1 ||
        !f.seq || !f.controller_epoch || (!f.robot_epoch && f.kind!=probe) ||
        !stamp(f.t0) || !stamp(f.s1) || !stamp(f.s2) || !stamp(f.valid_until)) return false;
    if (f.kind==probe) return !f.s1 && !f.s2 && !f.valid_until;
    if (f.s1>f.s2) return false;
    if (f.kind==state) return !f.valid_until;
    return f.valid_until>f.s2 && f.valid_until-f.s2<=max_lease;
}
inline void put(Bytes &b,unsigned at,uint64_t v,unsigned n) {
    while (n) { b[at+--n]=uint8_t(v); v>>=8; }
}
inline uint64_t get(const Bytes &b,unsigned at,unsigned n) {
    uint64_t v=0;
    for (unsigned i=0;i<n;++i) v=(v<<8)|b[at+i];
    return v;
}
template<class Signed,class Unsigned> inline Signed signed_bits(Unsigned u) {
    static_assert(sizeof(Signed)==sizeof(Unsigned));
    Signed s; std::memcpy(&s,&u,sizeof s); return s;
}
inline uint32_t crc(const Bytes &b) {
    uint32_t v=~uint32_t{};
    for (unsigned i=0;i<108;++i) {
        v^=b[i];
        for (unsigned j=0;j<8;++j) v=(v>>1)^(0xedb88320U & (0U-(v&1U)));
    }
    return ~v;
}
inline Bytes encode(const Frame &f) {
    Bytes b{};
    std::memcpy(b.data(),"SAB2",4);
    b[4]=2; b[5]=f.kind; b[6]=f.flags; b[7]=f.robot;
    unsigned i=8;
    for (auto v:{f.controller_epoch,f.robot_epoch,f.seq,f.ack}) {put(b,i,v,8);i+=8;}
    for (auto v:{f.t0,f.s1,f.s2,f.valid_until}) {put(b,i,uint64_t(v),8);i+=8;}
    for (auto v:{f.x,f.y,f.vx,f.vy,f.ax,f.ay,f.endpoint_mm}) {put(b,i,uint32_t(v),4);i+=4;}
    put(b,100,f.segment,2); put(b,102,f.speed_limit_mm_s,2);
    put(b,104,uint32_t(f.progress_mm),4); put(b,108,crc(b),4);
    return b;
}
inline bool decode(const uint8_t *p,size_t n,Frame &f) {
    if (!p || n!=frame_size || std::memcmp(p,"SAB2",4) || p[4]!=2) return false;
    Bytes b; std::memcpy(b.data(),p,b.size());
    if (crc(b)!=get(b,108,4)) return false;
    Frame v{};
    v.kind=b[5];v.flags=b[6];v.robot=b[7];
    unsigned i=8;
    for (auto *u:{&v.controller_epoch,&v.robot_epoch,&v.seq,&v.ack}) {*u=get(b,i,8);i+=8;}
    for (auto *s:{&v.t0,&v.s1,&v.s2,&v.valid_until}) {*s=signed_bits<int64_t>(get(b,i,8));i+=8;}
    for (auto *s:{&v.x,&v.y,&v.vx,&v.vy,&v.ax,&v.ay,&v.endpoint_mm}) {
        *s=signed_bits<int32_t>(uint32_t(get(b,i,4)));i+=4;
    }
    v.segment=get(b,100,2); v.speed_limit_mm_s=get(b,102,2);
    v.progress_mm=signed_bits<int32_t>(uint32_t(get(b,104,4)));
    if (!valid(v)) return false;
    f=v; return true;
}
inline int64_t ceil_div(Wide a,int64_t b) {return int64_t(a/b+(a%b>0));}
inline int64_t floor_div(Wide a,int64_t b) {return int64_t(a/b-(a%b<0));}
inline int64_t age_upper(int64_t t0,int64_t s1,int64_t s2,int64_t t3,int64_t sample,
                         int64_t arrival,int64_t now,int64_t ppb=100000) {
    for (auto t:{t0,s1,s2,t3,sample,arrival,now}) if(!stamp(t)) return -1;
    if (ppb<0 || ppb>10000000 || t0>t3 || t3>now || s1>s2 || arrival>now) return -1;
    const int64_t slow=billion-ppb, fast=billion+ppb;
    if (Wide(s2-s1)*slow>Wide(t3-t0+4)*fast) return -1;
    const int64_t a=sample-s1,b=sample-s2;
    const auto lo=t0-4+floor_div(Wide(a)*(a>=0?slow:fast),a>=0?fast:slow);
    const auto hi=std::min(arrival+1,t3+4+ceil_div(Wide(b)*(b>=0?fast:slow),b>=0?slow:fast));
    return lo>hi ? -1 : ceil_div(Wide(std::max<int64_t>(0,now+1-lo))*billion,slow);
}
inline int64_t steady_ns() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}
// A reset fences every in-flight offer. Boot epochs must be durably increasing.
// A valid new probe by itself never extends an actuator deadline.
class Watchdog {
    uint8_t id_;
    uint64_t boot_,controller_=0, offered_=0,accepted_=0;
    int64_t source_=0, echo_=0, last_=-stamp_limit, expiry_=0;
    bool enabled_=false, clock_fault_=false;
    Frame decision_{},cached_{};
    bool clock(int64_t now) {
        if (!stamp(now) || now<last_) {clock_fault_=true;enabled_=false;}
        last_=now; return !clock_fault_;
    }
public:
    Watchdog(uint8_t id,uint64_t boot):id_(id),boot_(boot) {}
    bool apply(const Frame &in,int64_t now) {
        if (!clock(now) || !valid(in) || in.robot!=id_ || in.robot_epoch!=boot_ ||
            in.controller_epoch!=controller_ || in.seq!=offered_ || in.seq<=accepted_ ||
            in.s2!=source_ || in.s1!=cached_.s1 || in.flags!=cached_.flags || in.t0!=echo_ || (in.kind!=command && in.kind!=brake) ||
            now<source_ || now>=in.valid_until) return false;
        accepted_=in.seq;expiry_=in.valid_until;decision_=in;enabled_=in.kind==command;
        return true;
    }
    bool reply(const Frame &q,Frame measured,int64_t s1,int64_t s2,Frame &out) {
        if (!clock(s1) || s2<s1 || !clock(s2) || !valid(q) || q.robot!=id_ ||
            q.kind!=probe || !boot_ || q.controller_epoch<controller_ ||
            (q.robot_epoch && q.robot_epoch!=boot_)) return false;
        if (q.controller_epoch!=controller_) {
            controller_=q.controller_epoch;enabled_=false;offered_=0;accepted_=0;
        }
        if(q.seq==offered_ && q.t0==echo_ && cached_.flags==q.flags) {out=cached_;return true;}
        if (q.seq<=offered_) return false;
        offered_=q.seq;source_=s2;echo_=q.t0;
        measured.kind=state;measured.robot=id_;measured.controller_epoch=controller_;
        measured.robot_epoch=boot_;measured.seq=offered_;measured.ack=accepted_;
        measured.t0=q.t0;measured.s1=s1;measured.s2=s2;measured.valid_until=0;
        measured.flags=q.flags;
        if (!valid(measured)) return false;
        cached_=measured;out=cached_;return true;
    }
    bool active(int64_t now) {
        if (!clock(now) || now>=expiry_) enabled_=false;
        return enabled_;
    }
    const Frame &decision() const {return decision_;}
};
// All positions in millimetres, speeds in mm/s, time in whole upper milliseconds.
// This disk contains arbitrary switches of acceleration of norm <= A through h,
// then a guaranteed straight braking trajectory of arc length <= w^2/(2B).
struct Disk {int64_t x{},y{},r{};};
struct Limits {
    int64_t xmin=-5000,xmax=5000,ymin=-5000,ymax=5000;
    int64_t a=1350,v=860,b=1350,r=160,clearance=60,error=2;
};
inline uint64_t sqrt_up(uint64_t n) {
    uint64_t r=static_cast<uint64_t>(std::sqrt(static_cast<double>(n)));
    while (Wide(r)*r<n) ++r;
    while (r && Wide(r-1)*(r-1)>=n) --r;
    return r;
}
inline bool stopping_disk(const Frame &f,int64_t age_ms,int64_t horizon_ms,
                          const Limits &c,Disk &d) {
    if (age_ms<0 || age_ms>1000000 || horizon_ms<0 || horizon_ms>2000 ||
        c.a<=0 || c.b<=0 || c.v<=0 || c.a>1000000 || c.v>1000000 ||
        c.r<0 || c.error<0 || c.r>1000000 || c.error>1000000) return false;
    const int64_t t=age_ms+horizon_ms;
    const uint64_t norm_sq=uint64_t(Wide(f.vx)*f.vx+Wide(f.vy)*f.vy);
    // Transmitted component velocities round to nearest mm/s: add 1 mm/s in norm.
    const auto v=std::min<int64_t>(c.v,sqrt_up(norm_sq)+1);
    const auto w=std::min(c.v,v+ceil_div(Wide(c.a)*t,1000));
    const auto travel=std::min(ceil_div(Wide(c.v)*t,1000),
                               ceil_div(Wide(2000)*v*t+Wide(c.a)*t*t,2000000));
    d={f.x,f.y,c.r+c.error+2+travel+ceil_div(Wide(w)*w,2*c.b)};
    return true;
}
inline bool separated(const Disk &d,const Disk &o,int64_t reserve) {
    const Wide dx=Wide(d.x)-o.x,dy=Wide(d.y)-o.y,r=Wide(d.r)+o.r+reserve;
    return dx*dx+dy*dy>=r*r;
}
inline bool fits(const Disk &d,const Limits &c) {
    return std::min({d.x-c.xmin,c.xmax-d.x,d.y-c.ymin,c.ymax-d.y})>=d.r+c.clearance;
}
} // namespace sab
