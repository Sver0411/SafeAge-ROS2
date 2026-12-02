#pragma once
#include "final_kernel.h"
#include "protocol.hpp"
#include <istream>
#include <string>
#include <vector>

namespace sab {
constexpr int32_t route_cell_mm=40;
constexpr int64_t slot_ns=40000000, brake_lead_ns=2000204;
constexpr uint16_t route_speed_mm=856;
constexpr double route_accel=1.35-(1+4/2.71828182845904523536)*.02;
constexpr int64_t full_brake_ns=700000000;
constexpr int32_t position_error_mm=2, release_hysteresis_mm=45;

enum class GrantStatus { granted, retained, blocked_start, malformed };
struct RouteGrant { GrantStatus status; int32_t end_mm; };

struct RouteMap {
    struct Route {
        int32_t tag{}, end{}, bay{}, exit{};
        std::vector<double> x,y;
        std::vector<uint32_t> offsets;
        std::vector<uint8_t> peers;
        std::vector<uint32_t> bounds;
    };
    unsigned count{};
    bool ordered{};
    std::array<Route,capacity> routes;

    // Compact structure of arrays: one byte/peer and two packed 16-bit ends.
    RouteGrant authorize(unsigned i, int32_t start, int32_t ask,
                         const int32_t *lower, const int32_t *upper) const {
        using G=GrantStatus;
        if (i>=count || start<0 || ask<start || ask>routes[i].end) return {G::malformed,-1};
        for (unsigned j=0;j<count;++j) {
            if (j!=i && (lower[j]<0 || lower[j]>upper[j] || upper[j]>routes[j].end))
                return {G::malformed,-1};
        }
        const auto &r=routes[i];
        for (int32_t k=start/route_cell_mm;k<=ask/route_cell_mm;++k) {
            for (uint32_t z=r.offsets[k];z<r.offsets[k+1];++z) {
                const auto j=r.peers[z];
                const auto interval=r.bounds[z];
                if (j==count || (lower[j]/route_cell_mm<=int32_t(interval>>16) &&
                                 upper[j]/route_cell_mm>=int32_t(interval&65535))) {
                    if(k==start/route_cell_mm) return {G::blocked_start,-1};
                    return {G::granted,k*route_cell_mm-1};
                }
            }
        }
        return {ask==start?G::retained:G::granted,ask};
    }

    static RouteMap read(std::istream &in) {
        RouteMap map;
        std::string version;
        int ordered;
        if (!(in>>version>>map.count>>ordered) || version!="SAB-ROUTE-1" || map.count<1 ||
            map.count>capacity || ordered<0 || ordered>1)
            throw std::invalid_argument("invalid commissioned map header");
        map.ordered=ordered!=0;
        for (unsigned i=0;i<map.count;++i) {
            auto &r=map.routes[i];
            unsigned points;
            if (!(in>>r.tag>>r.end>>r.bay>>r.exit>>points) || r.tag<=0 || r.bay<0 ||
                r.bay>=r.exit || r.exit+60LL>r.end || r.end>2621399 || points<2 || points>65)
                throw std::invalid_argument("invalid route header");
            double length=0;
            for (unsigned j=0;j<points;++j) {
                double x,y;
                if (!(in>>x>>y) || !std::isfinite(x) || !std::isfinite(y) || std::abs(x)>1000 || std::abs(y)>1000)
                    throw std::invalid_argument("invalid route point");
                if(j) {
                    const auto step=std::hypot(x-r.x.back(),y-r.y.back());
                    if(step<.001) throw std::invalid_argument("route knot too close");
                    length+=step;
                }
                r.x.push_back(x);r.y.push_back(y);
            }
            if (std::abs(r.end-1000*length)>1.000001)
                throw std::invalid_argument("route endpoint does not match map");
            const unsigned cells=r.end/route_cell_mm+1;
            r.offsets.reserve(cells+1);
            for (unsigned k=0;k<cells;++k) {
                r.offsets.push_back(static_cast<uint32_t>(r.peers.size()));
                unsigned entries;
                if (!(in>>entries) || entries>map.count)
                    throw std::invalid_argument("invalid row size");
                int previous=-1;
                for (unsigned j=0;j<entries;++j) {
                    unsigned peer,lo,hi;
                    if (!(in>>peer>>lo>>hi) || peer>map.count || peer==i || int(peer)<=previous ||
                        lo>hi || hi>65535 || (peer==map.count && hi!=0))
                        throw std::invalid_argument("invalid conflict entry");
                    previous=static_cast<int>(peer);
                    r.peers.push_back(static_cast<uint8_t>(peer));
                    r.bounds.push_back(lo+(hi<<16));
                }
            }
            r.offsets.push_back(static_cast<uint32_t>(r.peers.size()));
            r.peers.shrink_to_fit();
            r.bounds.shrink_to_fit();
        }
        if(in>>version) throw std::invalid_argument("trailing commissioned map data");
        for (unsigned i=0;i<map.count;++i)
            for (unsigned j=0;j<map.routes[i].peers.size();++j) {
                const auto peer=map.routes[i].peers[j];
                if(peer<map.count && map.routes[i].bounds[j]>>16>
                     static_cast<uint32_t>(map.routes[peer].end/route_cell_mm))
                    throw std::invalid_argument("conflict cell beyond peer route");
            }
        std::array<int32_t,capacity> parked{};
        for (unsigned i=0;i<map.count;++i)
            if(map.authorize(i,0,0,parked.data(),parked.data()).status!=GrantStatus::retained)
                throw std::invalid_argument("conflicting commissioned footprint");
        return map;
    }
};

// Bounds a robot-clock event on the gateway's clock. A future event is
// deliberately not clipped to arrival. Use wide signed arithmetic across zero.
struct ClockWindow { int64_t low, high; };
inline bool gateway_stamp(const Frame &f,int64_t t3,int64_t event,ClockWindow &out,
                          int64_t ppb=100000) {
    if (!valid(f) || !stamp(t3) || !stamp(event) || f.t0>t3 || ppb<0 || ppb>10000000)
        return false;
    const auto slow=billion-ppb,fast=billion+ppb;
    if (Wide(f.s2-f.s1)*slow>Wide(t3-f.t0+4)*fast) return false;
    const auto a=event-f.s1,b=event-f.s2;
    out={f.t0-4+floor_div(Wide(a)*(a>=0?slow:fast),a>=0?fast:slow),
         t3+4+ceil_div(Wide(b)*(b>=0?fast:slow),b>=0?slow:fast)};
    return out.low<=out.high;
}
inline bool robot_stamp(const Frame &f,int64_t t3,int64_t event,ClockWindow &out,
                        int64_t ppb=100000) {
    if (!valid(f) || !stamp(t3) || !stamp(event) || f.t0>t3 || ppb<0 || ppb>10000000)
        return false;
    const auto slow=billion-ppb,fast=billion+ppb;
    if (Wide(f.s2-f.s1)*slow>Wide(t3-f.t0+4)*fast) return false;
    const auto a=event-t3,b=event-f.t0;
    out={f.s2-4+floor_div(Wide(a)*(a>=0?slow:fast),a>=0?fast:slow),
         f.s1+4+ceil_div(Wide(b)*(b>=0?fast:slow),b>=0?slow:fast)};
    return out.low<=out.high;
}

inline void set_gateway_receive(Frame &f,int64_t now) {
    const uint64_t bits=static_cast<uint64_t>(now);
    f.x=signed_bits<int32_t>(static_cast<uint32_t>(bits>>32));
    f.y=signed_bits<int32_t>(static_cast<uint32_t>(bits));
}

class RouteGateway {
    struct Issuance { uint64_t seq{}; int64_t safe_after{}; int32_t end{}; };
    struct Stream {
        int32_t lower{},upper{},sample_upper{};
        int64_t attempted{},requested{};
        uint64_t seq{},observed{},watermark{};
        int64_t sent{};
        unsigned clear{},recovered{};
        bool owner{},done{};
        std::array<Issuance,32> possible{};
    };
    const RouteMap &map_;
    uint64_t epoch_, robot_epoch_;
    int64_t next_slot_=0, last_=-stamp_limit, recovery_start_;
    bool recovering_, fault_=false;
    std::array<Stream,capacity> actors_{};

    void footprints(int32_t *lo,int32_t *hi) const {
        for (unsigned i=0;i<map_.count;++i) {
            const auto &s=actors_[i];
            lo[i]=s.lower;hi[i]=s.upper;
            if(s.owner && s.clear<2) {
                lo[i]=std::min(lo[i],map_.routes[i].exit);
                hi[i]=std::max(hi[i],map_.routes[i].exit+60);
            }
        }
    }
    bool clock(int64_t now) {
        fault_|=!stamp(now) || now<last_;
        last_=now;
        return !fault_;
    }
    bool recover() {
        if (!recovering_) return true;
        std::array<int32_t,capacity> lo{},hi{};
        for (unsigned i=0;i<map_.count;++i) {
            const auto &s=actors_[i];
            if(s.recovered<2) return false;
            lo[i]=s.lower; hi[i]=s.sample_upper;
        }
        for (unsigned i=0;i<map_.count;++i) {
            const auto g=map_.authorize(i,lo[i],hi[i],lo.data(),hi.data());
            if(g.end_mm!=hi[i]) return false;
        }
        for(unsigned i=0;i<map_.count;++i) {
            auto &s=actors_[i];
            const auto &r=map_.routes[i];
            s.upper=hi[i];
            // Inherit occupancy when a robot can still be anywhere between
            // the entry and release plane. Two newer reports are still needed.
            s.owner=!map_.ordered && hi[i]>r.bay && lo[i]<r.exit+release_hysteresis_mm;
            s.done=lo[i]>=r.exit+release_hysteresis_mm;
            s.watermark=s.observed;
        }
        recovering_=false;
        return true;
    }
public:
    RouteGateway(const RouteMap &map,uint64_t epoch,uint64_t robot_epoch,int64_t began,bool recover_occupied)
        :map_(map),epoch_(epoch),robot_epoch_(robot_epoch),recovery_start_(began+max_lease+full_brake_ns+slot_ns),
         recovering_(recover_occupied) {
        if (!epoch || !robot_epoch || !stamp(began)) throw std::invalid_argument("invalid commissioning epoch");
        for(unsigned i=0;i<map.count;++i) {
            actors_[i].attempted=began-slot_ns*map.count;
            if(recovering_) actors_[i].upper=map.routes[i].end;
        }
    }
    bool recovering() const {return recovering_;}
    bool owns(unsigned i) const {return i<map_.count && actors_[i].owner;}
    bool released(unsigned i) const {return i<map_.count && actors_[i].done;}
    unsigned owners() const {
        unsigned n=0;
        for(unsigned i=0;i<map_.count;++i) n+=actors_[i].owner;
        return n;
    }
    Frame poll(int64_t now) {
        if(!clock(now) || now<next_slot_) return {};
        next_slot_=now+slot_ns;
        unsigned i=0;
        for(unsigned j=1;j<map_.count;++j)
            if(actors_[j].attempted<actors_[i].attempted) i=j;
        auto &s=actors_[i];
        if(s.seq==UINT64_MAX) {fault_=true;return {};}
        s.attempted=s.sent=now;
        Frame out{};
        out.kind=probe;out.flags=1;out.robot=i;out.controller_epoch=epoch_;
        out.robot_epoch=robot_epoch_;out.seq=++s.seq;out.t0=now;out.endpoint_mm=map_.routes[i].tag;
        return out;
    }
    bool receive(const Frame &f,int64_t now,Frame &out) {
        if(!clock(now) || !valid(f) || f.kind!=state || f.flags!=1 || f.robot>=map_.count ||
            f.controller_epoch!=epoch_ || f.robot_epoch!=robot_epoch_) return false;
        const unsigned i=f.robot;
        auto &s=actors_[i];
        const auto &r=map_.routes[i];
        ClockWindow sample{};
        if(f.endpoint_mm!=r.tag || f.seq!=s.seq || f.seq<=s.observed || f.t0!=s.sent || f.ack>=f.seq ||
           f.progress_mm<0 || f.progress_mm>r.end || f.segment+1U>=r.x.size() ||
           std::abs(int64_t(f.vx))>route_speed_mm+2 || std::abs(int64_t(f.vy))>route_speed_mm+2 ||
           !gateway_stamp(f,now,f.s2,sample) || now-sample.low>slot_ns)
            return false;
        s.observed=f.seq;
        s.lower=std::max(s.lower,f.progress_mm-position_error_mm);
        s.sample_upper=std::min(r.end,f.progress_mm+position_error_mm);
        if(recovering_) {
            if(sample.low>=recovery_start_ && f.vx==0 && f.vy==0) ++s.recovered;
            else s.recovered=0;
            if(!recover()) return false;
        }
        int64_t possible_end=sample.low;
        int32_t union_end=s.sample_upper;
        for(auto &issue:s.possible) {
            if(issue.seq && sample.low>=issue.safe_after) issue={};
            if(issue.seq) {
                possible_end=std::max(possible_end,issue.safe_after);
                union_end=std::max(union_end,issue.end);
            }
        }
        const int64_t possible_ns=std::max<int64_t>(0,possible_end-sample.low);
        // Rate/sampling cushion. A still-live, uninstalled grant remains in
        // the union. The global speed cap also bounds every retained suffix.
        const int64_t advance=ceil_div(Wide(possible_ns)*(route_speed_mm+2),billion);
        s.upper=static_cast<int32_t>(std::min<int64_t>(union_end,s.sample_upper+advance));
        if(s.owner && f.seq>s.watermark) {
            s.clear=s.lower>=r.exit+release_hysteresis_mm?s.clear+1:0;
            if(s.clear>=2) {s.owner=false;s.done=true;}
        }
        if(!map_.ordered && !s.owner && !s.done && s.lower>=r.bay-800 && !s.requested)
            s.requested=now;
        std::array<int32_t,capacity> lo{},hi{};
        if(!map_.ordered) {
            uint64_t considered=0;
            for(unsigned k=0;k<map_.count;++k) {
                unsigned j=map_.count;
                for(unsigned m=0;m<map_.count;++m)
                    if(!(considered>>m&1U) && actors_[m].requested && !actors_[m].owner && !actors_[m].done &&
                       (j==map_.count || actors_[m].requested<actors_[j].requested)) j=m;
                if(j==map_.count) break;
                considered|=UINT64_C(1)<<j;
                auto &candidate=actors_[j];
                footprints(lo.data(),hi.data());
                const auto cap=map_.routes[j].exit+60;
                if(lo[j]>cap || map_.authorize(j,lo[j],cap,lo.data(),hi.data()).end_mm!=cap) continue;
                candidate.owner=true;candidate.watermark=candidate.observed;candidate.clear=0;
            }
        }
        footprints(lo.data(),hi.data());lo[i]=s.lower;
        const auto cap=(map_.ordered || s.owner || s.done)?r.end:r.bay;
        const auto ask=std::min(cap,f.progress_mm+1040);
        const auto g=map_.authorize(i,s.lower,ask,lo.data(),hi.data());
        if(g.status!=GrantStatus::granted || g.end_mm<=s.lower) return false;
        auto free=std::find_if(s.possible.begin(),s.possible.end(),[](auto x){return !x.seq;});
        if(free==s.possible.end()) return false;
        out=f;
        out.kind=command;out.endpoint_mm=g.end_mm;out.progress_mm=r.tag;
        out.speed_limit_mm_s=route_speed_mm;
        out.valid_until=f.s2+max_lease;
        set_gateway_receive(out,now);
        if(!valid(out)) return false;
        ClockWindow deadline{};
        if(!gateway_stamp(f,now,out.valid_until,deadline)) return false;
        *free={f.seq,deadline.high+full_brake_ns+4,g.end_mm};
        s.upper=std::max(s.upper,g.end_mm);
        return true;
    }
};
}
