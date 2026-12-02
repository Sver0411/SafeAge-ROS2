#pragma once
#include "protocol.hpp"
#include <safeage_interfaces/msg/frame.hpp>
namespace sab {
using Message=safeage_interfaces::msg::Frame;
template<class D,class S> inline void copy_fields(D &d,const S &s) {
    d.kind=s.kind;
    d.flags=s.flags;
    d.robot=s.robot;
    d.controller_epoch=s.controller_epoch;
    d.robot_epoch=s.robot_epoch;
    d.seq=s.seq;
    d.ack=s.ack;
    d.t0=s.t0;
    d.s1=s.s1;
    d.s2=s.s2;
    d.valid_until=s.valid_until;
    d.x=s.x;
    d.y=s.y;
    d.vx=s.vx;
    d.vy=s.vy;
    d.ax=s.ax;
    d.ay=s.ay;
    d.endpoint_mm=s.endpoint_mm;
    d.segment=s.segment;
    d.speed_limit_mm_s=s.speed_limit_mm_s;
    d.progress_mm=s.progress_mm;
}
inline Message typed(const Frame &f) {
    Message m;copy_fields(m,f);m.version=2;
    m.checksum=get(encode(f),108,4);
    return m;
}
inline bool untyped(const Message &m,Frame &f) {
    Frame tmp;copy_fields(tmp,m);
    if(m.version!=2 || !valid(tmp) || get(encode(tmp),108,4)!=m.checksum) return false;
    f=tmp;return true;
}
} // namespace sab
