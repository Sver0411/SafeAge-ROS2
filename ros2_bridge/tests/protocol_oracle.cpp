// Narrow test ABI used by an independent rational-clock and wire oracle.
#include "controller.hpp"
extern "C" {
int64_t test_age(int64_t t0,int64_t s1,int64_t s2,int64_t t3,int64_t sample,int64_t arrival,int64_t now,int64_t ppb) {
    return sab::age_upper(t0,s1,s2,t3,sample,arrival,now,ppb);
}
int test_wire(const uint8_t *b,size_t n,uint8_t *out,int64_t *fields) {
    sab::Frame f;
    if(!sab::decode(b,n,f)) return 0;
    const auto copy=sab::encode(f); std::memcpy(out,copy.data(),copy.size());
    int64_t v[]={f.kind,f.robot,f.flags,int64_t(f.controller_epoch),int64_t(f.robot_epoch),
                 int64_t(f.seq),int64_t(f.ack),f.t0,f.s1,f.s2,f.valid_until,f.x,f.y,
                 f.vx,f.vy,f.ax,f.ay,f.endpoint_mm,f.segment,f.speed_limit_mm_s,f.progress_mm};
    std::memcpy(fields,v,sizeof v);return 1;
}
int64_t test_radius(int32_t vx,int32_t vy,int64_t age,int64_t h) {
    sab::Limits c{};sab::Frame f{};f.vx=vx;f.vy=vy;sab::Disk d{};
    if(!sab::stopping_disk(f,age,h,c,d)) return -1;
    return d.r;
}
int test_gap(int64_t a,int64_t b,int64_t dx,int64_t dy,int64_t clearance) {
    return sab::separated({0,0,a},{dx,dy,b},clearance);
}
}
