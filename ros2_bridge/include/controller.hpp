#pragma once
#include "protocol.hpp"
#include "safeage.h"
#include <stdexcept>

// The ROS node and both datagram stacks call this same bounded controller.
// The disk gate protects asynchronous delivery. The B tube selects requested
// acceleration on sample estimates; it is never the only permission to move.
namespace sab {
class Controller {
    struct Slot {Frame pending{},latest{};int64_t arrival{};};
    std::array<Slot,capacity> slots_{};
    std::array<sa_state,capacity> samples_{};
    std::array<sa_vec2,capacity> desired_{},outputs_{};
    std::array<sa_work,capacity> work_{};
    std::array<double,capacity> ages_{},errors_{};
    std::array<Disk,capacity> disks_{};
    size_t n_;
    uint64_t epoch_,seq_=0;
    int64_t last_=-stamp_limit, lease_, lag_, ppb_;
    bool fault_=false;
    Limits limits_;
    bool time(int64_t now) {
        if(!stamp(now) || now<last_) fault_=true;
        last_=now; return !fault_;
    }
public:
    Controller(size_t count,uint64_t epoch,Limits limits={},int64_t lease=40000000,
               int64_t lag=2000000,int64_t ppb=100000)
      :n_(count),epoch_(epoch),lease_(lease),lag_(lag),ppb_(ppb),limits_(limits) {
        if (!n_ || n_>capacity || !epoch_ || lease_<=0 || lease_>max_lease ||
            lag_<0 || lag_>10000000 || ppb_<0 || ppb_>10000000)
            throw std::invalid_argument("invalid fleet, clock, epoch or lease");
        const auto &c=limits_;
        if(c.xmin < -1000000000 || c.xmax > 1000000000 || c.ymin < -1000000000 ||
           c.ymax > 1000000000 || c.xmin>=c.xmax || c.ymin>=c.ymax ||
           c.v<=0 || c.v>65535 || c.b<=0 || c.b>1000000 || c.a<=0 || c.a>1000000 ||
           c.r<0 || c.r>1000000 || c.clearance<0 || c.clearance>1000000 || c.error<0 || c.error>1000000)
            throw std::invalid_argument("invalid limits");
    }
    Frame poll(unsigned id,int64_t now) {
        if(id>=n_ || !time(now) || seq_==UINT64_MAX) return {};
        Frame f{}; f.kind=probe;f.robot=id;f.controller_epoch=epoch_;f.t0=now;f.seq=++seq_;
        slots_[id].pending=f;return f;
    }
    bool receive(const Frame &f,int64_t now,Frame &result) {
        if(!time(now) || !valid(f) || f.kind!=state || f.robot>=n_ || f.flags!=0 ||
           f.controller_epoch!=epoch_) return false;
        auto &s=slots_[f.robot];
        if (!s.pending.seq || f.t0!=s.pending.t0 || f.seq!=s.pending.seq ||
            f.robot_epoch<s.latest.robot_epoch || (f.robot_epoch==s.latest.robot_epoch &&
            (f.seq<=s.latest.seq || f.s2<s.latest.s2)) ||
            age_upper(f.t0,f.s1,f.s2,now,f.s2,now,now,ppb_)<0) return false;
        s.latest=f;s.arrival=now;s.pending={};
        Frame cmd=f;cmd.kind=brake;
        if(f.s2>stamp_limit-lease_) return false;
        cmd.valid_until=f.s2+lease_;
        const auto &c=limits_;
        // Every previously sent frame also uses a source-anchored lease capped
        // by max_lease. Include old and new controller epochs in the same bound.
        const int64_t horizon=ceil_div(ceil_div(Wide(max_lease+2)*billion,billion-ppb_)+lag_,1000000);
        bool ok=true;
        for(size_t i=0;i<n_;++i) {
            const auto &h=slots_[i]; const auto &z=h.latest;
            if (!z.seq) {ok=false;break;}
            int64_t upper=age_upper(z.t0,z.s1,z.s2,h.arrival,z.s2,h.arrival,now,ppb_);
            if (upper<0 || !stopping_disk(z,ceil_div(upper,1000000),horizon,c,disks_[i]) ||
                !fits(disks_[i],c)) {ok=false;break;}
            for(size_t j=0;j<i;++j) if(!separated(disks_[i],disks_[j],c.clearance)) ok=false;
            samples_[i]={.001*z.x,.001*z.y,.001*z.vx,.001*z.vy};
            desired_[i]={.001*z.ax,.001*z.ay};
            ages_[i]=upper*0.5e-9;errors_[i]=ages_[i]+1e-9;
        }
        if(ok) {
            sa_config cfg{.001*c.xmin,.001*c.xmax,.001*c.ymin,.001*c.ymax,
                          .04,.001*c.a,.001*c.v,.001*c.r,.001*c.clearance};
            sa_result filter{};
            if(sa_filter(n_,samples_.data(),samples_.data(),ages_.data(),nullptr,errors_.data(),
                         desired_.data(),nullptr,0,&cfg,work_.data(),outputs_.data(),&filter)==0 &&
               filter.alpha>0 && filter.slack>=0) {
                cmd.kind=command;
                cmd.ax=std::lround(outputs_[f.robot].x*1000);
                cmd.ay=std::lround(outputs_[f.robot].y*1000);
                cmd.speed_limit_mm_s=uint16_t(c.v);
            }
        }
        result=cmd;return true;
    }
};
// Simulated final actuator and velocity/acceleration-limited driver. Independent
// progress on its steady-clock thread is a physical deployment assumption.
struct Driver {
    double x=0,y=0,vx=0,vy=0;
    void step(const Frame *cmd,double dt,const Limits &c) {
        if (!(dt>0)) return;
        if(!cmd) {
            const double v=std::hypot(vx,vy);
            if(v==0) return;
            const double t=std::min(dt,v/(c.b*.001));
            const double fraction=std::max(0.,1-(c.b*.001)*t/v);
            x+=vx*t*(1+fraction)/2; y+=vy*t*(1+fraction)/2;
            vx*=fraction;vy*=fraction;return;
        }
        double ax=cmd->ax*.001,ay=cmd->ay*.001;
        const double norm=std::hypot(ax,ay);
        if(norm>c.a*.001) {ax*=c.a*.001/norm;ay*=c.a*.001/norm;}
        double wx=vx+dt*ax,wy=vy+dt*ay;
        const double speed=std::hypot(wx,wy);
        const double vmax=.001*std::min<int64_t>(c.v,cmd->speed_limit_mm_s);
        if(speed>vmax && speed>0) {wx*=vmax/speed;wy*=vmax/speed;}
        const double delta=std::hypot(wx-vx,wy-vy);
        if(delta>c.a*.001*dt) {
            const double ratio=c.a*.001*dt/delta;
            wx=vx+(wx-vx)*ratio;wy=vy+(wy-vy)*ratio;
        }
        x+=(vx+wx)*dt/2;y+=(vy+wy)*dt/2;vx=wx;vy=wy;
    }
};
} // namespace sab
