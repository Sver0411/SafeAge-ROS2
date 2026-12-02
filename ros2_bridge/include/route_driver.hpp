#pragma once
#include "protocol.hpp"
#include "final_kernel.h"
#include <array>
#include <utility>
#include <stdexcept>

namespace sab {
// Onboard spatial-authority executor. A scheduled acceleration segment has a
// pre-installed braking tail; advance() evaluates BOTH pieces after delays.
class RouteDriver {
    using Point=std::pair<double,double>;
    std::array<Point,65> points_{};
    std::array<double,65> arc_{};
    unsigned count_=0,segment_=0;
    double a_,speed_,q_=0,v_=0,acc_=0;
    int64_t at_=0,until_=0;
    bool started_=false;
    double cap_=0;
    double grid_stop() const {
        constexpr double h=.04;
        const double turns=v_/(a_*h), f=turns-std::floor(turns);
        return v_*v_/(2*a_)+.5*a_*h*h*f*(1-f);
    }
    void advance(int64_t now) {
        if(!started_) {started_=true;at_=now;return;}
        if(now<at_) throw std::logic_error("route driver clock reset");
        const double h=std::max<int64_t>(0,std::min(now,until_)-at_)*1.e-9;
        q_+=v_*h+.5*acc_*h*h;
        v_=std::max(0.,v_+acc_*h);
        const double after=(now-at_)*1.e-9-h;
        const double tb=std::min(std::max(0.,after),v_/a_);
        q_+=tb*(v_-.5*a_*tb);v_=std::max(0.,v_-a_*tb);
        at_=now;
        if(q_>cap_+1e-8) throw std::logic_error("route endpoint overrun");
        if(v_<1e-10 && arc_[segment_+1]-q_<1e-9 && segment_+2<count_) {
            q_=arc_[++segment_];v_=0.;
        }
    }
public:
    explicit RouteDriver(double a=1.35-(1+4/std::exp(1.))*.02,
                         double speed=.86-2*.02/(std::exp(1.)*4))
        :a_(a),speed_(speed) {}
    void configure(const double *x,const double *y,unsigned n) {
        if(started_ || n<2 || n>65) throw std::invalid_argument("invalid route");
        for(unsigned i=0;i<n;++i) {
            if(!std::isfinite(x[i]) || !std::isfinite(y[i]) || std::abs(x[i])>1000 || std::abs(y[i])>1000)
                throw std::invalid_argument("route coordinate");
            points_[i]={x[i],y[i]};
            if(i) {
                const auto d=std::hypot(x[i]-x[i-1],y[i]-y[i-1]);
                if(d<=0) throw std::invalid_argument("zero length route segment");
                arc_[i]=arc_[i-1]+d;
            }
        }
        count_=n;
    }
    bool permits(const Frame &f,int64_t now) {
        if(count_<2 || f.flags!=1 || !valid(f)) return false;
        advance(now);
        if(f.kind==brake) return true;
        if(f.kind!=command || f.segment!=segment_ || f.endpoint_mm<0 ||
           f.endpoint_mm>std::ceil(1000*arc_[count_-1]) ||
           f.speed_limit_mm_s>std::ceil(speed_*1000)) return false;
        const double cap=std::min(.001*f.endpoint_mm,arc_[segment_+1]);
        // New endpoint must admit the backup already in flight.
        return q_+grid_stop()<=cap+1e-12;
    }
    void step(int64_t now,const Frame *live) {
        advance(now);
        acc_=0;until_=now;
        if(!live) return;
        const auto proposed=std::min(.001*live->endpoint_mm,arc_[segment_+1]);
        // Delivery-to-driver skew can make a shorter endpoint infeasible
        // between acceptance and this servo tick. Keep the installed brake.
        if(q_+grid_stop()>proposed+1e-12) return;
        cap_=proposed;
        const double h=.04;
        const auto next=fb_speed_step(v_,std::max(0.,cap_-q_),
                                      std::min(speed_,live->speed_limit_mm_s*.001),a_,h);
        if(next<0) throw std::logic_error("invalid route speed step");
        if(q_+.5*(v_+next)*h+next*next/(2*a_)>cap_+1e-12) return;
        acc_=(next-v_)/h;
        until_=std::min(now+INT64_C(40000000),live->valid_until);
    }
    Frame sample(int64_t now) {
        advance(now);
        const double dx=points_[segment_+1].first-points_[segment_].first;
        const double dy=points_[segment_+1].second-points_[segment_].second;
        const double d=arc_[segment_+1]-arc_[segment_];
        const double along=(q_-arc_[segment_])/d;
        Frame f{};f.flags=1;f.segment=segment_;f.progress_mm=static_cast<int32_t>(std::floor(q_*1000));
        f.x=std::lround((points_[segment_].first+along*dx)*1000);
        f.y=std::lround((points_[segment_].second+along*dy)*1000);
        f.vx=std::lround(v_*dx/d*1000);f.vy=std::lround(v_*dy/d*1000);
        const double proposal=std::clamp((speed_-v_)/.24,-a_,a_);
        f.ax=std::lround(proposal*dx/d*1000);f.ay=std::lround(proposal*dy/d*1000);
        return f;
    }
    double progress() const {return q_;}
    double velocity() const {return v_;}
};
}
