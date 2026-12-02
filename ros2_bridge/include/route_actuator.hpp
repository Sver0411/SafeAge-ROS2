#pragma once
#include "route_authority.hpp"
#include <condition_variable>
#include <mutex>
#include <thread>

namespace sab {
inline int64_t gateway_receive(const Frame &f) {
    return signed_bits<int64_t>((uint64_t(uint32_t(f.x))<<32)|uint32_t(f.y));
}

// Drive-side setpoint program. Its output is a function of a monotonic clock,
// including when the callback and diagnostic timer are both late.
class RouteActuator {
public:
    struct Trace {
        uint64_t seq{};
        int64_t sample{},received{},admission{},first_positive{},deadline{},cut{},brake{},rest{},wake{};
        double endpoint{};
    };
    struct Sample {double q{}, v{};unsigned segment{};};
    struct Trajectory {
        int64_t at{},cut{};
        double progress{},velocity{},speed{},acceleration{};
        unsigned segment{};
    };
private:
    struct Program {
        Sample start;
        int64_t at{},cut{};
        double speed{},a{};
        Sample eval(int64_t now) const {
            const double elapsed=std::max<int64_t>(0,now-at)*1e-9;
            const double hold=std::min(elapsed,(cut-at)*1e-9);
            const double ramp=std::min(hold,std::abs(speed-start.v)/route_accel);
            const double v1=std::max(0.,start.v+a*ramp);
            const double brake=std::min(std::max(0.,elapsed-hold),v1/route_accel);
            return {start.q+(start.v+.5*a*ramp)*ramp+v1*(hold-ramp)
                         +(v1-.5*route_accel*brake)*brake,
                    brake>=v1/route_accel?0.:v1-route_accel*brake,start.segment};
        }
    };
    const RouteMap::Route &route_;
    uint8_t id_;
    int64_t offset_,latest_=-stamp_limit;
    uint64_t controller_=0;
    Watchdog gate_;
    std::array<double,65> knots_{};
    Program drive_{};
    std::mutex mutex_;
    std::condition_variable change_;
    bool stop_=false,fault_=false;
    Trace live_{};
    size_t total_=0;
    std::array<Trace,256> trace_{};
    std::array<Trajectory,256> trajectory_{};
    size_t programs_=0;
    void publish(const Program &p) {
        drive_=p;
        if(programs_<trajectory_.size())
            trajectory_[programs_++]={p.at-offset_,p.cut-offset_,p.start.q,p.start.v,p.speed,p.a,p.start.segment};
    }
    std::thread timer_;

    int64_t local() const {return steady_ns()+offset_;}
    void archive() {
        if(live_.seq && total_<trace_.size()) trace_[total_++]=live_;
        live_={};
    }
    void monitor() {
        std::unique_lock<std::mutex> lock(mutex_);
        while(!stop_) {
            if(!live_.seq || live_.wake) {
                change_.wait(lock,[this]{return stop_ || (live_.seq && !live_.wake);});
                continue;
            }
            const auto cut=live_.cut;
            using Clock=std::chrono::steady_clock;
            const auto point=Clock::time_point(std::chrono::duration_cast<Clock::duration>(
                                                  std::chrono::nanoseconds(cut-offset_)));
            if(change_.wait_until(lock,point,[this,cut]{return stop_ || live_.cut!=cut;})) continue;
            live_.wake=local();
        }
    }
    Sample sample_at(int64_t now) const {
        auto sample=drive_.eval(now);
        const auto next=sample.segment+1;
        if(sample.v==0 && next+1<route_.x.size() && std::abs(knots_[next]-sample.q)<=maximum_snap_m) {
            sample.q=std::max(sample.q,knots_[next]);
            sample.segment=next;
        }
        return sample;
    }
    bool clock(int64_t now) {
        if(!stamp(now) || now<latest_) {fault_=true;return false;}
        latest_=now;
        return !fault_;
    }
    void stop_here(int64_t now) {
        auto p=sample_at(now);
        if(live_.seq) {
            live_.brake=std::min(live_.brake,now);
            live_.rest=std::min(live_.rest,now+int64_t(std::ceil(p.v/route_accel*1e9)));
        }
        publish({p,now,now,0,0});
    }
public:
    RouteActuator(const RouteMap &map,unsigned id,uint64_t robot_epoch,int64_t offset)
        :route_(map.routes.at(id)),id_(id),offset_(offset),gate_(id,robot_epoch) {
        if(id>=map.count || !robot_epoch || offset < -30000000000LL || offset>30000000000LL)
            throw std::invalid_argument("invalid actuator commissioning");
        for(unsigned i=1;i<route_.x.size();++i)
            knots_[i]=knots_[i-1]+std::hypot(route_.x[i]-route_.x[i-1],route_.y[i]-route_.y[i-1]);
        const auto now=local();
        drive_.at=drive_.cut=now;
        timer_=std::thread([this]{monitor();});
    }
    ~RouteActuator() {
        {std::lock_guard<std::mutex> lock(mutex_);stop_=true;}
        change_.notify_one();
        timer_.join();
    }
    static constexpr double maximum_snap_m=2e-8;
    Sample sample() {
        std::lock_guard<std::mutex> lock(mutex_);
        return sample_at(local());
    }
    template<class F> void report(F emit) {
        std::lock_guard<std::mutex> lock(mutex_);
        for(size_t i=0;i<total_;++i) emit(trace_[i]);
        if(live_.seq) emit(live_);
    }
    template<class F> void trajectories(F emit) {
        std::lock_guard<std::mutex> lock(mutex_);
        for(size_t i=0;i<programs_;++i) emit(trajectory_[i]);
    }
    bool exchange(const Frame &f,Frame &out) {
        const auto arrival=local();
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now=local();
        if(!clock(now) || !valid(f) || f.robot!=id_ || f.flags!=1) return false;
        const auto p=sample_at(now);
        if(f.kind==probe && f.endpoint_mm==route_.tag && f.controller_epoch>=controller_) {
            const auto k=p.segment;
            const auto d=knots_[k+1]-knots_[k];
            const auto dx=(route_.x[k+1]-route_.x[k])/d,dy=(route_.y[k+1]-route_.y[k])/d;
            Frame state{};
            state.flags=1; state.segment=k;state.endpoint_mm=route_.tag;
            state.progress_mm=std::clamp<int32_t>(std::floor((p.q-1.e-10)*1000),0,route_.end);
            state.x=std::lround(1000*(route_.x[k]+(p.q-knots_[k])*dx));
            state.y=std::lround(1000*(route_.y[k]+(p.q-knots_[k])*dy));
            state.vx=std::lround(1000*p.v*dx); state.vy=std::lround(1000*p.v*dy);
            if(!gate_.reply(f,state,now,now,out)) return false;
            if(f.controller_epoch>controller_) {
                controller_=f.controller_epoch;
                stop_here(now);
            }
            return true;
        }
        if(f.kind!=command || f.progress_mm!=route_.tag || f.endpoint_mm<0 || f.endpoint_mm>route_.end ||
           f.speed_limit_mm_s>route_speed_mm || f.segment>p.segment) return false;
        ClockWindow generated{};
        const auto t3=gateway_receive(f);
        if(!robot_stamp(f,t3,t3,generated) || generated.low>now+4 || now-generated.low>2*slot_ns)
            return false;
        const auto cut=f.valid_until-brake_lead_ns;
        const auto install=local();
        if(cut<=install || install-arrival>1000000) return false;
        const auto current=sample_at(install);
        const auto cap=std::min(knots_[current.segment+1],.001*f.endpoint_mm);
        const auto distance=cap-current.q;
        const auto brake_distance=current.v*current.v/(2*route_accel);
        if(distance<=brake_distance+1e-10) return false;
        const auto h=(cut-install)*1e-9;
        const auto bound=[&](double speed) {
            const auto t=std::min(h,std::abs(speed-current.v)/route_accel);
            const auto a=(speed<current.v?-1:1)*route_accel;
            const auto v=std::max(0.,current.v+a*t);
            return t*(current.v+.5*a*t)+(h-t)*v+v*v/(2*route_accel);
        };
        double low=0.,high=f.speed_limit_mm_s*.001;
        for(unsigned i=0;i<46;++i) {
            const auto mid=(low+high)/2;
            if(bound(mid)<=distance-1e-10) low=mid;
            else high=mid;
        }
        if(low<=1e-9) {
            // Close to a knot, install a position-limited triangle even when
            // the long lease made the flat target effectively zero.
            return false;
        }
        Program proposed{current,install,cut,low,(low<current.v?-1:1)*route_accel};
        // If a short endpoint lies near a knot, a bang/brake profile reaches
        // it without spending the whole lease crawling. This only shortens cut.
        const double vmax=f.speed_limit_mm_s*.001;
        const double stop_at=cap-1.e-9;
        const double peak=std::min(vmax,std::sqrt(std::max(0.,route_accel*(stop_at-current.q)+.5*current.v*current.v)));
        if(peak>current.v && peak>low) {
            const auto ramp=(peak-current.v)/route_accel;
            const auto spare=stop_at-current.q-(peak+current.v)*ramp/2-peak*peak/(2*route_accel);
            const int64_t earlier=install+static_cast<int64_t>(std::floor((ramp+std::max(0.,spare)/peak)*1e9));
            if(earlier>install && earlier<cut)
                proposed={current,install,earlier,peak,route_accel};
        }
        const auto on_brake=proposed.eval(proposed.cut);
        const int64_t rest=proposed.cut+int64_t(std::ceil(on_brake.v/route_accel*1e9));
        if(proposed.eval(rest).q>cap || local()-arrival>1000000 || local()>=proposed.cut ||
           !gate_.apply(f,local())) return false;
        // A single publication replaces the old immutable drive program
        // with an already timed hold-and-brake command.
        if(live_.seq && install<live_.brake) live_.brake=0;
        if(live_.seq && install<live_.rest) live_.rest=0;
        archive();
        publish(proposed);
        const auto installed=local();
        live_={f.seq,f.s2,arrival,install,installed,f.valid_until,proposed.cut,proposed.cut,rest,0,cap};
        change_.notify_one();
        return false;
    }
};
}
