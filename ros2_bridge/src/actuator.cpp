// A bounded host plant stands in for the final driver. The watchdog runs
// independently of the ROS executor and never publishes a remote brake request.
#include "controller.hpp"
#include "route_actuator.hpp"
#include "route_commission.hpp"
#include "ros_frame.hpp"
#include <rclcpp/rclcpp.hpp>
#include <atomic>
#include <iomanip>
#include <mutex>
#include <cstdio>
#include <memory>
#include <thread>

class Actuator final : public rclcpp::Node {
    const uint8_t id_;
    const int64_t offset_;
    sab::Watchdog watchdog_;
    sab::Driver plant_{};
    sab::Limits limits_{};
    std::unique_ptr<sab::RouteMap> map_;
    std::unique_ptr<sab::RouteActuator> route_;
    std::string trace_path_;
    std::mutex lock_;
    int64_t integrated_=0;
    bool drive_=false;
    sab::Frame held_{};
    void integrate(int64_t now) {
        if(integrated_) plant_.step(drive_?&held_:nullptr,(now-integrated_)*1e-9,limits_);
        integrated_=now;
    }
    std::atomic<bool> stop_{false};
    std::thread servo_;
    rclcpp::Subscription<sab::Message>::SharedPtr control_;
    rclcpp::Publisher<sab::Message>::SharedPtr status_;
    int64_t local() const {return sab::steady_ns()+offset_;}
public:
    Actuator():Node("safeage_actuator"),id_(declare_parameter<int>("robot_id",0)),
        offset_(declare_parameter<int64_t>("offset_ns",0)),
        watchdog_(id_,1) {
        if(id_>=sab::capacity || std::abs(offset_)>INT64_C(60000000000))
            throw std::invalid_argument("robot id or clock offset outside testbed range");
        const auto path=declare_parameter<std::string>("route_map","");
        const int epoch=declare_parameter<int>("robot_epoch",1);
        if(epoch<1) throw std::invalid_argument("invalid robot epoch");
        watchdog_=sab::Watchdog(id_,epoch);
        if(!path.empty()) {
            map_=std::make_unique<sab::RouteMap>(sab::load_map(path));
            route_=std::make_unique<sab::RouteActuator>(*map_,id_,epoch,offset_);
            trace_path_=declare_parameter<std::string>("trace_file","");
        }
        plant_.x=declare_parameter<double>("initial_x",-3.0+2.0*id_);
        plant_.y=declare_parameter<double>("initial_y",0.0);
        auto qos=rclcpp::QoS(8).best_effort().durability_volatile();
        status_=create_publisher<sab::Message>("safeage/state",qos);
        control_=create_subscription<sab::Message>("safeage/control",qos,
          [this](sab::Message::ConstSharedPtr m) {
            sab::Frame f{},resp{};
            if(!sab::untyped(*m,f) || f.robot!=id_ || f.flags!=unsigned(bool(route_))) return;
            if(route_) {
                if(route_->exchange(f,resp)) status_->publish(sab::typed(resp));
                return;
            }
            bool publish=false,applied=false;
            {
                std::lock_guard<std::mutex> guard(lock_);
                const auto now=local();
                if(f.kind==sab::probe) {
                    integrate(now);
                    sab::Frame state{};state.x=std::lround(plant_.x*1000);
                    state.y=std::lround(plant_.y*1000);state.vx=std::lround(plant_.vx*1000);
                    state.vy=std::lround(plant_.vy*1000);state.ax=120;
                    publish=watchdog_.reply(f,state,now,now,resp);
                } else applied=watchdog_.apply(f,now);
            }
            if(publish) status_->publish(sab::typed(resp));
            if(applied) RCLCPP_INFO(get_logger(),"accepted seq=%llu generation_to_accept_ns=%lld",
                static_cast<unsigned long long>(f.seq),static_cast<long long>(local()-f.s2));
          });
        if(!route_) servo_=std::thread([this] {

            while(!stop_.load()) {
                bool expired=false,first=false;int64_t late=0,latency=0;
                {
                    std::lock_guard<std::mutex> guard(lock_);
                    const auto now=local();
                    integrate(now);
                    const bool next=watchdog_.active(now);
                    expired=drive_ && !next && now>=held_.valid_until;
                    late=now-held_.valid_until;
                    first=next && (!drive_ || watchdog_.decision().seq!=held_.seq);
                    drive_=next;held_=watchdog_.decision();latency=now-held_.s2;
                }
                if(first) RCLCPP_INFO(get_logger(),"generation_to_first_drive_ns=%lld",static_cast<long long>(latency));
                if(expired) RCLCPP_INFO(get_logger(),"expiry_lateness_ns=%lld",static_cast<long long>(late));
                std::this_thread::sleep_for(std::chrono::microseconds(250));
            }
        });
    }
    ~Actuator() override {
        stop_.store(true);
        if(servo_.joinable()) servo_.join();
        if(route_ && !trace_path_.empty()) {
            std::ofstream log(trace_path_);
            log<<"seq,sample_ns,received_ns,admission_ns,first_positive_ns,expiry_ns,cut_ns,brake_ns,rest_ns,timer_wake_ns\n";
            route_->report([&log](auto t) {
                log<<t.seq<<','<<t.sample<<','<<t.received<<','<<t.admission<<','<<t.first_positive<<','
                   <<t.deadline<<','<<t.cut<<','<<t.brake<<','<<t.rest<<','<<t.wake<<'\n';
            });
            std::ofstream programs(trace_path_+".programs");
            programs<<"at_ns,cut_ns,q_m,v_m_s,target_m_s,a_m_s2,segment\n"<<std::setprecision(17);
            route_->trajectories([&programs](auto p) {
                programs<<p.at<<','<<p.cut<<','<<p.progress<<','<<p.velocity<<','<<p.speed<<','
                        <<p.acceleration<<','<<p.segment<<'\n';
            });
            const auto stopped=route_->sample();
            std::ofstream state(trace_path_+".rest");
            state<<std::setprecision(17)<<stopped.q<<','<<stopped.v<<','<<stopped.segment<<'\n';
        }
    }
};
int main(int argc,char **argv) {
    rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Actuator>());rclcpp::shutdown();
}
