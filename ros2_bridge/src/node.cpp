#include "controller.hpp"
#include "ros_frame.hpp"
#include "route_commission.hpp"
#include <rclcpp/rclcpp.hpp>
#include <memory>

class Gateway final : public rclcpp::Node {
    unsigned count_,next_=0;
    sab::Controller controller_;
    std::unique_ptr<sab::RouteMap> map_;
    std::unique_ptr<sab::Incarnation> incarnation_;
    std::unique_ptr<sab::RouteGateway> route_;
    std::array<sab::Frame,sab::capacity> previous_{};
    unsigned reports_=0,decisions_=0;
    int drop_report_,drop_command_,reorder_;
    rclcpp::Publisher<sab::Message>::SharedPtr control_;
    rclcpp::Subscription<sab::Message>::SharedPtr status_;
    rclcpp::TimerBase::SharedPtr slot_;
public:
    Gateway():Node("safeage_gateway"),count_(declare_parameter<int>("robot_count",4)),
        controller_(count_,declare_parameter<int>("controller_epoch",1)) {
        const auto path=declare_parameter<std::string>("route_map","");
        const auto journal=declare_parameter<std::string>("incarnation_file","");
        const int robot_epoch=declare_parameter<int>("robot_epoch",1);
        drop_report_=declare_parameter<int>("fixture_drop_report_every",0);
        drop_command_=declare_parameter<int>("fixture_drop_command_every",0);
        reorder_=declare_parameter<int>("fixture_reorder_every",0);
        if(!path.empty()) {
            if(robot_epoch<1) throw std::invalid_argument("invalid robot epoch");
            map_=std::make_unique<sab::RouteMap>(sab::load_map(path));
            incarnation_=std::make_unique<sab::Incarnation>(journal);
            route_=std::make_unique<sab::RouteGateway>(*map_,incarnation_->epoch(),robot_epoch,sab::steady_ns(),true);
        }
        auto qos=rclcpp::QoS(8).best_effort().durability_volatile();
        control_=create_publisher<sab::Message>("safeage/control",qos);
        status_=create_subscription<sab::Message>("safeage/state",qos,
            [this](sab::Message::ConstSharedPtr m) {
                sab::Frame f{},reply{};
                if(!sab::untyped(*m,f)) return;
                if(route_ && drop_report_>0 && ++reports_%drop_report_==0) return;
                if(route_?route_->receive(f,sab::steady_ns(),reply):controller_.receive(f,sab::steady_ns(),reply)) {
                    if(!route_ || drop_command_<=0 || ++decisions_%drop_command_!=0)
                        control_->publish(sab::typed(reply));
                    if(route_ && reorder_>0 && f.seq%reorder_==0 && previous_[f.robot].seq)
                        control_->publish(sab::typed(previous_[f.robot]));
                    if(route_) previous_[f.robot]=reply;
                    RCLCPP_INFO(get_logger(),"decision robot=%u seq=%llu kind=%u ack=%llu",
                        unsigned(f.robot),static_cast<unsigned long long>(f.seq),unsigned(reply.kind),
                        static_cast<unsigned long long>(f.ack));
                }
            });
        slot_=create_wall_timer(std::chrono::milliseconds(route_?40:10),[this] {
            auto p=route_?route_->poll(sab::steady_ns()):controller_.poll(next_,sab::steady_ns());
            next_=(next_+1)%count_;
            if(sab::valid(p)) control_->publish(sab::typed(p));
        });
    }
};
int main(int argc,char **argv) {
    rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Gateway>());rclcpp::shutdown();
}
