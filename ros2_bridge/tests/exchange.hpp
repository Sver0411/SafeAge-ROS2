#pragma once
#include "telemetry.hpp"
#include <stdexcept>

inline void check(bool ok, const char *why) {
    if (!ok) throw std::runtime_error(why);
}

template<class Link> void exercise(Link &link) {
    constexpr int64_t start = 1000000000, skew = 2000000, deadline = 250000000;
    safeage_bridge::Telemetry gateway(4, skew, deadline, 0.12, 2.0);
    std::array<uint8_t, SA_PACKET_BYTES> bytes{};
    check(gateway.select(start).hold, "uninitialized cache must hold");
    for (uint32_t id = 0; id < 4; ++id) {
        sa_packet packet{start, 1, id, {static_cast<double>(id), 0, 0, 0}};
        check(sa_encode(&packet, id % 2, bytes.data(), bytes.size()) == 0, "encode");
        check(link.send_receive(gateway, id, bytes.data(), bytes.size(), start), "initial sample");
    }
    auto decision = gateway.select(start + 10000000);
    check(!decision.hold && decision.robot < 4, "expected live grant");
    check(!link.send_receive(gateway, 3, bytes.data(), bytes.size(), start + 10000000),
          "duplicate accepted");
    check(!link.send_receive(gateway, 0, bytes.data(), 9, start + 10000000), "truncation accepted");
    // The same four received samples drive a nominal tick and a lost-update backup.
    sa_state states[4]{};
    double ages[4]{}, errors[4]{.002,.002,.002,.002};
    sa_work scratch[4]{};
    sa_vec2 nominal[4]{{.5,0},{.5,0},{.5,0},{.5,0}}, commands[4]{};
    sa_config config{-10,10,-10,10,.04,2.,1.,.12,.06};
    sa_result result{};
    auto filter = [&](int64_t at) {
        check(gateway.read_samples(at, states, ages, 4), "cache export");
        check(sa_filter(4, states, states, ages, nullptr, errors, nominal, nullptr, 0,
                        &config, scratch, commands, &result) == 0, "stale sample filter");
    };
    filter(start + 10000000);
    check(result.alpha == 1 && commands[0].x == .5, "fresh sample command");
    check(gateway.select(start + deadline - skew).hold, "deadline inclusive watchdog");
    sa_packet packet{start + deadline + skew + 1, 2, 0, {0.0,0.0,0.0,0.0}};
    check(sa_encode(&packet, 1, bytes.data(), bytes.size()) == 0, "encode future");
    check(!link.send_receive(gateway, 0, bytes.data(), bytes.size(), start + deadline),
          "future stamp accepted");
    filter(start + 5000000000);
    check(result.alpha == 0 && result.slack < 0 && commands[0].x == 0, "blackout backup");
    check(gateway.select(start - 1).hold, "clock reset");
    check(!gateway.read_samples(start, states, ages, 4), "expired cache exported");
}

#include "controller.hpp"
#include <atomic>
#include <thread>
#include <mutex>
#include <vector>
#include <cstdlib>
#include <fstream>
#include <string>

#include "route_exchange.hpp"

// Receiver clocks differ by +/-30 sec. All times in this fixture are actual
// steady-clock readings. The servo thread keeps running if all transport stops.
template<class Link> void exercise_v2(Link &link,const char *name) {
    sab::Limits limits{};limits.xmin=-20000;limits.xmax=20000;
    constexpr unsigned n=4, trials=96;
    constexpr int64_t lease=3000000, lag=2000000, apply_deadline=1000000;
    constexpr int64_t offsets[n]={-30000000000LL,30000000000LL,0,0};
    sab::Controller controller(n,1,limits,lease,lag);
    struct Endpoint {
        sab::Watchdog wd;sab::Driver plant{};sab::Frame held{};bool active=false;
        int64_t expiry=0,brake_at=0,first_drive=0,integrated=0;std::mutex mutex;
        explicit Endpoint(unsigned id):wd(id,1) {plant.x=-12.+8.*id;}
    };
    std::array<Endpoint,n> nodes{Endpoint(0),Endpoint(1),Endpoint(2),Endpoint(3)};
    std::atomic<bool> done{false};
    std::vector<std::thread> load;
    const auto *load_env=std::getenv("SAB_CONTEND");
    const int workers=load_env ? std::min(32,std::max(0,std::atoi(load_env))) : 0;
    for(int i=0;i<workers;++i) load.emplace_back([&done,i] {
        volatile uint64_t x=unsigned(i+1);
        while(!done.load(std::memory_order_relaxed)) for(int j=0;j<4096;++j) x=x*1664525+1013904223;
    });
    std::thread servo([&] {
        while(!done.load()) {
            for(unsigned i=0;i<n;++i) {
                auto &node=nodes[i];std::lock_guard<std::mutex> guard(node.mutex);
                const auto at=sab::steady_ns()+offsets[i];
                if(node.integrated) node.plant.step(node.active?&node.held:nullptr,(at-node.integrated)*1e-9,limits);
                node.integrated=at;
                const bool active=node.wd.active(at);
                if(active && !node.first_drive) node.first_drive=at;
                if(!active && node.expiry && at>=node.expiry && !node.brake_at) node.brake_at=at;
                node.active=active;node.held=node.wd.decision();
            }
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    });
    std::ofstream trace;
    const char *trace_dir=std::getenv("SAB_TRACE_DIR");
    if(trace_dir) {
        trace.open(std::string(trace_dir)+"/"+name+(workers?"-loaded":"-idle")+".csv");
        trace<<"trial,robot,gen_ns,valid_until_ns,accept_ns,first_drive_ns,brake_ns,apply_deadline_ns,lag_budget_ns,outcome\n";
    }
    unsigned accepted=0,expired=0,missed=0;
    auto transfer=[&](unsigned id,bool down,const sab::Frame &out) {
        const auto raw=sab::encode(out);
        const auto incoming=link.transmit(id,down,raw.data(),raw.size());
        sab::Frame in;
        check(sab::decode(incoming.data(),raw.size(),in),"v2 datagram decode");
        return in;
    };
    try {
        for(unsigned trial=0;trial<trials+n;++trial) {
            unsigned id=trial%n;
            auto poll=transfer(id,true,controller.poll(id,sab::steady_ns()));
            auto &node=nodes[id];sab::Frame reply;
            {
                std::lock_guard<std::mutex> lock(node.mutex);
                auto s1=sab::steady_ns()+offsets[id];sab::Frame m;
                if(node.integrated) node.plant.step(node.active?&node.held:nullptr,(s1-node.integrated)*1e-9,limits);
                node.integrated=s1;
                m.x=std::lround(node.plant.x*1000);m.y=std::lround(node.plant.y*1000);
                m.vx=std::lround(node.plant.vx*1000);m.vy=std::lround(node.plant.vy*1000);
                m.ax=120;
                check(node.wd.reply(poll,m,s1,s1,reply),"v2 response");
            }
            const auto state=transfer(id,false,reply);
            const auto t3=sab::steady_ns();sab::Frame decision;
            check(controller.receive(state,t3,decision),"v2 central filter");
            check(sab::age_upper(poll.t0,reply.s1,reply.s2,t3,reply.s2,t3,t3)>=
                  (t3+offsets[id])-reply.s2,"physical age escaped");
            const auto cmd=transfer(id,true,decision);
            std::string outcome;
            int64_t accept=0,brake_at=0,drive=0;
            {
                std::lock_guard<std::mutex> lock(node.mutex);
                const auto at=sab::steady_ns()+offsets[id];
                if(node.wd.apply(cmd,at)) {
                    accept=at;
                    if(cmd.kind==sab::command) {node.brake_at=0;node.first_drive=0;node.expiry=cmd.valid_until;}
                }
            }
            if(trial<n) continue;
            if(cmd.kind!=sab::command) outcome="certificate_brake";
            else if(!accept) {outcome="expired_on_delivery";++expired;}
            else {
                ++accepted;
                const auto until=sab::steady_ns()+300000000;
                while(sab::steady_ns()<until) {
                    {std::lock_guard<std::mutex> lock(node.mutex);brake_at=node.brake_at;drive=node.first_drive;}
                    if(brake_at) break;
                    std::this_thread::sleep_for(std::chrono::microseconds(50));
                }
                if(!brake_at) {outcome="watchdog_unobserved";++missed;}
                else outcome="applied";
            }
            if(trace) trace<<trial-n<<','<<id<<','<<reply.s2<<','<<cmd.valid_until<<','<<accept<<','<<drive<<','
                           <<brake_at<<','<<apply_deadline<<','<<lag<<','<<outcome<<'\n';
        }
        exercise_route(link,name,workers);
    } catch(...) {done.store(true);servo.join();for(auto &w:load) w.join();throw;}
    done.store(true);servo.join();for(auto &w:load) w.join();
    check(accepted>0 && !missed,"no completed generation-to-expiry transaction");
    std::printf("v2 %s workers=%d accepted=%u expired_on_delivery=%u controller_bytes=%zu watchdog_bytes=%zu\n",
                name,workers,accepted,expired,sizeof(controller),sizeof(sab::Watchdog));
}
