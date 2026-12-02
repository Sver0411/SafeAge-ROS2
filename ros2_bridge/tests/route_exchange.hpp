#pragma once
#include "route_driver.hpp"
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>
#include <chrono>

// Replay an intact poll, reply, and command captured from the normal B-Full
// crossing decision, with the deployed endpoint and a preinstalled stop tail.
template<class Link> void exercise_route(Link &link,const char *name,int workers) {
    const auto *path=std::getenv("SAB_ROUTE_FIXTURE");
    if(!path) throw std::runtime_error("SAB_ROUTE_FIXTURE required");
    std::ifstream src(path);
    unsigned n=0;src>>n;
    check(n>=2 && n<=65,"fixture geometry");
    std::array<double,65> px{},py{};
    for(unsigned i=0;i<n;++i) src>>px[i]>>py[i];
    auto next=[&] {
        std::string hex;src>>hex;
        check(hex.size()==2*sab::frame_size,"route fixture size");
        sab::Bytes b{};
        for(unsigned i=0;i<b.size();++i) b[i]=uint8_t(std::stoul(hex.substr(2*i,2),nullptr,16));
        sab::Frame f{};check(sab::decode(b.data(),b.size(),f),"route fixture wire");return f;
    };
    const auto poll=next(),state=next(),cmd=next();
    auto transfer=[&](bool down,const sab::Frame &f) {
        const auto b=sab::encode(f);const auto received=link.transmit(f.robot,down,b.data(),b.size());
        sab::Frame result;check(sab::decode(received.data(),b.size(),result),"route transport");return result;
    };
    sab::RouteDriver plant;plant.configure(px.data(),py.data(),n);
    sab::Watchdog wd(poll.robot,state.robot_epoch);
    auto p=transfer(true,poll);sab::Frame reported{};
    const auto start=sab::steady_ns();
    auto measured=plant.sample(state.s2);
    check(wd.reply(p,measured,state.s1,state.s2,reported),"route sample");
    check(sab::encode(reported)==sab::encode(state),"onboard sample differs from captured primary decision");
    const auto z=transfer(false,reported);
    check(sab::encode(z)==sab::encode(state),"route state delivery");
    const auto now=[&] {return state.s2+sab::steady_ns()-start;};
    auto received=transfer(true,cmd);
    auto accept=now();
    check(plant.permits(received,accept) && wd.apply(received,accept),"route command apply");
    // A duplicate response or command cannot clear or extend the live authority.
    check(!wd.apply(received,accept),"duplicate route authority");
    auto bad=received;bad.segment=uint16_t(received.segment+1);
    check(!plant.permits(bad,accept),"wrong route segment");
    bad=received;bad.endpoint_mm=INT32_MAX;
    check(!plant.permits(bad,accept),"invalid route endpoint");
    int64_t first=0,braked=0,stopped=0;
    double farthest=0;
    std::thread servo([&] {
        for(;;) {
            auto t=now();const auto live=wd.active(t);
            if(live && !first) first=t;
            if(!live && !braked && t>=received.valid_until) braked=t;
            plant.step(t,live?&wd.decision():nullptr);
            farthest=std::max(farthest,plant.progress());
            if(braked && plant.velocity()<1e-9) {stopped=t;break;}
            if(t-state.s2>INT64_C(3000000000)) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });
    servo.join();
    check(first && braked && stopped && farthest>0 && farthest*1000<=cmd.endpoint_mm+1e-5,
          "route expiry or stopping endpoint");
    if(const auto *folder=std::getenv("SAB_TRACE_DIR")) {
        std::ofstream out(std::string(folder)+"/"+name+(workers?"-loaded":"-idle")+"-route.csv");
        out<<"robot,seq,endpoint_mm,progress_at_stop_mm,gen_ns,accept_ns,first_drive_ns,valid_until_ns,brake_ns,stopped_ns\n";
        out<<unsigned(cmd.robot)<<','<<cmd.seq<<','<<cmd.endpoint_mm<<','<<farthest*1000<<','
           <<state.s2<<','<<accept<<','<<first<<','<<cmd.valid_until<<','<<braked<<','<<stopped<<'\n';
    }
}
