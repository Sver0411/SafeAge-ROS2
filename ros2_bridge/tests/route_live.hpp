#pragma once
#include "route_actuator.hpp"
#include "route_commission.hpp"
#include <atomic>
#include <cstdlib>
#include <dlfcn.h>
#include <iomanip>
#include <memory>

template<class Link> void exercise_route(Link &link,const char *name) {
    const auto sa_probe_begin=reinterpret_cast<void (*)()>(dlsym(RTLD_DEFAULT,"sa_probe_begin"));
    const auto sa_probe_end=reinterpret_cast<void (*)(uint64_t *,uint64_t *)>(dlsym(RTLD_DEFAULT,"sa_probe_end"));
    const auto *path=std::getenv("SAB_LIVE_MAP");
    const auto *out=std::getenv("SAB_TRACE_DIR");
    const auto *workers=std::getenv("SAB_CONTEND");
    const int nload=workers?std::atoi(workers):0;
    const auto map=sab::load_map(path);
    check(map.count==4,"route fixture expects four actors");
    const std::string stem=std::string(out)+"/"+name+(nload?"-loaded":"-idle");
    std::ofstream raw(stem+"-route-slots.csv"), states(stem+"-programs.csv"), timing(stem+"-commits.csv");
    raw<<"slot,robot,epoch,seq,probe_ns,state_ns,command_ns,finished_ns,owners,denied_report,denied_command,recovering,heap_calls,heap_bytes\n";
    states<<"robot,at_ns,cut_ns,q_m,v_m_s,target_m_s,a_m_s2,segment\n"<<std::setprecision(17);
    timing<<"robot,seq,sample_ns,received_ns,admission_ns,first_positive_ns,expiry_ns,cut_ns,brake_ns,rest_ns,timer_wake_ns,endpoint_m\n";
    const auto now=sab::steady_ns();
    auto gateway=std::make_unique<sab::RouteGateway>(map,1,1,now,false);
    std::array<std::unique_ptr<sab::RouteActuator>,4> actors;
    const std::array<int64_t,4> offset{-30000000000LL,30000000000LL,0,0};
    for(unsigned i=0;i<4;++i) actors[i]=std::make_unique<sab::RouteActuator>(map,i,1,offset[i]);
    struct Load {
        std::atomic<bool> stop{false};
        std::vector<std::thread> workers;
        ~Load() {stop=true;for(auto &t:workers) t.join();}
    } load;
    for(int i=0;i<nload;++i) load.workers.emplace_back([&load,i] {
        volatile uint64_t x=i+1;
        while(!load.stop) for(unsigned j=0;j<4096;++j) x=1664525*x+1013904223;
    });
    auto transfer=[&](const sab::Frame &f,bool down) {
        const auto encoded=sab::encode(f);
        const auto received=link.transmit(f.robot,down,encoded.data(),encoded.size());
        sab::Frame z;
        check(sab::decode(received.data(),encoded.size(),z),"live route decode");
        return z;
    };
    unsigned isolated=4;
    int cut_at=-1,restart_at=-1,recovered_at=-1;
    bool mixed=false,old_fenced=false,occupied_restart=false;
    std::array<sab::Frame,4> previous{};
    sab::Frame late{};
    double last_isolated_speed=0;
    auto slot=std::chrono::steady_clock::now();
    for(int tick=0;tick<280;++tick) {
        std::this_thread::sleep_until(slot);
        const auto t0=sab::steady_ns();
        sab::Frame p{},r{},c{},unused{};
        int64_t t3=0,cmd=0;
        uint64_t heap=0,bytes=0;
        if(sa_probe_begin) sa_probe_begin();
        p=gateway->poll(t0);
        if(!sab::valid(p)) {
            if(sa_probe_end) sa_probe_end(&heap,&bytes);
            slot+=std::chrono::milliseconds(40);
            continue;
        }
        const unsigned i=p.robot;
        if(cut_at<0 && gateway->owns(i) && actors[i]->sample().v>.15) {
            isolated=i;cut_at=tick;
        }
        const bool drop_down=i==isolated && tick<cut_at+39;
        const bool drop_up=(tick%19==7);
        check(actors[i]->exchange(transfer(p,true),r),"mode-one poll returned no sample");
        if(!drop_up) {
            r=transfer(r,false);
            t3=sab::steady_ns();
            if(gateway->receive(r,t3,c)) {
                check(c.flags==1 && c.kind==sab::command,"non-route command");
                if(!drop_down) {
                    actors[i]->exchange(transfer(c,true),unused);
                    cmd=sab::steady_ns();
                } else if(!late.seq) late=c;
                if(previous[i].seq && tick%17==0)
                    actors[i]->exchange(transfer(previous[i],true),unused);
                previous[i]=c;
            }
        }
        if(sa_probe_end) sa_probe_end(&heap,&bytes);
        const auto t4=sab::steady_ns();
        raw<<tick<<','<<i<<','<<p.controller_epoch<<','<<p.seq<<','<<t0<<','<<t3<<','<<cmd<<','
           <<t4<<','<<gateway->owners()<<','<<drop_up<<','<<drop_down<<','<<gateway->recovering()<<','<<heap<<','<<bytes<<'\n';
        if(isolated<4 && tick<cut_at+39) {
            const auto v=actors[isolated]->sample().v;
            const bool braking_peer=v+.001<last_isolated_speed;
            last_isolated_speed=v;
            for(unsigned j=0;j<4;++j) mixed|=braking_peer && j!=isolated && actors[j]->sample().v>.03;
        }
        if(restart_at<0 && cut_at>=0 && tick>=cut_at+39 && gateway->owns(isolated)) {
            occupied_restart=true;
            gateway=std::make_unique<sab::RouteGateway>(map,2,1,sab::steady_ns(),true);
            restart_at=tick;
        }
        if(restart_at>=0 && tick>restart_at+5 && !old_fenced && late.seq) {
            sab::Frame stale=late;
            auto count=[&](unsigned j) {
                unsigned n=0;actors[j]->report([&n](auto){++n;});return n;
            };
            const auto before=count(stale.robot);
            actors[stale.robot]->exchange(transfer(stale,true),unused);
            old_fenced=count(stale.robot)==before && !gateway->receive(r,sab::steady_ns(),unused);
        }
        if(restart_at>=0 && !gateway->recovering() && recovered_at<0) recovered_at=tick;
        slot=std::max(slot+std::chrono::milliseconds(40),
                      std::chrono::steady_clock::time_point(std::chrono::nanoseconds(t0+sab::slot_ns)));
    }
    const auto loss=sab::steady_ns();
    std::this_thread::sleep_until(std::chrono::steady_clock::now()+std::chrono::milliseconds(1560));
    int moving=0;
    for(unsigned i=0;i<4;++i) {
        const auto p=actors[i]->sample();
        check(p.v==0 && p.q>0,"plant failed to move and independently rest");
        actors[i]->report([&](auto t) {
            moving+=t.first_positive>0;
            timing<<i<<','<<t.seq<<','<<t.sample<<','<<t.received<<','<<t.admission<<','<<t.first_positive<<','
                  <<t.deadline<<','<<t.cut<<','<<t.brake<<','<<t.rest<<','<<t.wake<<','<<t.endpoint<<'\n';
            check(!t.brake || t.brake<=t.deadline,"drive-side brake missing source deadline");
        });
        actors[i]->trajectories([&](auto t) {
            states<<i<<','<<t.at<<','<<t.cut<<','<<t.progress<<','<<t.velocity<<','<<t.speed<<','
                  <<t.acceleration<<','<<t.segment<<'\n';
        });
    }
    std::ofstream info(stem+"-route-status.csv");
    info<<"cut_slot,restart_slot,recovered_slot,isolated_robot,mixed_stop,occupied_restart,stale_fenced,installs,loss_ns,scored_to_ns\n"
        <<cut_at<<','<<restart_at<<','<<recovered_at<<','<<isolated<<','<<mixed<<','<<occupied_restart<<','<<old_fenced
        <<','<<moving<<','<<loss<<','<<sab::steady_ns()<<'\n';
    check(cut_at>=0 && mixed && occupied_restart && recovered_at>restart_at && old_fenced && moving>=12,
          "fault sequence failed to exercise occupied restart and valid installs");
}
