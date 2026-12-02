#include "route_actuator.hpp"
#include "route_commission.hpp"
#include <sys/socket.h>
#include <sys/wait.h>
#include <csignal>
#include <poll.h>
#include <memory>
#include <cstdio>

static bool send_frame(int fd,const sab::Frame &f) {
    const auto data=sab::encode(f);
    return send(fd,data.data(),data.size(),0)==static_cast<ssize_t>(data.size());
}
static bool read_frame(int fd,int ms,sab::Frame &f) {
    pollfd wait{fd,POLLIN,0};
    if(poll(&wait,1,ms)!=1 || !(wait.revents&POLLIN)) return false;
    sab::Bytes in{};
    return recv(fd,in.data(),in.size(),0)==static_cast<ssize_t>(in.size()) && sab::decode(in.data(),in.size(),f);
}
int main(int argc,char **argv) {
    if(argc!=2) return 2;
    const auto map=sab::load_map(argv[1]);
    if(map.count!=4) return 2;
    int fd[2];
    if(socketpair(AF_UNIX,SOCK_DGRAM,0,fd)) return 3;
    const pid_t child=fork();
    if(child<0) return 3;
    if(!child) {
        close(fd[0]);
        sab::RouteGateway gateway(map,1,1,sab::steady_ns(),false);
        for(;;) {
            const auto at=std::chrono::steady_clock::now();
            const auto q=gateway.poll(sab::steady_ns());
            sab::Frame state{},out{};
            if(sab::valid(q) && send_frame(fd[1],q) && read_frame(fd[1],20,state) &&
               gateway.receive(state,sab::steady_ns(),out)) send_frame(fd[1],out);
            std::this_thread::sleep_until(at+std::chrono::milliseconds(41));
        }
    }
    close(fd[1]);
    std::array<std::unique_ptr<sab::RouteActuator>,4> actors;
    for(unsigned i=0;i<4;++i) actors[i]=std::make_unique<sab::RouteActuator>(map,i,1,0);
    unsigned moving=0;
    for(unsigned k=0;k<500 && moving<4;++k) {
        sab::Frame in{},out{};
        if(!read_frame(fd[0],50,in)) continue;
        if(actors[in.robot]->exchange(in,out)) send_frame(fd[0],out);
        moving=0;
        for(auto &actor:actors) moving+=actor->sample().v>.03;
    }
    const int killed=kill(child,SIGKILL);
    int status=0;
    waitpid(child,&status,0);
    close(fd[0]);
    std::this_thread::sleep_for(std::chrono::milliseconds(1560));
    unsigned rest=0;
    for(auto &actor:actors) rest+=actor->sample().v==0;
    const bool failstop=killed==0 && WIFSIGNALED(status) && WTERMSIG(status)==SIGKILL && moving==4 && rest==4;
    std::printf("%u,%u,%d\n",moving,rest,int(failstop));
    return failstop?0:1;
}
