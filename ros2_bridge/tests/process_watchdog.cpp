// Four actual Unix actuator processes survive forced termination of the gateway.
#include "controller.hpp"
#include <array>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <csignal>
#include <poll.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
namespace {
constexpr unsigned N=4;
constexpr int64_t local_offset[N]={30000000000LL,-30000000000LL,0,0};
using Channels=std::array<std::array<int,2>,N>;
void insist(bool ok,const char *msg) {if(!ok) {std::perror(msg);_exit(71);}}
void transmit(int fd,const sab::Frame &f) {
    const auto b=sab::encode(f);insist(send(fd,b.data(),b.size(),0)==ssize_t(b.size()),"send");
}
bool receive(int fd,int ms,sab::Frame &f) {
    pollfd p{fd,POLLIN,0};
    const int rc=poll(&p,1,ms);
    if(rc<=0) return false;
    sab::Bytes b{};const auto len=recv(fd,b.data(),b.size(),0);
    return len>0 && sab::decode(b.data(),size_t(len),f);
}
struct Record {int id=0;int64_t first=0,brake=0,rest=0;double distance=0;};
void actuator(unsigned id,int fd,int report_fd) {
    sab::Watchdog watchdog(id,42);
    sab::Driver driver{};driver.x=-12.+8.*id;
    const double start=driver.x;const auto offset=local_offset[id];
    const auto began=sab::steady_ns();auto previous=began;
    sab::Frame held{};bool active=false;Record record;record.id=id;
    while(sab::steady_ns()-began<INT64_C(4000000000)) {
        sab::Frame frame{};const bool received=receive(fd,1,frame);
        const auto now=sab::steady_ns(),local=now+offset;
        driver.step(active?&held:nullptr,(now-previous)*1e-9,sab::Limits{});previous=now;
        if(received && frame.kind==sab::probe) {
            sab::Frame truth{},reply{};truth.x=std::lround(driver.x*1000);
            truth.y=std::lround(driver.y*1000);truth.vx=std::lround(driver.vx*1000);truth.ax=250;
            insist(watchdog.reply(frame,truth,local,local,reply),"reply");transmit(fd,reply);
        } else if(received) {
            insist(watchdog.apply(frame,local),"apply");
        }
        const bool next=watchdog.active(local);
        if(next && !record.first) record.first=now;
        if(active && !next && local>=held.valid_until) record.brake=now;
        active=next;held=watchdog.decision();
        if(record.brake && driver.vx==0 && driver.vy==0) {
            record.rest=now;record.distance=driver.x-start;
            insist(write(report_fd,&record,sizeof record)==ssize_t(sizeof record),"report");_exit(0);
        }
    }
    _exit(72);
}
void gateway(const Channels &ch,int ready) {
    sab::Limits limits{};limits.xmin=-20000;limits.xmax=20000;
    sab::Controller ctl(N,42,limits,350000000);
    for(unsigned t=0;t<2*N;++t) {
        const auto i=t%N;const auto fd=ch[i][0];
        transmit(fd,ctl.poll(i,sab::steady_ns()));sab::Frame state{},command{};
        insist(receive(fd,1500,state) && ctl.receive(state,sab::steady_ns(),command),"state");
        insist(t<N || command.kind==sab::command,"grant");
        transmit(fd,command);
    }
    insist(write(ready,"x",1)==1,"ready");for(;;)pause();
}
}
int main() {
    Channels ch{};int report[2],ready[2];
    insist(pipe(report)==0 && pipe(ready)==0,"pipes");
    for(auto &fds:ch) insist(socketpair(AF_UNIX,SOCK_DGRAM,0,fds.data())==0,"Unix datagram");
    std::array<pid_t,N> actors{};
    for(unsigned i=0;i<N;++i) {
        actors[i]=fork();insist(actors[i]>=0,"fork actor");
        if(!actors[i]) {
            for(unsigned j=0;j<N;++j) {close(ch[j][0]);if(i!=j)close(ch[j][1]);}
            close(report[0]);close(ready[0]);close(ready[1]);actuator(i,ch[i][1],report[1]);
        }
    }
    pid_t owner=fork();insist(owner>=0,"fork gateway");
    if(!owner) {
        alarm(8);
        close(report[0]);close(report[1]);close(ready[0]);for(auto &fds:ch)close(fds[1]);
        gateway(ch,ready[1]);
    }
    for(auto &fds:ch) {close(fds[0]);close(fds[1]);}
    close(ready[1]);close(report[1]);
    char flag=0;int state=0;
    insist(read(ready[0],&flag,1)==1,"gateway readiness");
    const auto kill_at=sab::steady_ns();
    insist(kill(owner,SIGKILL)==0 && waitpid(owner,&state,0)==owner && WIFSIGNALED(state)
           && WTERMSIG(state)==SIGKILL,"force gateway stop");
    unsigned idmask=0;
    for(unsigned i=0;i<N;++i) {
        Record r{};
        insist(read(report[0],&r,sizeof r)==ssize_t(sizeof r) && r.id>=0 && r.id<int(N)
               && r.first>0 && r.brake>kill_at && r.rest>=r.brake && r.distance>0,"independent brake");
        idmask|=(1u<<r.id);
    }
    for(auto pid:actors) insist(waitpid(pid,&state,0)==pid && WIFEXITED(state) && !WEXITSTATUS(state),"actor exit");
    insist(idmask==(1u<<N)-1,"four actors");
    std::puts("{\"actuator_processes\":4,\"gateway_sigkill\":true,\"independent_stops\":4}");
}
