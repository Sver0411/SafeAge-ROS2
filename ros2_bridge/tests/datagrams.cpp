// Both modes exercise the OS datagram path; UDP uses four distinct IPv4 source ports.
#include "exchange.hpp"
#include "route_live.hpp"
#include <arpa/inet.h>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <poll.h>
#include <stdexcept>
#include <system_error>
#include <sys/socket.h>
#include <unistd.h>

namespace {
void system_check(bool ok, const char *op) {
    if (!ok) throw std::system_error(errno, std::generic_category(), op);
}
class Link {
    int server_ = -1;
    std::array<int,4> sources_{-1,-1,-1,-1};
    bool udp_;
    std::array<sockaddr_in,4> clients_{};
    sockaddr_in addr_{};
public:
    explicit Link(bool udp) : udp_(udp) {
        if (udp_) {
            server_ = socket(AF_INET, SOCK_DGRAM, 0);
            system_check(server_ >= 0, "socket");
            addr_.sin_family = AF_INET;
            addr_.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            system_check(bind(server_, reinterpret_cast<sockaddr*>(&addr_), sizeof(addr_)) == 0,
                         "bind(127.0.0.1)");
            socklen_t length = sizeof(addr_);
            system_check(getsockname(server_, reinterpret_cast<sockaddr*>(&addr_), &length) == 0,
                         "getsockname");
            for (unsigned i=0;i<sources_.size();++i) {
                auto &source=sources_[i];
                source = socket(AF_INET, SOCK_DGRAM, 0);
                system_check(source >= 0, "sender socket");
                auto &client=clients_[i];client.sin_family=AF_INET;
                client.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
                system_check(bind(source,reinterpret_cast<sockaddr*>(&client),sizeof(client))==0,"source bind");
                length=sizeof(client);
                system_check(getsockname(source,reinterpret_cast<sockaddr*>(&client),&length)==0,"source port");
            }
        } else {
            int pair[2];
            system_check(socketpair(AF_UNIX, SOCK_DGRAM, 0, pair) == 0, "socketpair");
            sources_[0] = pair[0];
            server_ = pair[1];
        }
    }
    ~Link() {
        if (server_ >= 0) close(server_);
        for (int source: sources_) if (source >= 0) close(source);
    }
    std::array<uint8_t,256> transmit(unsigned sender,bool down,const uint8_t *bytes,std::size_t size) {
        auto &addr=down?clients_[sender]:addr_;
        const int peer=udp_?sources_[sender]:sources_[0];
        const int tx=down?server_:peer, rx=down?peer:server_;
        const auto sent = udp_ ? sendto(tx, bytes, size, 0,
                    reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) :
                    send(tx, bytes, size, 0);
        system_check(sent == static_cast<ssize_t>(size), "send datagram");
        pollfd fd{rx, POLLIN, 0};
        check(poll(&fd, 1, 1000) == 1, "datagram deadline");
        std::array<uint8_t,256> buffer{};
        const auto count = recv(rx, buffer.data(), buffer.size(), 0);
        system_check(count >= 0, "receive datagram");
        check(static_cast<std::size_t>(count)==size,"datagram length");return buffer;
    }
    bool send_receive(safeage_bridge::Telemetry &gateway,unsigned sender,const uint8_t *b,
                      std::size_t size,int64_t now) {
        return gateway.ingest(transmit(sender,false,b,size).data(),size,now);
    }
};

}
int main(int argc, char **argv) {
    if (argc != 2 || (std::strcmp(argv[1], "udp") && std::strcmp(argv[1], "local"))) return 2;
    try {
        Link link(std::strcmp(argv[1], "udp") == 0);
        if(std::getenv("SAB_LIVE_MAP")) exercise_route(link,argv[1]);
        else {exercise(link);exercise_v2(link,argv[1]);}
        std::printf("%s datagrams: admission, four robots, grant, deadline, clock reset passed\n",
                    argv[1]);
    } catch (const std::system_error &e) {
        std::fprintf(stderr, "%s\n", e.what());
        return (e.code().value() == EPERM || e.code().value() == EACCES) ? 77 : 1;
    } catch (const std::exception &e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
}
