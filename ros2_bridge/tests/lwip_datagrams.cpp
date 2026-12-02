// The raw UDP API below traverses the stack's UDP and IPv4 input/output paths.
// Nothing in this test opens a host socket or forwards to a physical interface.
#include "exchange.hpp"
#include "route_live.hpp"
extern "C" {
#include "lwip/init.h"
#include "lwip/udp.h"
#include "netif/loopif.h"
}
#include <array>
#include <cstdio>

class Loopback {
    netif nic_{};
    ip_addr localhost_{};
    udp_pcb *receiver_{};
    std::array<udp_pcb *, 4> sources_{};
    unsigned received_ = 0;
    uint16_t port_ = 0;
    u16_t size_ = 0;
    std::array<u8_t, 256> bytes_{};
    static constexpr u16_t destination_port = 24000;

    static void receive(void *arg, udp_pcb *, pbuf *pkt, ip_addr *, u16_t port) {
        auto &link = *static_cast<Loopback *>(arg);
        link.port_ = port;
        link.size_ = pbuf_copy_partial(pkt, link.bytes_.data(), link.bytes_.size(), 0);
        ++link.received_;
        pbuf_free(pkt);
    }

public:
    Loopback() {
        lwip_init();
        ip_addr mask{}, route{};
        IP4_ADDR(&localhost_,127,0,0,1);
        IP4_ADDR(&mask,255,0,0,0);
        check(netif_add(&nic_, &localhost_, &mask, &route, nullptr, loopif_init, ip_input), "netif");
        netif_set_up(&nic_);
        receiver_ = udp_new();
        check(receiver_ && udp_bind(receiver_, &localhost_, destination_port) == ERR_OK, "UDP receiver");
        udp_recv(receiver_, receive, this);
        for (unsigned i=0; i<sources_.size(); ++i) {
            sources_[i] = udp_new();
            check(sources_[i] && udp_bind(sources_[i], &localhost_, destination_port+1+i) == ERR_OK,
                  "UDP publisher port");
            udp_recv(sources_[i],receive,this);
        }
    }
    ~Loopback() {
        for (auto *source: sources_) udp_remove(source);
        udp_remove(receiver_);
        netif_remove(&nic_);
    }
    std::array<uint8_t,256> transmit(unsigned sender,bool down,const uint8_t *bytes,std::size_t size) {
        pbuf *pkt = pbuf_alloc(PBUF_TRANSPORT, static_cast<u16_t>(size), PBUF_RAM);
        check(pkt && pbuf_take(pkt, bytes, size) == ERR_OK, "pbuf");
        const unsigned before = received_;
        auto status = udp_sendto(down?receiver_:sources_.at(sender), pkt, &localhost_, down?destination_port+1+sender:destination_port);
        pbuf_free(pkt);
        check(status == ERR_OK, "UDP send");
        netif_poll(&nic_);
        check(received_ == before+1 && size_ == size && port_ == (down?destination_port:destination_port+1+sender),
              "UDP routing or payload length");
        return bytes_;
    }
    bool send_receive(safeage_bridge::Telemetry &gateway,unsigned sender,const uint8_t *bytes,std::size_t size,int64_t now) {
        return gateway.ingest(transmit(sender,false,bytes,size).data(),size,now);
    }
};

int main() {
    try {
        Loopback link;
        if(std::getenv("SAB_LIVE_MAP")) exercise_route(link,"lwip");
        else {exercise(link);exercise_v2(link,"lwip");}
        std::puts("lwIP IPv4/UDP loopback passed, four distinct robot ports");
    } catch (const std::exception &e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
}
