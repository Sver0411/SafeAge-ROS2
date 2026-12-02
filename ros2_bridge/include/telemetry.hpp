// Transport-independent admission and grant logic shared by rclcpp and the socket harness.
#pragma once
#include "safeage.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace safeage_bridge {
struct Decision {
    uint32_t robot;
    bool hold;
};

class Telemetry {
    struct Slot {
        sa_packet packet{};
        bool seen = false;
    };
    static constexpr std::size_t capacity = 64;
    std::array<Slot, capacity> slots_{};
    std::size_t count_;
    int64_t skew_, deadline_, last_now_ = -1;
    double radius_, acceleration_;

    // Any backward clock step invalidates the time mapping and the entire cache.
    bool tick(int64_t now) {
        if (now < last_now_) slots_ = {};
        last_now_ = now;
        return now >= 0;
    }

public:
    Telemetry(std::size_t count, int64_t skew, int64_t deadline, double radius,
              double acceleration) : count_(count), skew_(skew), deadline_(deadline),
                                     radius_(radius), acceleration_(acceleration) {
        if (!count || count > capacity || skew < 0 || deadline <= skew ||
            !(radius > 0) || !std::isfinite(radius) || !(acceleration > 0) ||
            !std::isfinite(acceleration)) throw std::invalid_argument("invalid fleet parameters");
    }

    bool ingest(const uint8_t *data, std::size_t size, int64_t now) {
        if (!tick(now)) return false;
        sa_packet packet{};
        if (sa_decode(data, size, &packet) != 0 || packet.agent_id >= count_ ||
            packet.source_time_ns < 0 || packet.source_time_ns - now > skew_) return false;
        const auto &state = packet.state;
        if (!std::isfinite(state.x) || !std::isfinite(state.y) ||
            !std::isfinite(state.vx) || !std::isfinite(state.vy)) return false;
        auto &slot = slots_[packet.agent_id];
        if (slot.seen && (packet.sequence <= slot.packet.sequence ||
                          packet.source_time_ns < slot.packet.source_time_ns)) return false;
        slot = {packet, true};
        return true;
    }

    // The local control task supplies its own workspace and actuator velocity.
    // Export measured packet ages even beyond the communications deadline.
    bool read_samples(int64_t now, sa_state *samples, double *ages, std::size_t count) {
        if (!tick(now) || !samples || !ages || count != count_) return false;
        for (std::size_t i = 0; i < count_; ++i) if (!slots_[i].seen) return false;
        for (std::size_t i = 0; i < count_; ++i) {
            const auto &p = slots_[i].packet;
            samples[i] = p.state;
            ages[i] = static_cast<double>(std::max<int64_t>(0, now - p.source_time_ns)) * 1e-9;
        }
        return true;
    }

    Decision select(int64_t now) {
        if (!tick(now)) return {0, true};
        std::array<double, capacity> x{}, y{}, age{}, error{}, weight{}, gain{}, delivery{};
        bool hold = false;
        for (std::size_t i = 0; i < count_; ++i) {
            const auto &slot = slots_[i];
            if (!slot.seen) return {static_cast<uint32_t>(i), true};
            const int64_t measured = now - slot.packet.source_time_ns;
            hold |= measured >= deadline_ - skew_;
            const double tau = static_cast<double>(std::max<int64_t>(0, measured)) * 1e-9;
            age[i] = tau + static_cast<double>(skew_) * 1e-9;
            const auto &s = slot.packet.state;
            x[i] = s.x + tau * s.vx;
            y[i] = s.y + tau * s.vy;
            error[i] = std::hypot(s.vx, s.vy) * static_cast<double>(skew_) * 1e-9 +
                       0.5 * acceleration_ * age[i] * age[i];
            if (!std::isfinite(x[i]) || !std::isfinite(y[i]) || !std::isfinite(error[i]))
                return {static_cast<uint32_t>(i), true};
        }
        for (std::size_t i = 0; i < count_; ++i) {
            double slack = 1.0;
            for (std::size_t j = 0; j < count_; ++j) {
                if (i == j) continue;
                const double pair_slack = std::hypot(x[i]-x[j], y[i]-y[j]) -
                                          2.0*radius_ - error[i] - error[j];
                if (!std::isfinite(pair_slack)) return {static_cast<uint32_t>(i), true};
                slack = std::min(slack, pair_slack);
            }
            weight[i] = 1.0 / (0.01 + std::max(0.0, slack));
            // One 10-ms slot. This bridge has homogeneous links and no RF telemetry.
            const double next = age[i] + 0.01;
            gain[i] = 0.5 * acceleration_ * (next*next - 0.01*0.01);
            delivery[i] = 1.0;
        }
        uint32_t winner{};
        if (sa_schedule(count_, weight.data(), gain.data(), delivery.data(), 1, &winner) != 1)
            return {0, true};
        return {winner, hold};
    }
};
} // namespace safeage_bridge
