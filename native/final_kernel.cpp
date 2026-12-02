#include "final_kernel.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr int kMaxRobots = 64;
constexpr int kFairTicks = 8;
}

extern "C" int32_t fb_grant(int32_t n, const int32_t *last, const int32_t *reward,
                            const uint8_t *eligible, int32_t tick, int32_t critical) {
    if (n < 0 || n > kMaxRobots || !last || !reward || !eligible ||
        tick < 0 || (critical != 0 && critical != 1)) return -2;
    int oldest = -1;
    int best = -1;
    for (int i = 0; i < n; ++i) {
        if (eligible[i] > 1 || last[i] > tick || reward[i] < 0) return -2;
        if (!eligible[i]) continue;
        if (oldest < 0 || last[i] < last[oldest]) oldest = i;
        if (best < 0 || reward[i] > reward[best] ||
            (reward[i] == reward[best] && last[i] < last[best])) best = i;
    }
    if (oldest < 0 || !critical || int64_t(tick) - last[oldest] >= kFairTicks) return oldest;
    return best;
}

extern "C" int32_t fb_token(int32_t n, const int32_t *request, const uint8_t *eligible) {
    if (n < 0 || n > kMaxRobots || !request || !eligible) return -2;
    int best = -1;
    for (int i = 0; i < n; ++i) {
        if (eligible[i] > 1) return -2;
        if (eligible[i] && (best < 0 || request[i] < request[best])) best = i;
    }
    return best;
}

extern "C" int32_t fb_copy(int32_t primary_value, int32_t retry_value,
                           int32_t success_permille, int32_t rescue_permille, int32_t mode) {
    if (primary_value < 0 || retry_value < 0 || success_permille < 0 ||
        success_permille > 1000 || rescue_permille < 0 || rescue_permille > 1000 ||
        mode < 0 || mode > 2) return -2;
    if (mode != 1) return mode == 2;
    return int64_t(retry_value) * rescue_permille > int64_t(primary_value) * success_permille;
}

extern "C" int32_t fb_limit(int32_t free_mm, int32_t ask_mm) {
    return std::max(0, std::min(free_mm, ask_mm));
}

extern "C" double fb_speed_step(double velocity, double distance, double requested_speed,
                                double acceleration, double dt) {
    if (!std::isfinite(velocity) || !std::isfinite(distance) || !std::isfinite(requested_speed) ||
        !std::isfinite(acceleration) || !std::isfinite(dt) || velocity < 0 || requested_speed < 0 ||
        acceleration <= 0 || dt <= 0) return -1.;
    const double q = std::max(0., (distance - .5 * velocity * dt) / (acceleration * dt * dt));
    const double n = std::floor((std::sqrt(1. + 8. * q) - 1.) / 2.);
    const double limit = acceleration * dt * (q + .5 * n * (n + 1.)) / (n + 1.);
    if (!std::isfinite(limit)) return -1.;
    return std::min(velocity + acceleration * dt,
                    std::max(velocity - acceleration * dt, std::min(requested_speed, limit)));
}

extern "C" int32_t fb_reachable(int32_t progress, double velocity, int32_t authorized,
                                double age_lo, double age_hi, double hold_left, double accel,
                                double speed, double dt, int32_t *lower, int32_t *upper) {
    if (!lower || !upper || progress < 0 || authorized < 0 || !(velocity >= 0) ||
        !std::isfinite(velocity) || !(age_lo >= 0) || !(age_hi >= age_lo) || !(hold_left >= 0)
        || !(accel > 0) || !(speed > 0) || !(dt > 0)) return -2;
    const double v_lo = std::max(0., velocity-.002);
    const double b = std::min(age_lo,v_lo/accel);
    const double retired = v_lo*b-.5*accel*b*b;
    const double lo = std::clamp(progress+std::floor(1000*retired)-1.,0.,double(authorized));
    const double t = age_hi+hold_left, v = std::min(speed,velocity+.002);
    const double ramp = std::min(t,std::max(0.,(speed-v)/accel));
    const double forward = v*ramp+.5*accel*ramp*ramp+speed*(t-ramp);
    const double top = std::min(speed,v+accel*t);
    const double hi = std::ceil(progress+2.+1000*(forward+top*top/(2*accel)+accel*dt*dt/8));
    if (!std::isfinite(lo) || !std::isfinite(hi)) return -2;
    *lower = static_cast<int32_t>(lo);
    *upper = static_cast<int32_t>(std::clamp(hi,lo,double(authorized)));
    return 0;
}

extern "C" int32_t fb_progress_value(int32_t lag, int32_t lead, int64_t remaining_ns,
                                     int32_t goal_gap, int32_t owns_exit, int32_t done,
                                     double speed, int64_t dt_ns) {
    if (lag<0 || lead<0 || dt_ns<=0 || remaining_ns<0 || goal_gap<0 ||
        dt_ns>1000000000 || !std::isfinite(speed) || speed<=0 ||
        (owns_exit!=0 && owns_exit!=1) || (done!=0 && done!=1)) return -2;
    const int64_t horizon = (int64_t(lead)+6)*dt_ns;
    const double shortage = std::max<int64_t>(0,horizon-remaining_ns)/1e9;
    const double dt = dt_ns/1e9;
    double value = std::nearbyint(1000*speed*(lag*dt+.75*shortage))+5.;
    if (owns_exit) value += std::nearbyint(1000*std::min(shortage,.4)*speed);
    value = std::min(value,double(std::max(8,goal_gap)))+int(!done);
    if (value>std::numeric_limits<int32_t>::max()) return -2;
    return static_cast<int32_t>(value);
}

extern "C" int32_t fb_safe_end(int32_t start, int32_t target, uint32_t cells,
                               const uint32_t *offsets, uint32_t count, const fb_interval *conflicts,
                               int32_t peers, const int32_t *lower, const int32_t *upper) {
    if (start < 0 || target < start || cells > 65535 || uint32_t(target) >= cells ||
        peers < 1 || peers > kMaxRobots + 1 || !lower || !upper ||
        !offsets || (count && !conflicts)) return -2;
    for (int32_t cell = start; cell <= target; ++cell) {
        const auto lo = offsets[cell], hi = offsets[cell + 1];
        if (lo > hi || hi > count) return -2;
        for (auto j = lo; j < hi; ++j) {
            const auto entry = conflicts[j];
            if (entry.peer >= peers || entry.first > entry.last) return -2;
            const auto a = lower[entry.peer], b = upper[entry.peer];
            if (a <= b && a <= entry.last && b >= entry.first) return cell;
        }
    }
    return target + 1;
}

extern "C" int32_t fb_authorize(int32_t start_mm, int32_t target_mm, int32_t ask_mm, int32_t cell_mm,
                                uint32_t cells, const uint32_t *offsets, uint32_t count,
                                const fb_interval *conflicts, int32_t peers,
                                const int32_t *lower, const int32_t *upper) {
    if (cell_mm < 1 || start_mm < 0 || target_mm < start_mm) return -2;
    const int32_t first = fb_safe_end(start_mm / cell_mm, target_mm / cell_mm, cells,
                                      offsets, count, conflicts, peers, lower, upper);
    if (first < 0) return -2;
    const int64_t upper_mm = int64_t(first) * cell_mm - 1;
    return static_cast<int32_t>(std::max<int64_t>(start_mm, std::min<int64_t>(
                                std::min(target_mm, ask_mm), upper_mm)));
}
