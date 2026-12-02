#include "safeage_services.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace {
uint8_t quantile(const sa_calibrator &c) {
    if (c.level <= 0.) return c.overflow;
    if (!c.used) return c.initial;
    const int rank = std::max(1, static_cast<int>(std::ceil((c.used + 1) * (1. - c.level))));
    if (rank > c.used) return c.overflow;
    int count = 0;
    for (unsigned label = 1; label <= c.overflow; ++label) {
        count += c.histogram[label];
        if (count >= rank) return static_cast<uint8_t>(label);
    }
    return c.overflow;
}
}

extern "C" {
int sa_calibration_init(sa_calibrator *c, double target, double step,
                        uint32_t max_delay, uint32_t initial_upper) {
    if (!c || !(target > 0 && target < 1) || !std::isfinite(step) || step <= 0
        || !max_delay || max_delay > SA_CAL_MAX_DELAY
        || !initial_upper || initial_upper > max_delay + 1) return -1;
    *c = {};
    c->target = target; c->level = target; c->step = step;
    c->overflow = static_cast<uint8_t>(max_delay + 1);
    c->initial = static_cast<uint8_t>(initial_upper);
    c->upper = c->initial;
    c->pending = 1;
    return 0;
}

int sa_calibration_step(sa_calibrator *c, uint64_t tick, int delivered) {
    if (!c || !c->overflow || tick <= c->last_tick || (delivered != 0 && delivered != 1)) return -1;
    c->last_tick = tick;
    const uint64_t elapsed = tick - c->issue_tick;
    if (c->pending && (delivered || elapsed >= c->overflow)) {
        const auto label = static_cast<uint8_t>(std::min<uint64_t>(elapsed, c->overflow));
        const int missed = label > c->upper;
        c->resolved += 1; c->misses += missed;
        c->level = std::min(1., c->level + c->step * (c->target - missed));
        if (c->used == SA_CAL_WINDOW) --c->histogram[c->ring[c->next]];
        else ++c->used;
        c->ring[c->next] = label;
        ++c->histogram[label];
        c->next = static_cast<uint8_t>((c->next + 1) % SA_CAL_WINDOW);
        c->pending = 0;
    }
    if (delivered) {
        c->upper = quantile(*c);
        c->issue_tick = tick;
        c->pending = 1;
    }
    return c->upper;
}

int sa_priority(size_t n, const sa_state *samples, const double *ages,
                const double *clock_errors, const double *probability,
                const sa_obstacle *obstacles, size_t obstacle_count,
                const sa_config *config, double lookahead_s, double regularizer_m,
                size_t budget, uint32_t *selected) {
    if (!n || n > SA_MAX_AGENTS || !samples || !ages || !probability || !config
        || obstacle_count > SA_MAX_OBSTACLES || (obstacle_count && !obstacles)
        || !std::isfinite(lookahead_s) || lookahead_s < 0 || !std::isfinite(regularizer_m)
        || regularizer_m <= 0) return -1;
    const sa_config &c = *config;
    if (!std::isfinite(c.dt) || !std::isfinite(c.accel) || !std::isfinite(c.speed)
        || !std::isfinite(c.xmin) || !std::isfinite(c.xmax) || c.xmin >= c.xmax
        || !std::isfinite(c.ymin) || !std::isfinite(c.ymax) || c.ymin >= c.ymax
        || !std::isfinite(c.radius) || c.radius < 0 || c.dt <= 0 || c.speed <= 0 || c.accel <= 0) return -1;
    for (size_t j = 0; j < obstacle_count; ++j)
        if (!std::isfinite(obstacles[j].x) || !std::isfinite(obstacles[j].y)
            || !std::isfinite(obstacles[j].radius) || obstacles[j].radius < 0) return -1;
    sa_vec2 centers[SA_MAX_AGENTS];
    double criticality[SA_MAX_AGENTS], benefit[SA_MAX_AGENTS];
    const double tau = std::max(c.dt, c.speed / c.accel) + c.dt / 2;
    const auto rho = [&](double h) { return c.accel * h * (h / 2 + tau); };
    for (size_t i = 0; i < n; ++i) {
        const auto &s = samples[i];
        const double e = clock_errors ? clock_errors[i] : 0;
        if (!std::isfinite(ages[i]) || ages[i] < 0 || !std::isfinite(e) || e < 0) return -1;
        const double h = ages[i] + lookahead_s;
        const double x = s.x + h * s.vx, y = s.y + h * s.vy;
        if (!std::isfinite(x) || !std::isfinite(y)) return -1;
        centers[i] = {x, y};
        double clearance = std::min({x - c.xmin, c.xmax - x, y - c.ymin, c.ymax - y}) - c.radius;
        for (size_t j = 0; j < obstacle_count; ++j) {
            const auto &o = obstacles[j];
            clearance = std::min(clearance, std::hypot(x - o.x, y - o.y) - o.radius - c.radius);
        }
        for (size_t j = 0; j < i; ++j) {
            const double pair_gap = std::hypot(x - centers[j].x, y - centers[j].y) - 2*c.radius;
            criticality[j] = std::min(criticality[j], pair_gap);
            clearance = std::min(clearance, pair_gap);
        }
        criticality[i] = clearance;
        benefit[i] = rho(ages[i] + c.dt + e) - rho(e);
    }
    for (size_t i = 0; i < n; ++i)
        criticality[i] = 1. / (regularizer_m + std::max(0., criticality[i]));
    return sa_schedule(n, criticality, benefit, probability, budget, selected);
}
}
