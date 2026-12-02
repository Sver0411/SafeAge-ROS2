#include "safeage.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace {
using std::isfinite;
bool finite_state(const sa_state &s) {
    return isfinite(s.x) && isfinite(s.y) && isfinite(s.vx) && isfinite(s.vy);
}
bool positive(double v) { return isfinite(v) && v > 0; }
bool nonnegative(double v) { return isfinite(v) && v >= 0; }
sa_vec2 limit_norm(sa_vec2 v, double bound) {
    const double len = std::hypot(v.x, v.y);
    if (len > bound) {
        const double scale = bound / len;
        return {v.x * scale, v.y * scale};
    }
    return v;
}
// Historical age interval and optional forecast widening, once per agent.
struct Ages { double s, lo, hi, extra; };
struct Support {
    double p[2], v[2];
    double at(size_t endpoint, double eta) const {
        return p[endpoint] + eta * v[endpoint];
    }
    // If one clock endpoint dominates throughout this blend interval, use
    // only it. Otherwise both linear inequalities are necessary.
    void active(double a, double b, size_t &first, size_t &last) const {
        const bool lo0 = at(0, a) >= at(1, a), lo1 = at(0, b) >= at(1, b);
        first = (!lo0 && !lo1) ? 1 : 0;
        last = (lo0 && lo1) ? 0 : 1;
    }
};
Support lower_support(sa_vec2 n, const sa_state &sample, const Ages &age, const sa_config &c) {
    const double q = n.x * sample.vx + n.y * sample.vy;
    const double limit = std::max(0., c.speed + q);
    Support support{};
    const double endpoints[] = {age.lo, age.hi};
    for (size_t i = 0; i < 2; ++i) {
        const double r = endpoints[i], h = r + age.extra;
        const double ramp = std::min(h, limit / c.accel);
        // Integral of min(A*t, V+q) up to h, including its constant tail.
        const double drift = (0.5 * c.accel * ramp) * ramp + limit * (h - ramp);
        support.p[i] = (age.s - r) * q + drift;
        support.v[i] = std::min(c.accel * h, limit);
    }
    return support;
}
bool prepare(const sa_state &current, const sa_state &sample, double age, double guard,
             double error, sa_vec2 requested, const sa_config &cfg, double tau, sa_work &w, Ages &interval) {
    if (!finite_state(sample) || !isfinite(current.vx) || !isfinite(current.vy) ||
        !isfinite(requested.x) || !isfinite(requested.y) || !nonnegative(age) ||
        !nonnegative(guard) || !nonnegative(error)) return false;
    const double speed_tol = cfg.speed * (1 + 32 * std::numeric_limits<double>::epsilon());
    if (std::hypot(current.vx, current.vy) > speed_tol ||
        std::hypot(sample.vx, sample.vy) > speed_tol) return false;
    const double d = cfg.dt;
    const double k = tau - d / 2;
    const sa_vec2 bounded = limit_norm(requested, cfg.accel);
    const sa_vec2 next = {current.vx + d * bounded.x, current.vy + d * bounded.y};
    if (std::hypot(next.x, next.y) > cfg.speed) {
        const sa_vec2 clipped = limit_norm(next, cfg.speed);
        w.nominal = {(clipped.x - current.vx) / d, (clipped.y - current.vy) / d};
    } else {
        w.nominal = bounded;
    }
    const double hi = age + error;
    interval = {age, std::max(0., age - error), hi, std::max(0., guard - hi)};
    if (!isfinite(hi) || !isfinite(guard + cfg.dt)) return false;
    const double mx = sample.x + age * sample.vx;
    const double my = sample.y + age * sample.vy;
    const double c[] = {0, d / 2, d, d + k};
    const double q[] = {0, 0, d * d / 2, d * tau};
    for (size_t j = 0; j < 4; ++j) {
        const double gain = q[j] / tau;
        const double gamma = c[j] - gain;
        sa_vertex &v = w.vertex[j];
        v = {mx + gamma * sample.vx, my + gamma * sample.vy,
             gain * sample.vx + q[j] * w.nominal.x,
             gain * sample.vy + q[j] * w.nominal.y,
             gamma, gain};
        if (!isfinite(v.x) || !isfinite(v.y) || !isfinite(v.dx) ||
            !isfinite(v.dy) || !isfinite(v.inflation) || !isfinite(v.inflation_delta))
            return false;
    }
    return true;
}

struct Margins {
    double lower = 0, upper = 1;
    double minimum_backup = std::numeric_limits<double>::infinity();
    double minimum_nominal = std::numeric_limits<double>::infinity();
    bool valid = true;
    void add(double base, double slope) {
        const double full = base + slope;
        if (!isfinite(base) || !isfinite(full)) { valid = false; return; }
        minimum_backup = std::min(minimum_backup, base);
        minimum_nominal = std::min(minimum_nominal, full);
        if (full < 0 && base < 0) { lower = 1; upper = 0; }
        else if (full < 0) upper = std::min(upper, base / -slope);
        else if (base < 0) lower = std::max(lower, -base / slope);
    }
};

sa_vec2 normal(double dx, double dy) {
    const double l = std::hypot(dx, dy);
    return l > 0 ? sa_vec2{dx / l, dy / l} : sa_vec2{1, 0};
}
// Whole-blend feasible interval for each retained clock endpoint; a pair has
// up to 2 x 2 combinations. No interpolation of the max-support envelope.
void geometric_rows(const sa_work &wi, const sa_work *wj, const Support &si,
                    const Support &sj, sa_vec2 n, sa_vec2 origin, double margin, Margins &m) {
    for (size_t k = 0; k < 4; ++k) {
        const sa_vertex &a = wi.vertex[k];
        const double gamma = a.inflation, gain = a.inflation_delta;
        double x = a.x - origin.x, y = a.y - origin.y, dx = a.dx, dy = a.dy;
        if (wj) {
            const sa_vertex &b = wj->vertex[k];
            x -= b.x; y -= b.y; dx -= b.dx; dy -= b.dy;
        }
        size_t il, iu, jl = 0, ju = 0;
        si.active(gamma, gamma + gain, il, iu);
        if (wj) sj.active(gamma, gamma + gain, jl, ju);
        const double geometric_base = n.x * x + n.y * y - margin;
        const double geometric_slope = n.x * dx + n.y * dy;
        for (size_t i = il; i <= iu; ++i) {
            for (size_t j = jl; j <= ju; ++j) {
                const double base = geometric_base - si.at(i, gamma) - sj.at(j, gamma);
                const double slope = geometric_slope - gain * (si.v[i] + sj.v[j]);
                m.add(base, slope);
            }
        }
    }
}
void put(uint8_t *dst, uint64_t bits, size_t n, bool le) {
    for (size_t i = 0; i < n; ++i) dst[le ? i : n - 1 - i] = static_cast<uint8_t>(bits >> (i * 8));
}
uint64_t get(const uint8_t *src, size_t n, bool le) {
    uint64_t x = 0;
    for (size_t i = 0; i < n; ++i) x |= uint64_t(src[le ? i : n - 1 - i]) << (i * 8);
    return x;
}
void put_double(uint8_t *dst, double value, bool le) {
    uint64_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    put(dst, bits, 8, le);
}
double get_double(const uint8_t *src, bool le) {
    const uint64_t bits = get(src, 8, le);
    double d;
    std::memcpy(&d, &bits, sizeof(d));
    return d;
}
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559, "requires binary64");
} // namespace

extern "C" {
size_t sa_workspace_bytes(size_t n) { return n <= SA_MAX_AGENTS ? n * sizeof(sa_work) : 0; }

int sa_filter(size_t n, const sa_state *states, const sa_state *samples,
              const double *ages, const double *guard_ages, const double *clock_errors,
              const sa_vec2 *desired, const sa_obstacle *obstacles, size_t obstacle_count,
              const sa_config *config, sa_work *work, sa_vec2 *commands, sa_result *result) {
    if (!n || n > SA_MAX_AGENTS || !config || !states || !samples || !ages || !desired ||
        !work || !commands || !result || obstacle_count > SA_MAX_OBSTACLES ||
        (obstacle_count && !obstacles)) return -1;
    const sa_config &c = *config;
    if (!isfinite(c.xmin) || !isfinite(c.xmax) || !isfinite(c.ymin) || !isfinite(c.ymax) ||
        c.xmin >= c.xmax || c.ymin >= c.ymax || !positive(c.dt) || !positive(c.accel) ||
        !positive(c.speed) || !nonnegative(c.radius) || !nonnegative(c.clearance)) return -1;
    for (size_t j = 0; j < obstacle_count; ++j)
        if (!isfinite(obstacles[j].x) || !isfinite(obstacles[j].y) ||
            !nonnegative(obstacles[j].radius)) return -1;
    const double tau = std::max(c.dt, c.speed / c.accel);
    Ages intervals[SA_MAX_AGENTS];
    for (size_t i = 0; i < n; ++i)
        if (!prepare(states[i], samples[i], ages[i], guard_ages ? guard_ages[i] : 0,
                     clock_errors ? clock_errors[i] : 0, desired[i], c, tau, work[i], intervals[i])) return -1;
    const double margin = c.radius + c.clearance;
    Margins m;
    const Support zero{};
    for (size_t i = 0; i < n; ++i) {
        const sa_vertex &a = work[i].vertex[0];
        auto fixed = [&](sa_vec2 nrm, sa_vec2 origin, double protected_distance) {
            const Support si = lower_support(nrm, samples[i], intervals[i], c);
            geometric_rows(work[i], nullptr, si, zero, nrm, origin, protected_distance, m);
        };
        fixed({1, 0}, {c.xmin, 0}, margin);
        fixed({-1, 0}, {c.xmax, 0}, margin);
        fixed({0, 1}, {0, c.ymin}, margin);
        fixed({0, -1}, {0, c.ymax}, margin);
        for (size_t j = 0; j < obstacle_count; ++j) {
            const sa_obstacle &o = obstacles[j];
            fixed(normal(a.x - o.x, a.y - o.y), {o.x, o.y}, margin + o.radius);
        }
        for (size_t j = 0; j < i; ++j) {
            const sa_vertex &b = work[j].vertex[0];
            const sa_vec2 nrm = normal(a.x - b.x, a.y - b.y);
            const Support si = lower_support(nrm, samples[i], intervals[i], c);
            const Support sj = lower_support({-nrm.x, -nrm.y}, samples[j], intervals[j], c);
            geometric_rows(work[i], &work[j], si, sj, nrm, {0, 0}, margin + c.radius, m);
        }
    }
    if (!m.valid) return -1;
    const double alpha = m.lower > m.upper ? 0. : m.upper;
    bool final_brake = alpha == 0;
    if (final_brake) {
        for (size_t i = 0; i < n; ++i)
            if (std::hypot(states[i].vx, states[i].vy) > c.accel * c.dt) final_brake = false;
    }
    // Truncating the entire fleet together preserves the certified joint path.
    const double brake_gain = -(1 - alpha) / (final_brake ? c.dt : tau);
    for (size_t i = 0; i < n; ++i) {
        commands[i] = {brake_gain * states[i].vx + alpha * work[i].nominal.x,
                       brake_gain * states[i].vy + alpha * work[i].nominal.y};
    }
    *result = {alpha, alpha == 0 ? m.minimum_backup : (alpha == 1 ? m.minimum_nominal : 0)};
    return 0;
}

int sa_schedule(size_t n, const double *criticality, const double *sensitivity,
                const double *probability, size_t budget, uint32_t *selected) {
    if (n > SA_MAX_AGENTS || (n && (!criticality || !sensitivity || !probability)) ||
        (budget && n && !selected)) return -1;
    budget = std::min(n, budget);
    size_t count = 0;
    double scores[SA_MAX_AGENTS];
    for (size_t i = 0; i < n; ++i) {
        if (!nonnegative(criticality[i]) || !nonnegative(sensitivity[i]) ||
            !nonnegative(probability[i]) || probability[i] > 1) return -1;
        const double score = criticality[i] * sensitivity[i] * probability[i];
        if (!isfinite(score)) return -1;
        scores[i] = score;
        if (budget == 0) continue;
        size_t pos = count;
        while (pos && score > scores[selected[pos - 1]]) {
            if (pos < budget) selected[pos] = selected[pos - 1];
            --pos;
        }
        if (pos < budget) selected[pos] = static_cast<uint32_t>(i);
        if (count < budget) ++count;
    }
    return static_cast<int>(count);
}

int sa_encode(const sa_packet *packet, int little_endian, uint8_t *bytes, size_t capacity) {
    if (!packet || !bytes || capacity < SA_PACKET_BYTES || (little_endian != 0 && little_endian != 1))
        return -1;
    const bool le = little_endian != 0;
    bytes[0] = 0; bytes[1] = static_cast<uint8_t>(le); bytes[2] = 0; bytes[3] = 0;
    put(bytes + 4, static_cast<uint64_t>(packet->source_time_ns), 8, le);
    put(bytes + 12, packet->sequence, 8, le);
    put(bytes + 20, packet->agent_id, 4, le);
    std::memset(bytes + 24, 0, 4);
    put_double(bytes + 28, packet->state.x, le); put_double(bytes + 36, packet->state.y, le);
    put_double(bytes + 44, packet->state.vx, le); put_double(bytes + 52, packet->state.vy, le);
    return 0;
}

int sa_decode(const uint8_t *bytes, size_t length, sa_packet *packet) {
    if (!bytes || !packet || length != SA_PACKET_BYTES || bytes[0] || bytes[1] > 1 ||
        bytes[2] || bytes[3]) return -1;
    const bool le = bytes[1] != 0;
    const uint64_t stamp = get(bytes + 4, 8, le);
    std::memcpy(&packet->source_time_ns, &stamp, sizeof(stamp));
    packet->sequence = get(bytes + 12, 8, le);
    packet->agent_id = static_cast<uint32_t>(get(bytes + 20, 4, le));
    packet->state = {get_double(bytes + 28, le), get_double(bytes + 36, le),
                     get_double(bytes + 44, le), get_double(bytes + 52, le)};
    return 0;
}
} // extern "C"
