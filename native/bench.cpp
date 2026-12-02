#include "safeage_core.hpp"
#include "safeage_services.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <vector>

namespace {
using clock_type = std::chrono::steady_clock;
using Begin = void (*)();
using End = void (*)(uint64_t *, uint64_t *);
void fail(const char *why) { std::fprintf(stderr, "%s\n", why); std::exit(2); }

template <size_t N> struct Fixture {
    sa_state live[N]{}, samples[N]{};
    sa_vec2 desired[N]{}, commands[N]{};
    double ages[N]{}, guard[N]{}, clock_error[N]{};
    double probability[N]{};
    sa_calibrator calibration[N]{};
    uint32_t selected[N]{};
    safeage::Workspace<N> workspace{};
    const sa_obstacle obstacles[4] = {{-2, -2, .6}, {20, 4, .6}, {2, 20, .6}, {15, 15, .6}};
    const sa_config config = {-5, 25, -5, 25, .01, 2., 1., .12, .02};
    sa_result result{};
    uint8_t wire[SA_PACKET_BYTES]{};
    sa_packet frame{};
    uint64_t ticks = 0;
    Fixture() {
        for (size_t i = 0; i < N; ++i) {
            live[i] = {1.5 * (i % 8), 1.5 * (i / 8), .25, -.125};
            ages[i] = .03 + .001 * (i % 13); guard[i] = ages[i] + .015; clock_error[i] = .0005;
            samples[i] = {live[i].x - ages[i] * live[i].vx, live[i].y - ages[i] * live[i].vy,
                          live[i].vx, live[i].vy};
            desired[i] = {-.375, .24};
            if (sa_calibration_init(&calibration[i], .15, .05, 14, std::min<size_t>(N, 15)))
                fail("failed to initialize calibration");
            probability[i] = .85 + .01 * static_cast<double>(i % 8);
        }
    }
    int step() {
        // The pose fixture stays fixed. Per-link ages, ACKs and rank windows
        // evolve across ticks; this is a kernel cost measurement.
        ++ticks;
        if (sa_priority(N, samples, ages, clock_error, probability, obstacles, 4, &config,
                        .5, .25, 1, selected) != 1) return -1;
        const auto id = selected[0];
        frame = {static_cast<int64_t>(ticks) * 10000000, ticks, id, live[id]};
        if (sa_encode(&frame, 1, wire, sizeof(wire))) return -1;
        const bool delivered = ticks % 7 != 0 && ticks % 47 > 2;
        if (delivered) {
            if (sa_decode(wire, sizeof(wire), &frame)) return -1;
            samples[id] = frame.state;
        }
        probability[id] = .88 * probability[id] + .12 * static_cast<int>(delivered);
        for (size_t i = 0; i < N; ++i) {
            const bool ack = delivered && i == id;
            ages[i] = ack ? 0 : ages[i] + config.dt;
            const int upper = sa_calibration_step(&calibration[i], ticks, ack);
            if (upper < 0) return -1;
            guard[i] = std::min(14, upper) * config.dt;
        }
        return workspace.filter(live, samples, ages, guard, clock_error, desired, obstacles, 4,
                                config, commands, result);
    }
};
size_t rank(size_t n, double p) { return static_cast<size_t>(std::ceil(p * n)) - 1; }
template <size_t N> void bench(size_t repetitions, Begin begin, End end) {
    Fixture<N> f;
    std::vector<double> times(repetitions);
    uint64_t heap_calls = 0, heap_bytes = 0;
    // Observe the first control call as well as steady-state calls.
    begin();
    if (f.step()) fail("invalid cold step");
    end(&heap_calls, &heap_bytes);
    for (int i = 0; i < 50; ++i) if (f.step()) fail("invalid warmup step");
    for (size_t i = 0; i < repetitions; ++i) {
        uint64_t events = 0, bytes = 0;
        begin();
        const auto t0 = clock_type::now();
        const int status = f.step();
        const auto t1 = clock_type::now();
        end(&events, &bytes);
        if (status) fail("invalid timed step");
        times[i] = std::chrono::duration<double, std::micro>(t1 - t0).count();
        heap_calls += events; heap_bytes += bytes;
    }
    std::sort(times.begin(), times.end());
    std::printf("%zu,%zu,%.3f,%.3f,%.3f,%.3f,%.3f,%zu,%zu,%llu,%llu\n",
                N, repetitions, times.front(), times[rank(repetitions, .5)],
                times[rank(repetitions, .95)], times[rank(repetitions, .99)], times.back(),
                sa_workspace_bytes(N), sizeof(f), static_cast<unsigned long long>(heap_calls),
                static_cast<unsigned long long>(heap_bytes));
    if (heap_calls || heap_bytes) fail("observed allocation in control step");
}

// A direct, independently compiled C++ caller for ctypes side-by-side checks.
int parity() {
    uint32_t n, count;
    while (std::fread(&n, sizeof(n), 1, stdin) == 1) {
        if (n == 0 || n > SA_MAX_AGENTS || std::fread(&count, sizeof(count), 1, stdin) != 1 ||
            count > SA_MAX_OBSTACLES) fail("bad fixture size");
        sa_config cfg{}; sa_state live[64], samples[64]; sa_vec2 desired[64], commands[64];
        sa_obstacle obstacles[SA_MAX_OBSTACLES]; sa_work work[64]; sa_result result{};
        double ages[64], guard[64], errors[64], crit[64], sens[64], prob[64]; uint32_t selected[64];
        auto read = [](auto *p, size_t k) {
            if (std::fread(p, sizeof(*p), k, stdin) != k) fail("short fixture");
        };
        read(&cfg, 1); read(live, n); read(samples, n); read(ages, n); read(guard, n);
        read(errors, n); read(desired, n); read(obstacles, count);
        read(crit, n); read(sens, n); read(prob, n);
        const int status = sa_filter(n, live, samples, ages, guard, errors, desired, obstacles, count,
                                     &cfg, work, commands, &result);
        const int selected_count = sa_schedule(n, crit, sens, prob, 3, selected);
        if (status || selected_count < 0) fail("bad parity trial");
        std::fwrite(commands, sizeof(sa_vec2), n, stdout);
        std::fwrite(&result, sizeof(result), 1, stdout);
        std::fwrite(selected, sizeof(uint32_t), static_cast<size_t>(selected_count), stdout);
    }
    return 0;
}
}
int main(int argc, char **argv) {
    if (argc == 2 && std::strcmp(argv[1], "--parity") == 0) return parity();
    const int repetitions = argc == 2 ? std::atoi(argv[1]) : 1000;
    if (repetitions < 1 || repetitions > 1000000) fail("iterations must be in [1,1000000]");
    auto begin = reinterpret_cast<Begin>(dlsym(RTLD_DEFAULT, "sa_probe_begin"));
    auto end = reinterpret_cast<End>(dlsym(RTLD_DEFAULT, "sa_probe_end"));
    if (!begin || !end) fail("heap probe not loaded");
    uint64_t calls = 0, bytes = 0;
    void *(*volatile allocate)(size_t) = std::malloc;
    begin();
    void *positive_control = allocate(37);
    end(&calls, &bytes);
    std::free(positive_control);
    if (calls < 1 || bytes < 37) fail("allocator probe missed positive control");
    std::fprintf(stderr, "allocator positive control: %llu calls, %llu bytes\n",
                 static_cast<unsigned long long>(calls), static_cast<unsigned long long>(bytes));
    std::puts("n,iterations,min_us,p50_us,p95_us,p99_us,max_us,workspace_bytes,caller_state_bytes,heap_events,heap_requested_bytes");
    bench<4>(repetitions, begin, end); bench<8>(repetitions, begin, end);
    bench<16>(repetitions, begin, end); bench<32>(repetitions, begin, end);
    bench<64>(repetitions, begin, end);
    return 0;
}
