#ifndef SAFEAGE_CORE_HPP
#define SAFEAGE_CORE_HPP
#include "safeage.h"
#include <array>
#include <cstddef>

namespace safeage {
// Caller-owned fixed capacity for direct C++17 use. All operations share the C ABI.
template <std::size_t N>
struct Workspace {
    static_assert(N > 0 && N <= SA_MAX_AGENTS, "unsupported fleet size");
    std::array<sa_work, N> entries{};
    int filter(const sa_state (&current)[N], const sa_state (&samples)[N],
               const double (&ages)[N], const double *guard_ages, const double *clock_errors,
               const sa_vec2 (&desired)[N], const sa_obstacle *obstacles,
               std::size_t obstacle_count, const sa_config &config,
               sa_vec2 (&commands)[N], sa_result &result) {
        return sa_filter(N, current, samples, ages, guard_ages, clock_errors, desired,
                         obstacles, obstacle_count, &config, entries.data(), commands, &result);
    }
};
} // namespace safeage
#endif
