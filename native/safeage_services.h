#ifndef SAFEAGE_SERVICES_H
#define SAFEAGE_SERVICES_H
#include "safeage.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Optional bounded-state services. The common controller/codec ABI is in safeage.h.
   One outstanding inter-delivery ticket per device, one ACK at most per slot.
   Initialize at bootstrap tick 0. A forecast of max_delay + 1 is an abstention
   on the uncapped gap. Caller owns storage and calls step in increasing tick order. */
enum { SA_CAL_WINDOW = 128, SA_CAL_MAX_DELAY = 254 };
typedef struct {
    uint64_t issue_tick, last_tick, resolved, misses;
    double target, level, step;
    uint8_t ring[SA_CAL_WINDOW], histogram[256];
    uint8_t used, next, upper, overflow, initial, pending;
} sa_calibrator;
int sa_calibration_init(sa_calibrator *c, double target, double step,
                        uint32_t max_delay, uint32_t initial_upper);
int sa_calibration_step(sa_calibrator *c, uint64_t tick, int delivered);
/* Geometry and age-derived priorities followed by the common top-k selection.
   lookahead_s, regularizer_m, clock errors and DT are in SI units. */
int sa_priority(size_t n, const sa_state *samples, const double *ages,
                const double *clock_errors, const double *probability,
                const sa_obstacle *obstacles, size_t obstacle_count,
                const sa_config *config, double lookahead_s, double regularizer_m,
                size_t budget, uint32_t *selected);
#ifdef __cplusplus
}
#endif
#endif
