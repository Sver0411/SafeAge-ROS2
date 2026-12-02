#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
/* Stateless, bounded integer ABI. All arrays are caller-owned.
 * Invalid input returns -2; no eligible stream returns -1. */
int32_t fb_grant(int32_t n, const int32_t *last, const int32_t *reward,
                 const uint8_t *eligible, int32_t tick, int32_t critical);
int32_t fb_token(int32_t n, const int32_t *request, const uint8_t *eligible);
int32_t fb_copy(int32_t primary_value, int32_t retry_value, int32_t success_permille,
                int32_t rescue_permille, int32_t mode);
int32_t fb_limit(int32_t free_mm, int32_t ask_mm);
double fb_speed_step(double velocity, double distance, double requested_speed,
                     double acceleration, double dt);
int32_t fb_reachable(int32_t progress, double velocity, int32_t authorized, double age_lo,
                     double age_hi, double hold_left, double accel, double speed, double dt,
                     int32_t *lower, int32_t *upper);
int32_t fb_progress_value(int32_t lag_ticks, int32_t lead_ticks, int64_t remaining_ns,
                          int32_t goal_gap_mm, int32_t owns_exit, int32_t done,
                          double speed, int64_t dt_ns);
typedef struct {
    uint16_t peer, first, last;
} fb_interval;
/* offsets has cells+1 entries, conflicts has count entries. Each interval is
 * inclusive. A disused peer may have a reversed (empty) occupied interval. */
int32_t fb_safe_end(int32_t start, int32_t target, uint32_t cells,
                    const uint32_t *offsets, uint32_t count, const fb_interval *conflicts,
                    int32_t peers, const int32_t *lower, const int32_t *upper);
int32_t fb_authorize(int32_t start_mm, int32_t target_mm, int32_t ask_mm, int32_t cell_mm,
                     uint32_t cells, const uint32_t *offsets, uint32_t count,
                     const fb_interval *conflicts, int32_t peers,
                     const int32_t *lower, const int32_t *upper);
#ifdef __cplusplus
}
#endif
