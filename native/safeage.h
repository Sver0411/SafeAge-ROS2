#ifndef SAFEAGE_H
#define SAFEAGE_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

enum { SA_MAX_AGENTS = 64, SA_MAX_OBSTACLES = 256, SA_PACKET_BYTES = 60 };
typedef struct { double x, y; } sa_vec2;
typedef struct { double x, y, vx, vy; } sa_state;
typedef struct { double x, y, radius; } sa_obstacle;
typedef struct {
    double xmin, xmax, ymin, ymax, dt, accel, speed, radius, clearance;
} sa_config;
typedef struct {
    int64_t source_time_ns;
    uint64_t sequence;
    uint32_t agent_id;
    sa_state state;
} sa_packet;
/* Scratch is caller-owned, naturally aligned, reusable and exactly n entries. */
typedef struct { double x, y, dx, dy, inflation, inflation_delta; } sa_vertex;
typedef struct { sa_vertex vertex[4]; sa_vec2 nominal; } sa_work;
typedef struct {
    double alpha; /* 0 = synchronous brake, 1 = nominal */
    double slack; /* minimum projected margin in meters, negative on fallback */
} sa_result;

size_t sa_workspace_bytes(size_t n);
/* 0 = valid command (including backup), -1 = invalid inputs. Arrays length n.
   states supplies fresh onboard velocity only. samples are stale observations.
   ages = nonnegative nominal sample age, seconds. Optional guard_ages only
   enlarges uncertainty. clock_errors bounds absolute age error in seconds. */
int sa_filter(size_t n, const sa_state *states, const sa_state *samples,
              const double *ages, const double *guard_ages, const double *clock_errors,
              const sa_vec2 *desired, const sa_obstacle *obstacles, size_t obstacle_count,
              const sa_config *config, sa_work *work, sa_vec2 *commands, sa_result *result);
/* Returns selected count, or -1 for invalid input. Indices break ties. */
int sa_schedule(size_t n, const double *criticality, const double *sensitivity,
                const double *probability, size_t budget, uint32_t *selected);
/* Fixed-size XCDR1 plain CDR encapsulation, relative alignment after header. */
int sa_encode(const sa_packet *packet, int little_endian, uint8_t *bytes, size_t capacity);
int sa_decode(const uint8_t *bytes, size_t length, sa_packet *packet);

#ifdef __cplusplus
}
#endif
#endif
