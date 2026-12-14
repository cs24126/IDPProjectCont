#pragma once
#include "imu_protocol.h"
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    int64_t us;
    imu_sample_raw_t raw;
} timed_sample_t;
typedef struct {
    double node[8], main[8], slope, offset, uncertainty;
    unsigned count, next;
    int64_t updated;
} clock_model_t;
typedef struct {
    timed_sample_t samples[8];
    unsigned count, next;
    uint32_t duplicates, reordered, gaps;
} sample_history_t;
#define SAMPLE_QUEUE_CAPACITY 64
typedef struct {
    timed_sample_t entries[SAMPLE_QUEUE_CAPACITY];
    unsigned head, count;
} sample_queue_t;
bool sample_queue_push(sample_queue_t *, timed_sample_t);
bool sample_queue_pop(sample_queue_t *, timed_sample_t *);
// Bounds on Main time minus Sensor time, anchored at a full FE66 timestamp.
typedef struct {
    int64_t node, received;
    double low, high;
} offset_bounds_t;
bool tracking_bound_exchange(offset_bounds_t *, int64_t, int64_t, int64_t, int64_t);
bool tracking_bound_sample(offset_bounds_t *, int64_t node, int64_t receipt, int limit,
                           int64_t *mapped, double *error);
bool tracking_sync(clock_model_t *, int64_t, int64_t, int64_t, int64_t, int);
bool tracking_store(sample_history_t *, const timed_sample_t *);
bool tracking_pair(const sample_history_t *, int64_t, int, int, timed_sample_t *);
bool tracking_normalize(imu_sample_raw_t *);
int tracking_csv(char *, size_t, imu_sample_raw_t, const imu_sample_raw_t *);

static inline bool tracking_sample_fresh(int64_t now, int64_t us, int period_us)
{
    return us > 0 && now >= us && now - us < 2 * period_us + 10000;
}

// Reconstruct a 32-bit packet timestamp in the epoch of a recent FE66 exchange.
static inline int64_t tracking_extend_us(uint32_t low, int64_t anchor)
{
    return anchor + (int32_t)(low - (uint32_t)anchor);
}
static inline bool tracking_fits_att(uint16_t mtu, size_t length)
{
    return mtu >= 3 && length <= (size_t)(mtu - 3);
}
