#include "tracking.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

bool sample_queue_push(sample_queue_t *q, timed_sample_t s)
{
    bool full = q->count == SAMPLE_QUEUE_CAPACITY;
    q->entries[(q->head + q->count) % SAMPLE_QUEUE_CAPACITY] = s;
    if (full)
        q->head = (q->head + 1) % SAMPLE_QUEUE_CAPACITY;
    else
        q->count++;
    return !full;
}
bool sample_queue_pop(sample_queue_t *q, timed_sample_t *s)
{
    if (!q->count)
        return false;
    *s = q->entries[q->head];
    q->head = (q->head + 1) % SAMPLE_QUEUE_CAPACITY;
    q->count--;
    return true;
}

// Active C6 system timers are crystal referenced. Budget 250 ppm relative
// drift, including margin above the two crystals' nominal tolerances.
static double drift_allowance(int64_t dt)
{
    return 1.0 + fabs((double)dt) * 0.000250;
}

bool tracking_bound_exchange(offset_bounds_t *b, int64_t t1, int64_t t2, int64_t t3, int64_t t4)
{
    if (t1 <= 0 || t2 <= 0 || t3 < t2 || t4 < t1 || t4 - t1 < t3 - t2)
        return false;
    // The request was sent before t2, and the response arrived after t3.
    double low = t1 - t2, high = t4 - t3 + drift_allowance(t3 - t2);
    if (b->received && t2 > b->node && t4 - b->received < 3000000) {
        double drift = drift_allowance(t2 - b->node);
        double lo = fmax(low, b->low - drift), hi = fmin(high, b->high + drift);
        if (lo <= hi) {
            low = lo;
            high = hi;
        }
    }
    *b = (offset_bounds_t){t2, t4, low, high};
    return true;
}

bool tracking_bound_sample(offset_bounds_t *b, int64_t node, int64_t receipt, int limit,
                           int64_t *mapped, double *error)
{
    if (!b->received || receipt < b->received || receipt - b->received >= 3000000 ||
        llabs(node - b->node) > 3000000) return false;
    // Acquisition precedes delivery. This tightens only the upper bound;
    // a delayed packet can never advance its own acquisition timestamp.
    double drift = drift_allowance(node - b->node);
    double hi = fmin(b->high + drift, (double)(receipt - node));
    double lo = b->low - drift;
    if (hi < lo) return false;
    b->high = fmin(b->high, hi + drift);
    *error = (hi - lo) * 0.5;
    if (*error > limit) return false;
    *mapped = node + (int64_t)llround((hi + lo) * 0.5);
    return true;
}

bool tracking_sync(clock_model_t *m, int64_t t1, int64_t t2, int64_t t3, int64_t t4, int limit)
{
    if (t1<=0 || t2<0 || t3<t2 || t4<t1) return false;
    int64_t rtt=(t4-t1)-(t3-t2);
    if (rtt<0 || rtt>2*limit) return false;
    unsigned i = m->next;
    m->node[i] = t2 + (t3 - t2) * 0.5;
    m->main[i] = t1 + (t4 - t1) * 0.5;
    m->next = (i + 1) % 8;
    if (m->count < 8)
        m->count++;
    double x = 0, y = 0, xx = 0, xy = 0;
    for (unsigned j = 0; j < m->count; j++) {
        x += m->node[j];
        y += m->main[j];
    }
    x /= m->count;
    y /= m->count;
    for (unsigned j = 0; j < m->count; j++) {
        double dx = m->node[j] - x;
        xx += dx * dx;
        xy += dx * (m->main[j] - y);
    }
    m->slope = xx > 0 ? xy / xx : 1;
    m->offset = y - x * m->slope;
    double residual = 0;
    for (unsigned j = 0; j < m->count; j++)
        residual = fmax(residual, fabs(m->main[j] - (m->node[j] * m->slope + m->offset)));
    m->uncertainty = residual + rtt * 0.5;
    m->updated = t4;
    return m->count >= 2 && fabs(m->slope - 1) < 0.002 && m->uncertainty <= limit;
}

bool tracking_normalize(imu_sample_raw_t *s)
{
    double n = sqrt((double)s->quat_x * s->quat_x + (double)s->quat_y * s->quat_y +
                    (double)s->quat_z * s->quat_z + (double)s->quat_w * s->quat_w);
    if (!isfinite(n) || n < 8192 || n > 24576)
        return false;
    double k = 16384 / n;
    s->quat_x = lround(s->quat_x * k);
    s->quat_y = lround(s->quat_y * k);
    s->quat_z = lround(s->quat_z * k);
    s->quat_w = lround(s->quat_w * k);
    return true;
}

bool tracking_store(sample_history_t *h, const timed_sample_t *s)
{
    if (h->count) {
        const timed_sample_t *prev = &h->samples[(h->next + 7) % 8];
        uint16_t step = s->raw.seq_num - prev->raw.seq_num;
        if (!step) {
            h->duplicates++;
            return false;
        }
        if (step >= 32768 || s->us <= prev->us) {
            h->reordered++;
            return false;
        }
        h->gaps += step - 1;
    }
    h->samples[h->next] = *s;
    h->next = (h->next + 1) % 8;
    if (h->count < 8)
        h->count++;
    return true;
}

bool tracking_pair(const sample_history_t *h, int64_t t, int limit, int period, timed_sample_t *result)
{
    const timed_sample_t *lo = NULL, *hi = NULL, *best = NULL;
    for (unsigned i = 0; i < h->count; i++) {
        const timed_sample_t *s = &h->samples[i];
        if (!best || llabs(s->us - t) < llabs(best->us - t))
            best = s;
        if (s->us <= t && (!lo || s->us > lo->us))
            lo = s;
        if (s->us >= t && (!hi || s->us < hi->us))
            hi = s;
    }
    if (best && llabs(best->us - t) <= limit) {
        *result = *best;
        return true;
    }
    if (!lo || !hi || (uint16_t)(hi->raw.seq_num - lo->raw.seq_num) != 1 ||
        hi->us - lo->us > period + 2 * limit)
        return false;
    double a[] = {lo->raw.quat_x, lo->raw.quat_y, lo->raw.quat_z, lo->raw.quat_w};
    double b[] = {hi->raw.quat_x, hi->raw.quat_y, hi->raw.quat_z, hi->raw.quat_w};
    double dot = 0;
    for (int i = 0; i < 4; i++)
        dot += a[i] * b[i] / 268435456.;
    double f = (double)(t - lo->us) / (hi->us - lo->us), u = 1 - f, v = f;
    if (fabs(dot) < 0.9995) {
        double theta = acos(fabs(dot));
        u = sin((1 - f) * theta) / sin(theta);
        v = sin(f * theta) / sin(theta);
    }
    if (dot < 0)
        v = -v;
    result->us = t;
    imu_sample_raw_t *out = &result->raw;
    *out = lo->raw;
    out->quat_x = lround(u * a[0] + v * b[0]);
    out->quat_y = lround(u * a[1] + v * b[1]);
    out->quat_z = lround(u * a[2] + v * b[2]);
    out->quat_w = lround(u * a[3] + v * b[3]);
    return tracking_normalize(out);
}

int tracking_csv(char *dst, size_t size, imu_sample_raw_t a, const imu_sample_raw_t *forearm)
{
    imu_sample_raw_t b = forearm ? *forearm : (imu_sample_raw_t){0};
    if (!tracking_normalize(&a) || (forearm && !tracking_normalize(&b)))
        return -1;
    int n = snprintf(dst, size, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f", a.quat_x / 16384.,
                     a.quat_y / 16384., a.quat_z / 16384., a.quat_w / 16384., b.quat_x / 16384.,
                     b.quat_y / 16384., b.quat_z / 16384., b.quat_w / 16384.);
    return n >= 0 && (size_t)n < size ? n : -1;
}
