#pragma once

#include <stdint.h>
#include "fpga.h"

// Offsets are in ADC codes relative to zero. A ROLL window can contain
// fractional codes when earlier samples came from a different range.
#define SCOPE_NO_SAMPLE 1.0e20f
typedef struct {
    const uint8_t *raw;  // points to the first byte of the requested channel
    const float *roll;   // linear, in the current range
    uint16_t start, count;
#if LEGACY_RING_TRIGGER
    uint8_t mono;
#endif
} scope_signal_t;

static inline uint8_t scope_signal_raw(scope_signal_t s, uint16_t i) {
    unsigned pos = s.start + i;
#if LEGACY_RING_TRIGGER
    if (s.mono) return s.raw[pos & (FPGA_SCOPE_BUFFER_BYTES - 1u)];
#endif
    return s.raw[2u * (pos & (FPGA_SAMPLE_COUNT - 1u))];
}

static inline float scope_signal_at(scope_signal_t s, uint16_t i) {
    if (s.roll) return s.roll[s.start + i];
    return (int)scope_signal_raw(s, i) - 128;
}

typedef struct {
    float min, max, mean, mean_square;
    uint16_t count;
    uint8_t low_clip, high_clip;
} scope_levels_t;

typedef struct {
    float period, high, low, duty, rise, fall; // sample intervals, duty in %
} scope_edges_t;

// The 50% timestamp and the 37.5/62.5% qualification are separate:
// hysteresis must suppress chatter without shifting the measured pulse width.
// Rise/fall measurements need an actual sample between the 10/90% thresholds.
static scope_edges_t scope_edges(scope_signal_t s, const scope_levels_t *levels, uint8_t transitions) {
    scope_edges_t e = {0};
    float span = levels->max - levels->min;
    if (levels->count < 2 || span < 8.0f) return e;
    float mid = levels->min + span * 0.5f;
    float lo = mid - span * 0.125f, hi = mid + span * 0.125f;
    float v10 = levels->min + span * 0.1f, v90 = levels->max - span * 0.1f;
    float prev = SCOPE_NO_SAMPLE, cross = -1, rise = -1, fall = -1, t10 = -1, t90 = -1;
    unsigned n = 0, nh = 0, nl = 0, nr = 0, nf = 0;
    // Use whichever edge is first in each contiguous run. A short gate
    // may contain fall-rise-fall but no second rising edge (or vice versa).
    int side = 0, initial = 0;
    for (uint16_t i = 0; i < s.count; ++i) {
        float v = scope_signal_at(s, i);
        if (v == SCOPE_NO_SAMPLE) {
            side = 0;
            cross = rise = fall = t10 = t90 = -1;
            prev = v;
            continue;
        }
        if (prev != SCOPE_NO_SAMPLE) {
            if ((side < 0 && prev <= mid && v > mid) || (side > 0 && prev >= mid && v < mid))
                cross = (i - 1u) + (mid - prev) / (v - prev);
            if (transitions) {
                if (prev <= v10 && v > v10) t10 = (i - 1u) + (v10 - prev) / (v - prev);
                if (prev >= v90 && v < v90) t90 = (i - 1u) + (v90 - prev) / (v - prev);
                if (v >= v90) {
                    if (t10 >= 0 && t10 < i - 1u && prev < v90) {
                        e.rise += (i - 1u) + (v90 - prev) / (v - prev) - t10;
                        ++nr;
                    }
                    t10 = t90 = -1;
                } else if (v <= v10) {
                    if (t90 >= 0 && t90 < i - 1u && prev > v10) {
                        e.fall += (i - 1u) + (v10 - prev) / (v - prev) - t90;
                        ++nf;
                    }
                    t10 = t90 = -1;
                }
            }
        }
        if (v >= hi && side <= 0) {
            if (!side) initial = 1;
            if (side < 0 && cross >= 0) {
                if (initial < 0 && rise >= 0 && fall > rise) {
                    e.period += cross - rise;
                    e.duty += fall - rise;
                    ++n;
                }
                if (fall >= 0) { e.low += cross - fall; ++nl; }
                rise = cross;
            }
            side = 1;
            cross = -1;
        } else if (v <= lo && side >= 0) {
            if (!side) initial = -1;
            if (side > 0 && cross >= 0) {
                if (initial > 0 && fall >= 0 && rise > fall) {
                    e.period += cross - fall;
                    e.duty += cross - rise;
                    ++n;
                }
                if (rise >= 0) { e.high += cross - rise; ++nh; }
                fall = cross;
            }
            side = -1;
            cross = -1;
        }
        prev = v;
    }
    if (n) {
        e.duty = 100.0f * e.duty / e.period;
        e.period /= n;
    }
    if (nh) e.high /= nh;
    if (nl) e.low /= nl;
    if (nr) e.rise /= nr;
    if (nf) e.fall /= nf;
    return e;
}
