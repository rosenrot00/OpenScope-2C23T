#pragma once
#include <stdint.h>

typedef struct {
    uint32_t cycle_anchor, ms, cycles_per_ms;
} elapsed_clock_t;

// Sample at least once per CYCCNT wrap. Advance only by whole milliseconds
// so that repeated polls do not lose fractional time.
static inline uint32_t elapsed_clock_ms(elapsed_clock_t *c, uint32_t cycles) {
    uint32_t step = (cycles - c->cycle_anchor) / c->cycles_per_ms;
    c->cycle_anchor += step * c->cycles_per_ms;
    c->ms += step;
    return c->ms;
}
