// Statistics of multimeter readings: parse the shown value to fixed point and
// keep min, max and the exact mean. No hardware, no UI.
#include "dmm_stats.h"

enum {
    // Readings arrive a few times per second, so this is decades of logging.
    // Past it the mean freezes instead of overflowing the remainder.
    DMM_RUNNING_MAX_COUNT = 1000000000,
};

void dmm_running_start(dmm_running_t *run, int32_t sample) {
    run->count = 1u;
    run->min = sample;
    run->max = sample;
    run->mean_floor = sample;
    run->remainder = 0;
}

void dmm_running_add(dmm_running_t *run, int32_t sample) {
    int32_t count;
    int32_t carry;

    if (sample < run->min) {
        run->min = sample;
    }
    if (sample > run->max) {
        run->max = sample;
    }
    if (run->count >= (uint32_t)DMM_RUNNING_MAX_COUNT) {
        return;
    }
    // sum + sample = mean_floor * (count + 1) + (remainder + sample - mean_floor)
    count = (int32_t)++run->count;
    run->remainder += sample - run->mean_floor;
    carry = run->remainder / count;
    run->mean_floor += carry;
    run->remainder -= carry * count;
    if (run->remainder < 0) {
        --run->mean_floor;
        run->remainder += count;
    }
}

int32_t dmm_running_mean(const dmm_running_t *run) {
    if (!run->count) {
        return 0;
    }
    return run->mean_floor + ((uint32_t)run->remainder * 2u >= run->count ? 1 : 0);
}

uint8_t parse_fixed_decimal(const char *text, uint8_t decimals, int32_t *out) {
    uint8_t negative = 0;
    uint8_t seen_dot = 0;
    uint8_t digits = 0;
    uint8_t frac_digits = 0;
    int32_t value = 0;

    if (*text == '-') {
        negative = 1;
        ++text;
    }

    while (*text) {
        if (*text >= '0' && *text <= '9') {
            ++digits;
            if (!seen_dot) {
                value = value * 10 + (int32_t)(*text - '0');
            } else if (frac_digits < decimals) {
                value = value * 10 + (int32_t)(*text - '0');
                ++frac_digits;
            }
        } else if (*text == '.' && !seen_dot) {
            seen_dot = 1;
        } else {
            return 0;
        }
        ++text;
    }

    if (!digits) {
        return 0;
    }
    while (frac_digits < decimals) {
        value *= 10;
        ++frac_digits;
    }

    *out = negative ? -value : value;
    return 1;
}
