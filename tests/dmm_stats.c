#include "../src/dmm_stats.h"

#include <assert.h>
#include <stdio.h>

static void add_many(dmm_running_t *run, int32_t sample, unsigned count) {
    for (unsigned i = 0; i < count; ++i) {
        dmm_running_add(run, sample);
    }
}

// The previous incremental mean (avg += delta / count) stopped moving once
// |delta| < count: 100 x 1.0000 then 300 x 1.0500 showed 1.0254, not 1.0375.
static void test_mean_keeps_following(void) {
    dmm_running_t run;

    dmm_running_start(&run, 10000);
    add_many(&run, 10000, 99u);
    add_many(&run, 10500, 300u);
    assert(run.count == 400u);
    assert(dmm_running_mean(&run) == 10375);
    assert(run.min == 10000 && run.max == 10500);
}

static void test_mean_is_exact_and_rounds_half_up(void) {
    dmm_running_t run;
    int64_t sum = 0;
    uint32_t state = 12345u;

    dmm_running_start(&run, -7);
    sum = -7;
    for (unsigned i = 1; i < 5000u; ++i) {
        int32_t sample;
        state = state * 1103515245u + 12345u;
        sample = (int32_t)(state >> 8) % 200001 - 100000; // +-100.000 with 3 decimals
        dmm_running_add(&run, sample);
        sum += sample;
        assert((int64_t)run.mean_floor * run.count + run.remainder == sum);
        assert(run.remainder >= 0 && (uint32_t)run.remainder < run.count);
    }

    dmm_running_start(&run, -5);
    dmm_running_add(&run, -6);
    assert(dmm_running_mean(&run) == -5); // -5.5 rounds half up
    dmm_running_start(&run, 5);
    dmm_running_add(&run, 6);
    assert(dmm_running_mean(&run) == 6); // 5.5 rounds half up
}

static void test_parse_fixed_decimal(void) {
    int32_t value = 0;

    assert(parse_fixed_decimal("12.3", 3u, &value) && value == 12300);
    assert(parse_fixed_decimal("-0.0451", 3u, &value) && value == -45);
    assert(parse_fixed_decimal("7", 4u, &value) && value == 70000);
    assert(!parse_fixed_decimal("OL", 3u, &value));
    assert(!parse_fixed_decimal("1.2.3", 3u, &value));
    assert(!parse_fixed_decimal("-", 3u, &value));
}

int main(void) {
    test_mean_keeps_following();
    test_mean_is_exact_and_rounds_half_up();
    test_parse_fixed_decimal();
    puts("DMM statistics: exact running mean, min/max and fixed-point parsing passed");
    return 0;
}
