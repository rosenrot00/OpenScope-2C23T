#include <assert.h>
#include <stdio.h>
#include "../src/key_timing.h"
#include "../src/elapsed_clock.h"

#define F2_IRQ_GUARD_H
static unsigned locks, masked;
static uint32_t irq_save(void) {
    unsigned previous = masked;
    masked = 1;
    ++locks;
    return previous;
}
static void irq_restore(uint32_t previous) { masked = previous; }
#if HW_TARGET_HW40
#include "../src/hw.h"
static uint32_t test_cfg, test_misc1, test_misc3;
#undef RCC_CFGR
#undef RCC_CFGR2
#undef RCC_MISC3
#define RCC_CFGR test_cfg
#define RCC_CFGR2 test_misc1
#define RCC_MISC3 test_misc3
static uint32_t test_cycles, wake_step;
static unsigned wake_count;
uint32_t board_wall_cycles(void) { return test_cycles; }
void board_idle_wait(void) {
    assert(!masked && ++wake_count < 64u);
    test_cycles += wake_step;
}
#endif
#include "../src/scope.c"

static void test_snapshot(void) {
    uint8_t a[300], b[300];
    uint16_t count = 0, seq = UINT16_MAX;
    scope_slow_seq = seq;
    scope_slow_count = 300;
    scope_slow_write_index = 299;
    scope_slow_samples[598] = 12;
    scope_slow_samples[599] = 34;
    scope_slow_samples[0] = 56;
    assert(!scope_hw_slow_snapshot(a, b, 300, 0, &count, &seq));
    assert(!locks && !count);
    masked = 1;
    assert(scope_hw_slow_snapshot(a, b, 300, 1, &count, &seq));
    assert(locks == 1 && masked && count == 300 && a[0] == 12 && b[0] == 34 && a[1] == 56);
    masked = scope_slow_seq = 0;
    assert(scope_hw_slow_snapshot(a, b, 300, 0, &count, &seq));
    assert(seq == 0 && locks == 2 && !masked);
    assert(!scope_hw_slow_snapshot(a, b, 300, 0, &count, &seq) && locks == 2);
}

int main(void) {
    test_snapshot();
#if HW_TARGET_HW40
    // Early IRQs must not end the quiet window. TMR2's wall counter can wrap.
    const uint8_t waits[] = {5, 10, 25};
    wake_step = 4001u;
    for (unsigned i = 0; i < sizeof(waits); ++i) {
        uint32_t target = 8000u * waits[i];
        test_cycles = UINT32_MAX - 32u;
        wake_count = 0;
        uint32_t elapsed = scope_hw4_wait_ms(waits[i]);
        assert(elapsed >= target && elapsed < target + wake_step && wake_count > waits[i]);
    }
    // Stock 2.1.0, configure_timebase_sampling (0x080092B8).
    for (unsigned tb = 0; tb < SCOPE_TIMEBASE_COUNT; ++tb) {
        uint32_t unit = scope_timebase_unit_ns[tb];
        uint32_t expected = unit >= 10000000u ? 0x80000u : 52428800u / unit;
        if (expected > 0x100000u) expected = 0x100000u;
        assert(scope_span_for_timebase(tb) == expected);
    }
    assert(scope_span_for_timebase(18) == 10u);       // 50 ms/div: block
    assert(scope_span_for_timebase(19) == 0x80000u);  // 100 ms/div: timer
    assert(scope_span_for_timebase(20) == 0x80000u && scope_roll_sample_ms(20) == 8u);
#endif
    assert(scope_roll_sample_ms(18) == 2 && scope_roll_sample_ms(19) == 4);
    assert(scope_roll_sample_ms(21) == 20 && scope_roll_sample_ms(25) == 400);
    for (uint32_t rate = 192000; rate <= 240000; rate += 48000) {
        uint32_t start = UINT32_MAX - 74;
        elapsed_clock_t clock = {start, UINT32_MAX - 1, rate};
        assert(elapsed_clock_ms(&clock, start + rate - 1) == UINT32_MAX - 1);
        assert(elapsed_clock_ms(&clock, start + rate + 77) == UINT32_MAX);
        assert(elapsed_clock_ms(&clock, start + 31*rate) == 29);
    }
    uint8_t sent = 0;
    uint16_t hold = 0, repeat = 0;
    assert(!input_short_long_event(KEY_MOVE, 0, KEY_MOVE, KEY_MOVE_LONG, &hold, &sent, 700));
    assert(!input_short_long_event(KEY_MOVE, KEY_MOVE, KEY_MOVE, KEY_MOVE_LONG, &hold, &sent, 699));
    assert(input_short_long_event(KEY_MOVE, KEY_MOVE, KEY_MOVE, KEY_MOVE_LONG, &hold, &sent, 1) == KEY_MOVE_LONG);
    assert(!input_short_long_event(0, KEY_MOVE, KEY_MOVE, KEY_MOVE_LONG, &hold, &sent, 30));
    assert(!input_repeat_event(KEY_UP, KEY_UP, KEY_UP, &hold, &repeat, 359));
    assert(input_repeat_event(KEY_UP, KEY_UP, KEY_UP, &hold, &repeat, 150) == (KEY_UP | KEY_REPEAT));
    assert(!input_repeat_event(KEY_UP, KEY_UP, KEY_UP, &hold, &repeat, 0));
    puts("Roll snapshots, timebase intervals, real elapsed time and held keys passed");
}
