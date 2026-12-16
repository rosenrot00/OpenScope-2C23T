#pragma once
#ifndef LEGACY_RING_TRIGGER
#define LEGACY_RING_TRIGGER 0
#endif
#if LEGACY_RING_TRIGGER && HW_TARGET_HW40
#error Legacy trigger transport cannot drive the HW4 FPGA
#endif

#include <stdint.h>
#include "fpga_clock.h"
#include "scope_timebase.h"

enum {
    SCOPE_HW_SPAN_MAX = 0x100000,
};

typedef struct {
    uint8_t timebase;
#if LEGACY_RING_TRIGGER
    uint8_t mono;
#endif
    uint16_t points; // Target across 12 divisions. Zero keeps the fixed timing (e.g. calibration).
} scope_sampling_t;

static inline uint8_t scope_dense_capture(uint32_t unit_ns) {
    return !HW_TARGET_HW40 && (unit_ns == 200000u || unit_ns == 500000u ||
                               unit_ns == 1000000u || unit_ns == 2000000u);
}

// Fixed timing for HW4, calibration and the non-ring reference path.
static inline uint32_t scope_hw_span_for_unit_ns(uint32_t unit_ns) {
    // Bridge 1 and 5 ms/div on legacy: 461/2^20 of the ADC clock (~22 kS/s at 50 MS/s).
    if (!HW_TARGET_HW40 && unit_ns == 200000u) return 461u;
    uint32_t span = (scope_dense_capture(unit_ns) ? 209715200u : 52428800u) / unit_ns;

    return span > SCOPE_HW_SPAN_MAX ? SCOPE_HW_SPAN_MAX : (span ? span : 1u);
}

static inline uint32_t scope_sampling_span(scope_sampling_t plan) {
    uint8_t tb = plan.timebase < SCOPE_TIMEBASE_COUNT ? plan.timebase : SCOPE_TIMEBASE_DEFAULT;
    if (tb >= SCOPE_SLOW_ROLL_TIMEBASE_START) return 0x80000u;
    uint32_t unit_ns = scope_timebase_unit_ns[tb];
#if LEGACY_RING_TRIGGER
    if (plan.points) {
        // The registered ADC selector follows the same phase as the write
        // address, including intervals that alternate between 1 and 2 clocks.
        uint32_t clocks = unit_ns * 10u * SCOPE_X_DIVS / FPGA_ADC_TICK_NS;
        // A single ADC produces one new value per two byte-clock cycles.
        uint32_t limit = plan.mono ? SCOPE_HW_SPAN_MAX / 2u : SCOPE_HW_SPAN_MAX;
        if (clocks <= plan.points) return limit;
        return ((uint32_t)plan.points * limit + clocks / 2u) / clocks;
    }
#endif
    return scope_hw_span_for_unit_ns(unit_ns);
}

static inline uint32_t scope_effective_span(scope_sampling_t plan) {
    uint32_t span = scope_sampling_span(plan);
#if LEGACY_RING_TRIGGER
    if (plan.mono) span *= 2u;
#endif
    return span;
}

static inline uint32_t scope_hw_sample_period_ns(scope_sampling_t plan) {
    uint32_t span = scope_effective_span(plan);
    return (FPGA_ADC_TICK_NS * SCOPE_HW_SPAN_MAX + span / 2u) / span;
}

void scope_hw_configure(uint8_t timebase, uint8_t vdiv);
void scope_hw_configure_channels(scope_sampling_t plan,
                                 uint8_t ch1_vdiv,
                                 uint8_t ch2_vdiv,
                                 uint8_t ch1_dc,
                                 uint8_t ch2_dc,
                                 uint16_t ch1_dac,
                                 uint16_t ch2_dac,
                                 uint8_t timer_roll);
void scope_hw_set_offsets(uint16_t ch1_dac, uint16_t ch2_dac);
void scope_hw_arm(void);
#if HW_TARGET_HW40
// Stock 2.1.0, 0x0800943A: allow the next capture to settle before processing the previous one.
// The FPGA timebase entry is one tenth of the division time, in ns.
static inline uint8_t scope_hw4_post_arm_ms(uint32_t unit_ns) {
    switch (unit_ns) {
    case 10000u: return 5;   // 100 us/div
    case 20000u: return 10;  // 200 us/div
    case 50000u: return 25;  // 500 us/div
    default: return 0;
    }
}
// Keep LCD writes outside the HW4 capture window at 500 us/div.
static inline uint8_t scope_hw4_lcd_between_captures(uint32_t unit_ns) {
    return unit_ns == 50000u;
}
uint32_t scope_hw4_wait_ms(uint8_t ms);
#endif
static inline uint8_t scope_lcd_between_captures(uint32_t unit_ns) {
#if HW_TARGET_HW40
    return scope_hw4_lcd_between_captures(unit_ns);
#else
    return unit_ns == 10000u || unit_ns == 20000u || unit_ns == 50000u;
#endif
}
// A successful full-buffer read leaves the next arm to the acquisition owner.
uint8_t scope_hw_read_capture(uint8_t *dst, uint16_t len, uint8_t timebase);
#if LEGACY_RING_TRIGGER
uint8_t scope_hw_prefetch(uint8_t *dst);
#endif
uint8_t scope_hw_capture_point(uint8_t sample[2], uint8_t timebase);
void scope_hw_slow_start(uint8_t timebase);
void scope_hw_slow_stop(void);
#if !HW_TARGET_HW40
uint8_t scope_hw_roll_active(void);
uint8_t scope_hw_roll_lcd_window(void);
#endif
// One pair per timer tick. Nibbles contain range index + 1; FF is a
// missing tick, not zero volts. Drain in the foreground, outside the ISR.
enum { SCOPE_ROLL_GAP = 0xff };
typedef struct { uint8_t raw[2], ranges; } scope_roll_point_t;
uint8_t scope_hw_slow_take(scope_roll_point_t *point);
void scope_hw_slow_irq_handler(void);
uint8_t scope_hw_ready(void);
uint8_t scope_hw_enabled(void);
#if LEGACY_RING_TRIGGER
uint8_t scope_hw_ring_select(uint8_t ch, uint8_t level, uint8_t falling, uint8_t force, uint8_t peak, uint8_t mono);
uint8_t scope_hw_ring_hold_unfinished(void);
#endif
uint16_t scope_hw_frame_count(void);
uint16_t scope_hw_wait_count(void);
uint16_t scope_hw_error_count(void);
uint8_t scope_hw_last_status(void);
