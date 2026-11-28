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

static inline uint8_t scope_dense_capture(uint32_t unit_ns) {
    return !HW_TARGET_HW40 && (unit_ns == 200000u || unit_ns == 500000u ||
                               unit_ns == 1000000u || unit_ns == 2000000u);
}

// At 5-20 ms/div the legacy FPGA used to fill ~8.5 screens per capture.
// Fill ~2 instead: a whole display window plus room to search for an edge.
// Do not change the fastest spans, which determine legacy channel alignment.
static inline uint32_t scope_hw_span_for_unit_ns(uint32_t unit_ns) {
    // Bridge 1 and 5 ms/div on legacy: 461/2^20 of the ADC clock (~22 kS/s at 50 MS/s).
    if (!HW_TARGET_HW40 && unit_ns == 200000u) return 461u;
    uint32_t span = (scope_dense_capture(unit_ns) ? 209715200u : 52428800u) / unit_ns;

    return span > SCOPE_HW_SPAN_MAX ? SCOPE_HW_SPAN_MAX : (span ? span : 1u);
}

static inline uint32_t scope_hw_sample_period_ns(uint32_t unit_ns) {
    uint32_t span = scope_hw_span_for_unit_ns(unit_ns);

    return (FPGA_ADC_TICK_NS * SCOPE_HW_SPAN_MAX + span / 2u) / span;
}

void scope_hw_configure(uint8_t timebase, uint8_t vdiv);
void scope_hw_configure_channels(uint8_t timebase,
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
// Lower bound in us/div, limited to the three stock post-arm timebases.
// 500 is the measured HW4 fix; 100 extends the experiment, 0 is the T4 control.
#ifndef HW4_LCD_QUIET_MIN_US
#define HW4_LCD_QUIET_MIN_US 500u
#endif
#if HW4_LCD_QUIET_MIN_US != 0 && HW4_LCD_QUIET_MIN_US != 100 && HW4_LCD_QUIET_MIN_US != 500
#error "Unsupported HW4 LCD timing profile"
#endif
static inline uint8_t scope_hw4_lcd_between_captures(uint32_t unit_ns) {
#if HW4_LCD_QUIET_MIN_US == 0
    (void)unit_ns;
    return 0;
#else
    return unit_ns >= HW4_LCD_QUIET_MIN_US * 100u && scope_hw4_post_arm_ms(unit_ns) != 0;
#endif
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
uint8_t scope_hw_capture_point(uint8_t sample[2], uint8_t timebase);
void scope_hw_slow_start(uint8_t timebase);
void scope_hw_slow_stop(void);
#if !HW_TARGET_HW40
uint8_t scope_hw_roll_active(void);
uint8_t scope_hw_roll_lcd_window(void);
#endif
// Pass the last observed sequence in *seq. Returns 1 on copy and updates
// *seq and *count; force requests a copy even at the same sequence.
uint8_t scope_hw_slow_snapshot(uint8_t *ch1,
                               uint8_t *ch2,
                               uint16_t max_points,
                               uint8_t force,
                               uint16_t *count,
                               uint16_t *seq);
void scope_hw_slow_irq_handler(void);
uint8_t scope_hw_ready(void);
uint8_t scope_hw_enabled(void);
#if LEGACY_RING_TRIGGER
uint8_t scope_hw_ring_select(uint8_t ch, uint8_t level, uint8_t falling, uint8_t force);
uint8_t scope_hw_ring_hold_unfinished(void);
#endif
uint16_t scope_hw_frame_count(void);
uint16_t scope_hw_wait_count(void);
uint16_t scope_hw_error_count(void);
uint8_t scope_hw_last_status(void);
