#pragma once

#include <stdint.h>
#ifndef LEGACY_RING_TRIGGER
#define LEGACY_RING_TRIGGER 0
#endif

enum {
    FPGA_SAMPLE_COUNT = 2048,
    FPGA_SCOPE_BUFFER_BYTES = FPGA_SAMPLE_COUNT * 2,
};

void fpga_init_once(void);
uint8_t fpga_ready(void);
void fpga_write_timing(uint32_t tuning_word, uint32_t span);
void fpga_write_generator_timing(uint32_t tuning_word);
void fpga_write_scope_timing(uint32_t span);
void fpga_write_signal_buffer(const uint8_t *data, uint16_t len);
void fpga_capture_latch(void);
#if LEGACY_RING_TRIGGER
uint8_t fpga_ring_select(uint8_t ch, uint8_t level, uint8_t falling, uint8_t force);
uint8_t fpga_ring_hold_unfinished(void);
#if SCOPE_RATE_PROBE
uint8_t fpga_ring_bench_read(uint8_t *dst, uint8_t ring);
#endif
#endif
#if !HW_TARGET_HW40
void fpga_legacy_roll_arm(void);
#endif
uint8_t fpga_capture_ready(void);
void fpga_capture_ready_irq_handler(void);
uint8_t fpga_capture_read(uint8_t *dst, uint16_t len);
uint8_t fpga_capture_read_slow_point(uint8_t sample[2]);
