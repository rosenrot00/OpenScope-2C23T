#pragma once

#include <stdint.h>

// Stable mode IDs shared by settings, the UI and USB. These are not UART opcodes.
enum {
    DMM_MODE_AUTO,
    DMM_MODE_DCV,
    DMM_MODE_ACV,
    DMM_MODE_RES,
    DMM_MODE_DIODE,
    DMM_MODE_CAP,
    DMM_MODE_LIVE,
    DMM_MODE_CONT,
    DMM_MODE_TEMP,
    DMM_MODE_AC_HI_CURR,
    DMM_MODE_DC_HI_CURR,
    DMM_MODE_AC_LO_CURR,
    DMM_MODE_DC_LO_CURR,
    DMM_MODE_TEMP_F, // UI only; the meter IC has one temperature command.
    DMM_MODE_COUNT,
};

// Fixed-point values are scaled in the reported unit, including its prefix.
enum { DMM_VALUE_SCALE = 10000 };

void dmm_init(void);
void dmm_pause(void);
void dmm_hw4_set_mode_gate(uint8_t active);
void dmm_reenter(uint8_t mode_index);
void dmm_set_mode(uint8_t mode_index);
typedef enum { DMM_FRAME_NONE, DMM_FRAME_REPEAT, DMM_FRAME_CHANGED } dmm_frame_result_t;
dmm_frame_result_t dmm_poll(void);
// Returns 1 when the reading on screen has just gone stale and must be redrawn.
uint8_t dmm_tick(uint32_t elapsed_ms);
uint8_t dmm_has_reading(void);
uint8_t dmm_value_is_numeric(void);
int32_t dmm_value_milli_units(void);
int32_t dmm_value_fixed_units(void);
const char *dmm_value_text(void);
const char *dmm_unit_text(void);
uint8_t dmm_unit_is_fahrenheit(void);
uint8_t dmm_reading_is_ac(void);
const char *dmm_status_text(void);
const char *dmm_mode_name(void);
uint8_t dmm_reading_is_real(void);
uint8_t dmm_live_wire_active(void);
uint8_t dmm_diode_continuity_active(void);
// A complete frame is waiting for dmm_poll().
uint8_t dmm_frame_pending(void);
void dmm_uart_irq_handler(void);
