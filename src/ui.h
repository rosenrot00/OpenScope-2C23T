#pragma once

#include <stdint.h>

// UI mode indices, also used by the USB CDC controls.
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

void ui_init(void);
void ui_handle_keys(uint32_t events);
void ui_tick(uint32_t elapsed_ms);
void ui_scope_frequency_text(char out[12], uint8_t idx);
void ui_set_load_sample(uint32_t active_ticks, uint32_t idle_ticks);
void ui_dmm_measurement_updated(void);
void ui_note_runtime_settings(void);
uint8_t ui_consume_beep_preview(void);
uint8_t ui_auto_sleep_due(void);
uint8_t ui_diode_beep_enabled(void);
uint8_t ui_live_beep_enabled(void);
void ui_set_live_wire_detected(uint8_t detected);
void ui_set_dmm_mode(uint8_t mode);
void ui_dmm_send_usb_telemetry(void);
void ui_set_main_mode(uint8_t mode);
void ui_scope_set_running(uint8_t run);
void ui_scope_trigger_auto(void);
void ui_scope_step_timebase(int8_t dir);
void ui_scope_step_vdiv(uint8_t ch, int8_t dir);
void ui_request_screenshot(void);
void ui_inject_keys(uint32_t events);
void ui_gen_set_output(uint8_t run);
void ui_gen_set_frequency(uint32_t hz);
void ui_gen_set_wave(uint8_t wave);
void ui_gen_set_amplitude(uint8_t tenths_v);
void ui_gen_set_duty(uint8_t duty_percent);
uint8_t ui_gen_is_running(void);
uint32_t ui_gen_frequency(void);
uint8_t ui_gen_wave(void);
uint8_t ui_gen_amplitude(void);
uint8_t ui_gen_duty(void);
const char *ui_firmware_version(void);
