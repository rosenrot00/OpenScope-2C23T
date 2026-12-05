#pragma once

#include <stdint.h>

enum {
    KEY_MOVE  = 1u << 0,
    KEY_F2    = 1u << 1,
    KEY_F3    = 1u << 2,
    KEY_F4    = 1u << 3,
    KEY_AUTO  = 1u << 4,
    KEY_MENU  = 1u << 5,
    KEY_LEFT  = 1u << 6,
    KEY_RIGHT = 1u << 7,
    KEY_UP    = 1u << 8,
    KEY_DOWN  = 1u << 9,
    KEY_OK    = 1u << 10,
    KEY_CH1   = 1u << 11,
    KEY_CH2   = 1u << 12,
    KEY_SAVE  = 1u << 13,
    KEY_MOVE_LONG = 1u << 14,
    KEY_F2_LONG = 1u << 15,
    KEY_F3_LONG = 1u << 16,
    KEY_POWER = 1u << 17,
    KEY_REPEAT = 1u << 18,
    KEY_AUTO_LONG = 1u << 19,
    KEY_SAVE_LONG = 1u << 20,
    KEY_F4_LONG = 1u << 21,
    KEY_CH1_LONG = 1u << 22,
};

#define LCD_RESET_PIN (1u << 6) // PD6, active low

void delay_ms(uint32_t ms);
void gpio_config_mask(uint32_t base, uint16_t mask, uint8_t cfg);
void load_counter_init(void);
uint32_t load_counter_read(void);
uint32_t load_counter_elapsed(uint32_t start, uint32_t end);
// DWT for short active intervals; TMR2 for elapsed time across shallow sleep.
uint32_t board_cycle_counter_read(void);
uint32_t board_wall_cycles(void);
void board_idle_wait(void);
// Main context only; includes time spent rendering and servicing USB.
uint32_t board_millis(void);

void board_init(void);
void power_key_exti_init(void);
void power_key_irq_handler(void);
uint8_t board_power_off_requested(void);
void board_power_off(void);
void board_reboot(void);
void board_backlight_set(uint8_t on);
void board_backlight_set_level(uint8_t percent);
void board_buzzer_init(void);
void board_buzzer_set(uint8_t on);
void board_buzzer_set_full(uint8_t on);
void board_buzzer_set_percent(uint8_t on, uint8_t percent);
void board_buzzer_set_volume(uint8_t percent);
uint8_t board_dmm_beep_active(void);
uint8_t board_dmm_beep_edge_seen(void);
void board_dmm_beep_irq_arm(uint8_t enabled);
void board_dmm_beep_irq_force_full(uint8_t enabled);
#if HW_TARGET_HW40
// HW4.0 continuity beep from the meter IC's buzzer line on PC9.
// Tone held by the edge path: on at an edge, off DMM_BEEP_TIMEOUT_US after the last one.
uint8_t board_dmm_beep_tone_active(void);
// PC9 has delivered a real burst since boot, so it is wired on this board.
uint8_t board_dmm_beep_line_confirmed(void);
// Diagnostics: falling edges since boot, bursts while armed, and when the
// latest burst started on the TMR2 microsecond clock (board_wall_us).
uint32_t board_dmm_beep_edge_count(void);
uint32_t board_dmm_beep_burst_count(void);
uint32_t board_dmm_beep_burst_start_us(void);
uint32_t board_wall_us(void);
void TMR6_IRQHandler(void);
#endif
void battery_init(void);
void battery_update(void);
void battery_update_charging_status(void);
uint16_t battery_millivolts(void);
// Battery voltage measured against the internal 1.2 V reference, and VDDA.
uint16_t battery_reference_millivolts(void);
uint16_t battery_vdda_millivolts(void);
uint8_t battery_percent(void);
uint8_t battery_is_charging(void);

void input_init(void);
uint32_t input_read_keys(void);
uint32_t input_take_event(void);
uint8_t input_event_pending(void);
