#include "board.h"
#include "app_config.h"
#include "dmm.h"
#include "display.h"
#include "fw_update.h"
#include "irq_guard.h"
#include "settings.h"
#include "siggen.h"
#include "ui.h"
#include "usb_msc.h"

#include <stdint.h>

static uint16_t diode_beep_hold_ms;
static uint16_t live_beep_hold_ms;
static uint16_t live_beep_phase_ms;
static uint16_t ui_beep_ms;
static uint8_t diode_beep_ready;
static uint8_t diode_beep_was_enabled;

enum {
    DIODE_BEEP_HOLD_MS = 30,
    KEY_BEEP_MS = 28,
    SETTINGS_BEEP_PREVIEW_MS = 90,
    LIVE_BEEP_HOLD_MS = 450,
    LIVE_BEEP_PERIOD_MS = 180,
    LIVE_BEEP_ON_MS = 45,
    LIVE_BEEP_VOLUME_PERCENT = 70,
    STARTUP_BEEP_MS = 55,
    SHUTDOWN_BEEP_MS = 70,
};

static void shutdown_now(uint8_t beep) {
    board_dmm_beep_irq_arm(0);
    ui_note_runtime_settings();
    siggen_shutdown();
    if (beep) {
        board_buzzer_set(1);
        delay_ms(SHUTDOWN_BEEP_MS);
    }
    board_buzzer_set(0);
    settings_flush();
    board_power_off();
}

static void dmm_beep_service(uint32_t elapsed_ms) {
    uint8_t dmm_beep_seen;
    uint8_t buzzer_on = 0;
    uint8_t force_full = 0;
    uint8_t fixed_volume = 0;
    uint8_t diode_mode = ui_diode_beep_enabled();
    uint8_t live_mode = ui_live_beep_enabled();

    if (diode_mode && !diode_beep_was_enabled) {
        diode_beep_ready = 0;
        diode_beep_hold_ms = 0;
        board_dmm_beep_irq_arm(0);
        (void)board_dmm_beep_edge_seen();
    } else if (!diode_mode) {
        diode_beep_ready = 0;
    }
    diode_beep_was_enabled = diode_mode;

    if (ui_beep_ms && !diode_mode && !live_mode) {
        board_dmm_beep_irq_arm(0);
        if (elapsed_ms >= ui_beep_ms) {
            ui_beep_ms = 0;
            board_buzzer_set(0);
        } else {
            ui_beep_ms = (uint16_t)(ui_beep_ms - elapsed_ms);
            board_buzzer_set(1);
        }
        return;
    }

    if (diode_mode) {
        board_dmm_beep_irq_force_full(1);
        if (!diode_beep_ready && dmm_reading_is_real()) {
            diode_beep_ready = 1;
            (void)board_dmm_beep_edge_seen();
        }
        if (diode_beep_ready) {
#if HW_TARGET_HW40
            // PC9 edges start and end the tone from their interrupts. Until
            // the line has shown a real burst, the decoded reading stays a
            // second source, so a board without the line beeps as before.
            board_dmm_beep_irq_arm(1);
            dmm_beep_seen = board_dmm_beep_line_confirmed() ? 0u : dmm_diode_continuity_active();
#else
            board_dmm_beep_irq_arm(1);
            dmm_beep_seen = (uint8_t)(board_dmm_beep_active() || board_dmm_beep_edge_seen());
#endif
        } else {
            board_dmm_beep_irq_arm(0);
            (void)board_dmm_beep_edge_seen();
            dmm_beep_seen = 0;
        }
        if (dmm_beep_seen) {
            diode_beep_hold_ms = DIODE_BEEP_HOLD_MS;
        } else if (diode_beep_hold_ms > elapsed_ms) {
            diode_beep_hold_ms = (uint16_t)(diode_beep_hold_ms - elapsed_ms);
        } else {
            diode_beep_hold_ms = 0;
        }
        live_beep_hold_ms = 0;
        live_beep_phase_ms = 0;
        buzzer_on = diode_beep_hold_ms ? 1u : 0u;
        force_full = 1;
    } else if (live_mode) {
        board_dmm_beep_irq_force_full(0);
        board_dmm_beep_irq_arm(0);
        (void)board_dmm_beep_edge_seen();
        dmm_beep_seen = dmm_live_wire_active();
        if (dmm_beep_seen) {
            if (!live_beep_hold_ms) {
                live_beep_phase_ms = 0;
            }
            live_beep_hold_ms = LIVE_BEEP_HOLD_MS;
        } else if (live_beep_hold_ms > elapsed_ms) {
            live_beep_hold_ms = (uint16_t)(live_beep_hold_ms - elapsed_ms);
        } else {
            live_beep_hold_ms = 0;
        }

        if (live_beep_hold_ms) {
            live_beep_phase_ms = (uint16_t)((live_beep_phase_ms + elapsed_ms) % LIVE_BEEP_PERIOD_MS);
        } else {
            live_beep_phase_ms = 0;
        }
        diode_beep_hold_ms = 0;
        buzzer_on = (live_beep_hold_ms && live_beep_phase_ms < LIVE_BEEP_ON_MS) ? 1u : 0u;
        fixed_volume = LIVE_BEEP_VOLUME_PERCENT;
    } else {
        board_dmm_beep_irq_arm(0);
        diode_beep_hold_ms = 0;
        live_beep_hold_ms = 0;
        live_beep_phase_ms = 0;
        (void)board_dmm_beep_edge_seen();
    }

    ui_set_live_wire_detected((uint8_t)(live_mode && live_beep_hold_ms));

#if HW_TARGET_HW40
    uint32_t mask = 0;
    if (diode_mode) {
        // The PC9 edge and timeout own the tone while it is active.
        // Check that ownership and update PWM in one critical section.
        mask = irq_save();
        if (board_dmm_beep_line_confirmed()) {
            diode_beep_hold_ms = 0;
            buzzer_on = 0;
        }
        if (board_dmm_beep_tone_active()) {
            ui_beep_ms = 0;
            irq_restore(mask);
            return;
        }
    }
#endif

    if (ui_beep_ms && !buzzer_on) {
        if (elapsed_ms >= ui_beep_ms) {
            ui_beep_ms = 0;
            board_buzzer_set(0);
        } else {
            ui_beep_ms = (uint16_t)(ui_beep_ms - elapsed_ms);
            board_buzzer_set(1);
        }
    } else if (force_full) {
        if (buzzer_on) {
            ui_beep_ms = 0;
        }
        board_buzzer_set_full(buzzer_on);
    } else if (fixed_volume) {
        if (buzzer_on) {
            ui_beep_ms = 0;
        }
        board_buzzer_set_percent(buzzer_on, fixed_volume);
    } else if (ui_beep_ms) {
        if (elapsed_ms >= ui_beep_ms) {
            ui_beep_ms = 0;
            board_buzzer_set(0);
        } else {
            ui_beep_ms = (uint16_t)(ui_beep_ms - elapsed_ms);
            board_buzzer_set(1);
        }
    } else {
        board_buzzer_set(buzzer_on);
    }
#if HW_TARGET_HW40
    if (diode_mode) irq_restore(mask);
#endif
}

// A new reading and a reading that just went stale both change what the
// screen and the USB telemetry must show.
static void service_dmm(uint32_t elapsed_ms) {
    dmm_frame_result_t frame = dmm_poll();
    if (frame != DMM_FRAME_NONE) {
        if (frame == DMM_FRAME_CHANGED) dmm_beep_service(0);
        ui_dmm_measurement_updated(frame == DMM_FRAME_CHANGED);
        if (frame == DMM_FRAME_CHANGED) ui_dmm_send_usb_telemetry();
    }
    if (dmm_tick(elapsed_ms)) {
        ui_dmm_measurement_updated(1);
        ui_dmm_send_usb_telemetry();
    }
}

int main(void) {
    board_init();
    siggen_shutdown();
    battery_init();
    input_init();
    dmm_init();
    board_buzzer_init();

    lcd_init();
    usb_msc_init();
    ui_init();
    lcd_display_on();
    delay_ms(50);
    board_backlight_set(1);
    load_counter_init();
    ui_beep_ms = STARTUP_BEEP_MS;
    uint32_t last_tick = board_millis(), last_beep = last_tick;

    while (1) {
        uint32_t active_start = load_counter_read();
        uint32_t now = board_millis();
        uint32_t elapsed_ms = now - last_tick;
        last_tick = now;
        service_dmm(elapsed_ms);
        uint32_t events = input_take_event();
        if (events & KEY_POWER) shutdown_now(1);
        // Account for the previous interval before a key starts a new timeout.
        ui_tick(elapsed_ms);
        if (events) {
            ui_handle_keys(events);
            if (events & KEY_REPEAT) {
                ui_beep_ms = 0;
            } else if (ui_consume_beep_preview()) {
                ui_beep_ms = SETTINGS_BEEP_PREVIEW_MS;
            } else {
                ui_beep_ms = KEY_BEEP_MS;
            }
            dmm_beep_service(0);
            last_beep = board_millis();
        }
        if (ui_auto_sleep_due()) {
            shutdown_now(0);
        }
        fw_update_service();
        uint32_t active_ticks = load_counter_elapsed(active_start, load_counter_read());

        uint32_t idle_start = load_counter_read();
        uint32_t idle_ms = board_millis();
        do {
            usb_msc_poll();
#if !HW_TARGET_HW40
            lcd_service_pending_rows();
#endif
#if LEGACY_RING_TRIGGER && SCOPE_HW_CAPTURE
            if (ui_scope_idle()) break;
#endif
            now = board_millis();
            dmm_beep_service(now - last_beep);
            last_beep = now;
            if (input_event_pending() || now - idle_ms >= 20u) break;
#if HW_TARGET_HW40
            // A frame can carry the continuity fallback: decode it now
            // instead of after the rest of the idle window.
            if (dmm_frame_pending() && ui_diode_beep_enabled()) break;
#endif
            board_idle_wait();
        } while (1);
        uint32_t idle_ticks = load_counter_elapsed(idle_start, load_counter_read());
        ui_set_load_sample(active_ticks, idle_ticks);
    }
}
