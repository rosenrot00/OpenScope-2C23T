// HW4.0 continuity beep: dmm_beep_service() in src/main.c driving the real board.c.
#include <assert.h>
#include <stdio.h>
#include "sparse_regs.h"
#define __asm__
#define volatile(...)
#include "../src/board.c"
#undef volatile
#undef __asm__
#define main firmware_main
#include "../src/main.c"
#undef main

// --- stubs for everything else main.c references
static uint8_t s_diode, s_live, s_real, s_cont, s_pending, s_wire_detected;
static uint8_t inject_pc9_edge;
static void edge(void);
uint8_t ui_diode_beep_enabled(void) { return s_diode; }
uint8_t ui_live_beep_enabled(void) { return s_live; }
uint8_t dmm_reading_is_real(void) { return s_real; }
uint8_t dmm_diode_continuity_active(void) { return s_cont; }
uint8_t dmm_live_wire_active(void) { return 0; }
uint8_t dmm_frame_pending(void) { return s_pending; }
void ui_set_live_wire_detected(uint8_t v) {
    s_wire_detected = v;
    if (inject_pc9_edge) {
        inject_pc9_edge = 0;
        edge();
        assert(board_dmm_beep_tone_active());
        assert(TMR_CCEN(TMR5_BASE) & (1u << 4));
    }
}
void siggen_shutdown(void) {}
void dmm_init(void) {}
void lcd_init(void) {}
void lcd_display_on(void) {}
void usb_msc_init(void) {}
void usb_msc_poll(void) {}
void ui_init(void) {}
void ui_set_load_sample(uint32_t a, uint32_t b) { (void)a; (void)b; }
dmm_frame_result_t dmm_poll(void) { return DMM_FRAME_NONE; }
void ui_dmm_measurement_updated(uint8_t c) { (void)c; }
void ui_dmm_send_usb_telemetry(void) {}
uint8_t dmm_tick(uint32_t ms) { (void)ms; return 0; }
void ui_tick(uint32_t ms) { (void)ms; }
void ui_handle_keys(uint32_t e) { (void)e; }
uint8_t ui_consume_beep_preview(void) { return 0; }
uint8_t ui_auto_sleep_due(void) { return 0; }
void fw_update_service(void) {}
void ui_note_runtime_settings(void) {}
void settings_flush(void) {}

#define CCEN_CH2 (1u << 4)
static int ccen(void) { return !!(TMR_CCEN(TMR5_BASE) & CCEN_CH2); }
static void edge(void) { pc9_set(0); EXTI_PR |= PC9_BIT; EXTI9_5_IRQHandler(); pc9_set(1); }
static void edges(unsigned n) { while (n--) edge(); }
static void overflow(void) { TMR_CTRL1(TMR6_BASE) &= ~1u; TMR_STS(TMR6_BASE) = 1; TMR6_IRQHandler(); }
static int tmr6_running(void) { return TMR_CTRL1(TMR6_BASE) & 1u; }
static void svc(uint32_t ms) { dmm_beep_service(ms); }

int main(void) {
    RCC_CFGR = 0;
    pc9_set(1);
    board_buzzer_init();

    // No beep outside diode mode: edges are counted but never sound.
    s_diode = 0; s_real = 1;
    svc(1);
    edge();
    assert(!tmr6_running() && !board_dmm_beep_tone_active() && !ccen());
    svc(1);
    assert(!ccen());

    // Diode mode before the first real frame: line disarmed.
    s_diode = 1; s_real = 0;
    svc(1);
    edge();
    assert(!tmr6_running() && !board_dmm_beep_tone_active() && !ccen());
    assert(board_dmm_beep_burst_count() == 0);

    // Fallback while the line is unconfirmed: frame source beeps at full volume.
    s_real = 1; s_cont = 1;
    svc(10);
    assert(ccen() && TMR_C2DT(TMR5_BASE) == 500u);
    assert(!board_dmm_beep_line_confirmed());
    s_cont = 0;
    svc(20);                       // hold 30 -> 10
    assert(ccen());
    svc(20);                       // hold expired
    assert(!ccen());

    // Arming works once the first frame is real: now an edge sounds.
    edge();
    assert(tmr6_running() && board_dmm_beep_tone_active() && ccen());
    overflow();
    svc(1);
    assert(!ccen() && !board_dmm_beep_tone_active());

    // Timeout turn-off: the pass after the overflow finishes the off and does not restart it.
    edge();
    assert(ccen() && TMR_C2DT(TMR5_BASE) == 500u);
    overflow();
    assert(TMR_C2DT(TMR5_BASE) == 0 && ccen());   // IRQ only silences
    svc(1);
    assert(!ccen());
    svc(1);
    assert(!ccen() && TMR_C2DT(TMR5_BASE) == 0 && !board_dmm_beep_tone_active());

    // Handover: a confirming burst retires the frame source.
    assert(!board_dmm_beep_line_confirmed());
    edges(8);
    assert(board_dmm_beep_line_confirmed());
    overflow();
    svc(1);
    assert(!ccen());
    s_cont = 1;
    svc(10);
    svc(10);
    assert(!ccen());                                // frame alone no longer sounds
    inject_pc9_edge = 1;
    svc(1);
    assert(!inject_pc9_edge && board_dmm_beep_tone_active());
    assert(ccen() && TMR_C2DT(TMR5_BASE) == 500u);
    overflow();
    svc(1);
    edge();
    assert(ccen() && board_dmm_beep_tone_active());  // edges still do
    overflow();
    svc(1);
    assert(!ccen());

    // A pass while only the edge tone holds the buzzer must not rewrite C2DT.
    s_cont = 0;
    svc(50);
    edge();
    assert(TMR_C2DT(TMR5_BASE) == 500u);
    TMR_C2DT(TMR5_BASE) = 123;                      // sentinel: set_full(1) would restore 500
    svc(1);
    assert(TMR_C2DT(TMR5_BASE) == 123 && ccen());
    TMR_C2DT(TMR5_BASE) = 500;
    overflow();
    svc(1);
    assert(!ccen());

    // A pending key-press beep must not lower the continuity tone: the edge tone
    // counts as buzzer_on, so ui_beep_ms is dropped and C2DT stays at full volume.
    edge();
    assert(TMR_C2DT(TMR5_BASE) == 500u && ccen());
    ui_beep_ms = KEY_BEEP_MS;
    svc(1);
    assert(TMR_C2DT(TMR5_BASE) == 500u && ui_beep_ms == 0 && ccen());
    overflow();
    svc(1);
    assert(!ccen());

    // Leaving diode mode disarms the line and silences a live tone.
    edge();
    assert(ccen());
    s_diode = 0;
    svc(1);
    assert(!tmr6_running() && !board_dmm_beep_tone_active() && !ccen());
    edge();
    assert(!tmr6_running() && !board_dmm_beep_tone_active() && !ccen());

    puts("dmm_beep service: mode gating, frame fallback, handover, timeout off, no C2DT rewrite and key beep under the tone passed");
    return 0;
}
