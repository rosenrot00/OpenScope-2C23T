#include <assert.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#define __asm__
#define volatile(...)
#define dmm_current_mode dmm_wire_mode
#include "../src/dmm.c"
#undef dmm_current_mode
#undef volatile
#undef __asm__
#define SCOPE_UI_SAFE_STUB 0
#include "../src/ui.c"
#include "../tools/host_display.h"
#include "../src/font.c"
#include "../src/fft.c"

static uint8_t test_pct = 87;
static uint8_t test_charging;
static uint8_t test_usb;
static uint16_t test_mv = 3950;
static uint16_t previous_frame[LCD_WIDTH * LCD_HEIGHT];
static uint16_t partial_header[LCD_WIDTH * DMM_STATUS_H];

uint8_t battery_percent(void) { return test_pct; }
uint16_t battery_millivolts(void) { return test_mv; }
uint8_t battery_is_charging(void) { return test_charging; }
uint8_t usb_cdc_is_configured(void) { return test_usb; }
uint8_t scope_hw_enabled(void) { return 1; }
uint8_t scope_hw_ready(void) { return 1; }
uint32_t load_counter_read(void) { return 0; }
uint32_t load_counter_elapsed(uint32_t start, uint32_t end) { return start - end; }
void fw_update_status(fw_update_status_t *s) { memset(s, 0, sizeof(*s)); }
uint8_t arb_file_count(void) { return 0; }
const char *arb_file_name(uint8_t index) { (void)index; return ""; }
// Mode switches touch the generator, scope and USB: no hardware on the host.
void gpio_config_mask(uint32_t base, uint16_t mask, uint8_t cfg) { (void)base; (void)mask; (void)cfg; }
void scope_hw_configure_channels(scope_sampling_t plan, uint8_t ch1_vdiv, uint8_t ch2_vdiv, uint8_t ch1_dc, uint8_t ch2_dc, uint16_t ch1_dac, uint16_t ch2_dac, uint8_t timer_roll) {
    (void)plan; (void)ch1_vdiv; (void)ch2_vdiv; (void)ch1_dc; (void)ch2_dc; (void)ch1_dac; (void)ch2_dac; (void)timer_roll;
}
void scope_hw_slow_start(uint8_t timebase) { (void)timebase; }
void scope_hw_slow_stop(void) {}
void settings_note(const settings_state_t *settings) { (void)settings; }
void siggen_configure(uint8_t enabled, uint8_t wave, uint32_t freq_hz, uint8_t duty_percent,
                      uint8_t amplitude_tenths_v) {
    (void)enabled; (void)wave; (void)freq_hz; (void)duty_percent; (void)amplitude_tenths_v;
}
void siggen_shutdown(void) {}
void siggen_set_frequency(uint32_t hz) { (void)hz; }
void delay_ms(uint32_t ms) { (void)ms; }
void usb_cdc_send_bytes(const uint8_t *data, uint16_t len) { (void)data; (void)len; }
void usb_cdc_send_dmm(const char *mode, const char *val, const char *unit, uint8_t valid) {
    (void)mode; (void)val; (void)unit; (void)valid;
}
uint8_t arb_scan_files(void) { return 0; }
void scope_hw_arm(void) {}
void siggen_set_arb_waveform(const uint8_t *samples, uint16_t count) { (void)samples; (void)count; }

// Run the actual collect/render paths, but not the MMIO DMA flush.
static void render(ui_render_job_t job) {
    current_render_job = job;
    full_scene_clear = 0;
    memcpy(previous_frame, frame_buffer, sizeof(previous_frame));
    if (ui.mode == UI_MODE_SCOPE && ui.overlay == UI_OVERLAY_NONE && job != UI_RENDER_BATTERY)
        scope_refresh_readouts();
    if (dmm_prepare_render(job)) lcd_render(ui_render_dispatch, 0);
    else dirty_reset();

    for (uint16_t y = 0; y < LCD_HEIGHT; ++y) {
        for (uint16_t x = 0; x < LCD_WIDTH; ++x) {
            uint32_t i = (uint32_t)y * LCD_WIDTH + x;
            if (previous_frame[i] == frame_buffer[i]) continue;
            uint8_t covered = 0;
            for (uint8_t r = 0; r < dirty_count; ++r) {
                covered |= x >= dirty_rects[r].x0 && x <= dirty_rects[r].x1 &&
                           y >= dirty_rects[r].y0 && y <= dirty_rects[r].y1;
            }
            assert(covered);
        }
    }
}

static void low_current_reading(const char digits[4], unsigned dots) {
    uint8_t frame[9] = {0x5A, 0xA5};
    uint8_t segments[4];
    for (unsigned i = 0; i < 4; ++i) {
        const char *p = strchr(dmm_segment_chars, digits[i]);
        assert(p);
        segments[i] = dmm_segment_codes[p - dmm_segment_chars];
        if (dots & (1u << i)) segments[i] |= 0x10;
    }
    frame[2] = segments[0] & 0xF0;
    frame[3] = (segments[1] & 0xF0) | (segments[0] & 0x0F);
    frame[4] = (segments[2] & 0xF0) | (segments[1] & 0x0F);
    frame[5] = (segments[3] & 0xF0) | (segments[2] & 0x0F);
    frame[6] = (segments[3] & 0x0F) | 0x10;
    frame[8] = 1;
    ui.mode = UI_MODE_DMM;
    ui.overlay = UI_OVERLAY_NONE;
    ui.auto_range = 1;
    dmm_wire_mode = ui.dmm_mode = DMM_MODE_DC_LO_CURR;
    dmm_hold_active = dmm_rel_active = 0;
    dmm_stats_reset();
    (void)parse_frame(frame);
    assert(dmm_has_reading() && dmm_value_is_numeric());
}

static void test_low_current_bar(void) {
    uint16_t y = DMM_CARD_Y + 115u;
    low_current_reading("5000", 0);
    assert(!strcmp(dmm_display_value(), "5000"));
    render(UI_RENDER_FULL);
    assert(frame_buffer[y * LCD_WIDTH + DMM_IN_X + 100u] == D_ACCENT);
    assert(frame_buffer[y * LCD_WIDTH + DMM_IN_X + 200u] == D_TRACK);

    low_current_reading("5000", 1);
    render(UI_RENDER_FULL);
    assert(frame_buffer[y * LCD_WIDTH + DMM_IN_X + 100u] == D_TRACK);
    assert(frame_buffer[y * LCD_WIDTH + DMM_IN_X + 200u] == D_ACCENT);
}

static void test_gen_frequency_layout(void) {
    uint16_t digit_w = gfx_text_width(&font_medium, "0");
    uint16_t comma_w = gfx_text_width(&font_medium, ",");
    assert(5u + GEN_FREQ_EDIT_DIGITS * digit_w + 2u * comma_w + 2u + gfx_text_width(&font_small, "Hz") <= GEN_FREQ_CHIP_W - 4u);
    assert(12u + GEN_DUTY_EDIT_DIGITS * digit_w + 2u + gfx_text_width(&font_medium, "%") <= GEN_DUTY_CHIP_W - 3u);
    assert(18u + GEN_AMP_EDIT_DIGITS * digit_w + 2u + gfx_text_width(&font_medium, ".V") <= GEN_AMP_CHIP_W - 3u);
    assert(GEN_OUTPUT_X + GEN_OUTPUT_W == LCD_WIDTH - GEN_PARAM_ROW_X);

    ui.mode = UI_MODE_GEN;
    ui.overlay = UI_OVERLAY_NONE;
    ui.gen_wave = SIGGEN_WAVE_SQUARE;
    ui.gen_param = GEN_PARAM_FREQ;
    ui.gen_freq_hz = GEN_MAX_FREQ_HZ;
    gen_freq_edit_pos = GEN_FREQ_EDIT_DIGITS - 1u;
    render(UI_RENDER_FULL);
    uint16_t first_digit = GEN_PARAM_ROW_X + GEN_WAVE_CHIP_W + GEN_PARAM_CHIP_GAP + 5u;
    uint16_t commas[] = {first_digit + digit_w, first_digit + 4u * digit_w + comma_w};
    uint16_t fill = gfx_blend(D_GEN, D_BG, 3);
    for (size_t i = 0; i < sizeof(commas) / sizeof(commas[0]); ++i) {
        unsigned ink = 0;
        for (uint16_t y = Y_SOFT + 26u; y < Y_SOFT + 33u; ++y) {
            for (uint16_t x = commas[i]; x < commas[i] + comma_w; ++x) {
                ink += frame_buffer[y * LCD_WIDTH + x] != fill;
            }
        }
        assert(ink);
    }
    static const uint16_t gaps[] = {
        GEN_PARAM_ROW_X + GEN_WAVE_CHIP_W,
        GEN_PARAM_ROW_X + GEN_WAVE_CHIP_W + GEN_PARAM_CHIP_GAP + GEN_FREQ_CHIP_W,
        GEN_OUTPUT_X - GEN_PARAM_CHIP_GAP,
    };
    for (uint16_t y = Y_SOFT + 4u; y < Y_SOFT + 36u; ++y) {
        for (size_t i = 0; i < sizeof(gaps) / sizeof(gaps[0]); ++i) {
            for (uint16_t x = gaps[i]; x < gaps[i] + GEN_PARAM_CHIP_GAP; ++x) {
                assert(frame_buffer[y * LCD_WIDTH + x] == D_BG);
            }
        }
    }
}

static void assert_dmm_matches_full(void) {
    render(UI_RENDER_FULL);
    assert(!memcmp(previous_frame, frame_buffer, sizeof(previous_frame)));
}

static void test_dmm_damage(void) {
    low_current_reading("5000", 0);
    dmm_stats_update();
    dmm_running_add(&dmm_stats.run, 4000 * DMM_VALUE_SCALE);
    dmm_running_add(&dmm_stats.run, 6000 * DMM_VALUE_SCALE);
    render(UI_RENDER_FULL);
    dmm_running_add(&dmm_stats.run, 5000 * DMM_VALUE_SCALE + 4);
    render(UI_RENDER_DMM_READING);
    assert(!dirty_count);
    dmm_running_add(&dmm_stats.run, 5900 * DMM_VALUE_SCALE);
    render(UI_RENDER_DMM_READING);
    assert(dmm_damage == (DMM_DRAW_STAT << 1) && dirty_count == 1);
    assert(dirty_rects[0].x0 == DMM_X + DMM_STAT_STEP && dirty_rects[0].y0 == DMM_STATS_Y);
    assert_dmm_matches_full();

    low_current_reading("5001", 0);
    render(UI_RENDER_DMM_READING);
    assert((dmm_damage & DMM_DRAW_CARD) == DMM_DRAW_VALUE);
    assert_dmm_matches_full();
    low_current_reading("1234", 2);
    render(UI_RENDER_DMM_READING);
    assert(dmm_damage & DMM_DRAW_BAR);
    assert_dmm_matches_full();

    dmm_wire_mode = ui.dmm_mode = DMM_MODE_DCV;
    strcpy(dmm_unit, "V");
    strcpy(dmm_value, "1.000");
    assert(parse_fixed_units(dmm_value, &dmm_value_fixed));
    dmm_toggle_hold();
    assert(dmm_hold_active);
    render(UI_RENDER_FULL);
    strcpy(dmm_value, "2.000");
    assert(parse_fixed_units(dmm_value, &dmm_value_fixed));
    render(UI_RENDER_DMM_READING);
    assert(!dirty_count);
    strcpy(dmm_value, "65.00");
    assert(parse_fixed_units(dmm_value, &dmm_value_fixed));
    render(UI_RENDER_DMM_READING);
    assert((dmm_damage & DMM_DRAW_CARD) == DMM_DRAW_CARD);
    assert_dmm_matches_full();

    ui.dmm_mode = DMM_MODE_LIVE;
    dmm_live_wire_alert = 0;
    render(UI_RENDER_FULL);
    render(UI_RENDER_DMM_READING);
    assert(!dirty_count);
    dmm_live_wire_alert = 1;
    render(UI_RENDER_DMM_READING);
    assert(dirty_count > 0);
    assert_dmm_matches_full();
    dmm_live_wire_alert = 0;
    dmm_toggle_hold();
}

static void test_bar_ratios(void) {
    uint32_t seed = 12345u;
    for (uint32_t fs = 1u; fs <= 100000000u; fs *= 10u) {
        for (uint16_t width = DMM_IN_W / 2u; width <= DMM_IN_W; width *= 2u) {
            assert(dmm_bar_length(0, fs, width) == 0);
            assert(dmm_bar_length(fs, fs, width) == width);
            assert(dmm_bar_length(fs + 1u, fs, width) == width);
            for (unsigned i = 0; i < 1000; ++i) {
                seed = seed * 1664525u + 1013904223u;
                uint32_t v = seed % fs;
                assert(dmm_bar_length(v, fs, width) == (uint64_t)v * width / fs);
            }
        }
    }
    assert(dmm_bar_length(1, 0, DMM_IN_W) == 0);
}

static void test_status_snapshot(void) {
    test_pct = 75;
    test_charging = test_usb = 0;
    test_mv = 3900;
    battery_snapshot_store();
    assert(!battery_snapshot_changed());
    test_mv = 4000; // The new header does not display battery voltage.
    assert(!battery_snapshot_changed());
    test_usb = 1;
    assert(battery_snapshot_changed());
    assert(!battery_snapshot_changed());
    test_charging = 1;
    assert(battery_snapshot_changed());
    test_pct = 76;
    assert(battery_snapshot_changed());
    gen_output_applied = 1;
    assert(battery_snapshot_changed());
    gen_output_applied = 0;
    assert(battery_snapshot_changed());
}

static void test_fw_update_error_overlay_times_out(void) {
    fw_update_status_t status = { .state = FW_UPDATE_STATE_ERROR, .sequence = 1 };
    assert(ui_fw_update_overlay_tick(&status, 20));
    assert(ui_fw_update_error_ms == FW_UPDATE_ERROR_OVERLAY_MS);
    assert(!ui_fw_update_overlay_tick(&status, FW_UPDATE_ERROR_OVERLAY_MS - 1u));
    assert(ui_fw_update_error_ms == 1);
    assert(ui_fw_update_overlay_tick(&status, 20));
    assert(!ui_fw_update_error_ms && !ui_fw_update_overlay_tick(&status, 20));
    assert(status.state == FW_UPDATE_STATE_ERROR);
}

static void test_no_manual_range_badge(void) {
    low_current_reading("5000", 0);
    ui.auto_range = 0;
    render(UI_RENDER_FULL);
    ui.auto_range = 1;
    render(UI_RENDER_FULL);
    assert(!memcmp(previous_frame, frame_buffer, sizeof(previous_frame)));
}

// Bounding box of the pixels in one key that differ from the key's fill.
typedef struct { int16_t x0, y0, x1, y1; uint16_t fg_pixels; } key_ink_t;

static key_ink_t key_ink(uint16_t key_x, uint16_t fill, uint16_t fg, int16_t from_x, int16_t to_x) {
    key_ink_t k = {32767, 32767, -1, -1, 0};
    for (int16_t y = DMM_KEYS_Y + 1; y < DMM_KEYS_Y + DMM_KEYS_H - 1; ++y) {
        for (int16_t x = (int16_t)(key_x + from_x); x <= (int16_t)(key_x + to_x); ++x) {
            uint16_t c = frame_buffer[y * LCD_WIDTH + x];
            if (c == fill) continue;
            if (x < k.x0) k.x0 = x;
            if (x > k.x1) k.x1 = x;
            if (y < k.y0) k.y0 = y;
            if (y > k.y1) k.y1 = y;
            k.fg_pixels = (uint16_t)(k.fg_pixels + (c == fg));
        }
    }
    return k;
}

static void test_dmm_softkeys(void) {
    enum { KEY_W = 71, TEST_X = 9 + 77, CENTER_Y = DMM_KEYS_Y + 13 };
    key_ink_t k;
    ui.mode = UI_MODE_DMM;
    ui.overlay = UI_OVERLAY_NONE;
    dmm_valid = 0;
    dmm_hold_active = dmm_rel_active = 0;
    dmm_group_choice[DMM_GROUP_TEST] = 0;

    // Diode + continuity, selected: drawn in the text colour on the accent,
    // centred in the key.
    ui.dmm_mode = DMM_MODE_DIODE;
    render(UI_RENDER_FULL);
    assert(frame_buffer[(DMM_KEYS_Y + 2) * LCD_WIDTH + TEST_X + 35] == D_ACCENT);
    k = key_ink(TEST_X, D_ACCENT, D_BG, 6, KEY_W - 7);
    assert(k.fg_pixels > 40);
    assert(abs((k.x0 + k.x1) - (2 * TEST_X + KEY_W - 1)) <= 3);
    assert(abs((k.y0 + k.y1) - 2 * CENTER_Y) <= 3);

    // Capacitor: two separate plates on the symbol's middle row.
    ui.dmm_mode = DMM_MODE_CAP;
    dmm_group_choice[DMM_GROUP_TEST] = 1;
    render(UI_RENDER_LOCAL_CHANGE);
    k = key_ink(TEST_X, D_ACCENT, D_BG, 6, KEY_W - 7);
    assert(abs((k.x0 + k.x1) - (2 * TEST_X + KEY_W - 1)) <= 3);
    {
        uint8_t runs = 0, in_run = 0;
        int16_t y = (int16_t)(CENTER_Y - 4);
        for (int16_t x = k.x0; x <= k.x1; ++x) {
            uint8_t ink = frame_buffer[y * LCD_WIDTH + x] == D_BG;
            runs = (uint8_t)(runs + (ink && !in_run));
            in_run = ink;
        }
        assert(runs == 2);
    }

    // Not selected: fill and text colour swap; a reading update leaves the
    // keys untouched.
    ui.dmm_mode = DMM_MODE_AUTO;
    render(UI_RENDER_LOCAL_CHANGE);
    assert(frame_buffer[(DMM_KEYS_Y + 2) * LCD_WIDTH + 44] == D_ACCENT);
    assert(frame_buffer[(DMM_KEYS_Y + 2) * LCD_WIDTH + TEST_X + 35] == D_CARD);
    assert(key_ink(TEST_X, D_CARD, D_SUB, 6, KEY_W - 7).fg_pixels > 20);
    render(UI_RENDER_DMM_READING);
    assert(!memcmp(previous_frame + (DMM_KEYS_Y - 2) * LCD_WIDTH,
                   frame_buffer + (DMM_KEYS_Y - 2) * LCD_WIDTH,
                   (LCD_HEIGHT - DMM_KEYS_Y + 2) * LCD_WIDTH * sizeof(*frame_buffer)));

    // AC volts: the wave sits beside the V, centred on the capital letter,
    // with a stroke at least two pixels thick.
    ui.dmm_mode = DMM_MODE_ACV;
    render(UI_RENDER_LOCAL_CHANGE);
    {
        enum { V_KEY_X = 9 };
        int16_t v_w = (int16_t)gfx_text_width(&font_medium, "V");
        key_ink_t all = key_ink(V_KEY_X, D_ACCENT, D_BG, 6, KEY_W - 7);
        key_ink_t letter = key_ink(V_KEY_X, D_ACCENT, D_BG, all.x0 - V_KEY_X, all.x0 - V_KEY_X + v_w - 2);
        key_ink_t wave = key_ink(V_KEY_X, D_ACCENT, D_BG, all.x0 - V_KEY_X + v_w + 2, KEY_W - 7);
        uint8_t thick = 0;
        assert(wave.fg_pixels > 10);
        assert(abs((wave.y0 + wave.y1) - (letter.y0 + letter.y1)) <= 2);
        // The label as a whole sits in the middle of the pill.
        assert(abs((letter.y0 + letter.y1) - (2 * DMM_KEYS_Y + DMM_KEYS_H - 1)) <= 1);
        for (int16_t x = wave.x0; x <= wave.x1 && !thick; ++x) {
            for (int16_t y = wave.y0; y < wave.y1; ++y) {
                if (frame_buffer[y * LCD_WIDTH + x] == D_BG && frame_buffer[(y + 1) * LCD_WIDTH + x] == D_BG) {
                    thick = 1;
                    break;
                }
            }
        }
        assert(thick);
    }
}

static void test_partial_headers(void) {
    for (unsigned mode = UI_MODE_DMM; mode <= UI_MODE_GEN; ++mode) {
        for (uint8_t chrome = 0; chrome < 2; ++chrome) {
            ui.mode = (ui_mode_t)mode;
            ui.overlay = UI_OVERLAY_NONE;
            ui.chrome_visible = chrome;
            ui.softkeys_ms = 0;
            test_pct = 87;
            test_charging = test_usb = 0;
            render(UI_RENDER_FULL);
            test_pct = 86;
            test_charging = test_usb = 1;
            render(UI_RENDER_BATTERY);
            memcpy(partial_header, frame_buffer, sizeof(partial_header));
            assert(!memcmp(previous_frame + LCD_WIDTH * DMM_STATUS_H,
                           frame_buffer + LCD_WIDTH * DMM_STATUS_H,
                           sizeof(frame_buffer) - sizeof(partial_header)));
            render(UI_RENDER_FULL);
            assert(!memcmp(partial_header, frame_buffer, sizeof(partial_header)));
        }
    }
}

static void test_trigger_labels(void) {
    for (uint8_t ch = 0; ch < 2; ++ch) {
        ui.scope_trigger_source = ch + 1u;
        for (uint8_t range = 0; range < SCOPE_VDIV_COUNT; ++range) {
            scope_vdiv_ch[ch] = range;
            for (uint8_t probe = 0; probe < 2; ++probe) {
                scope_probe_x10[ch] = probe;
                for (uint16_t level = 12; level <= 243; ++level) {
                    char expected[11];
                    ui.scope_trigger_level = (uint8_t)level;
                    int mv = scope_raw_delta_mv(ch, (uint8_t)level);
                    unsigned tenths = ((unsigned)(mv < 0 ? -mv : mv) + 50u) / 100u;
                    snprintf(expected, sizeof(expected), "%c%u.%uV",
                             mv < 0 && tenths ? '-' : '+', tenths / 10u, tenths % 10u);
                    assert(!strcmp(scope_trigger_level_label(), expected));
                }
            }
        }
    }
}

static void render_trigger_line(void *ctx) {
    (void)ctx;
    lcd_fill(D_PLOT);
    draw_scope_trigger_line(8, 28, 304, 190, D_PLOT);
}

static void test_trigger_line_position(void) {
    ui.chrome_visible = 0;
    ui.scope_display = SCOPE_DISPLAY_YT;
    ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
    for (uint8_t ch = 0; ch < 2; ++ch) {
        ui.scope_trigger_source = ch + 1u;
        scope_ch_enabled[ch] = 1;
        scope_ch_pos[ch] = ch ? 14 : -12;
        scope_probe_x10[ch] = 0;
        scope_vdiv_ch[ch] = 5;
        for (uint16_t raw = 12; raw <= 243; raw += 17) {
            ui.scope_trigger_level = (uint8_t)raw;
            int16_t center = scope_channel_center(scope_channel_base_center_for(ch), ch);
            int16_t expected_y = scope_scaled_sample_y(ch, (uint8_t)raw, center, 190, 29, 216);
            lcd_render(render_trigger_line, 0);
            assert(frame_buffer[(uint32_t)expected_y * LCD_WIDTH + 33u] == scope_channel_color(ch + 1u));
        }
    }
}

static void test_scope_trace_columns(void) {
    uint8_t samples[302];
    memset(samples, 90, sizeof(samples));
    samples[2] = 40; // A narrow pulse between former stride-three vertices.
    samples[5] = samples[6] = 0;
    samples[8] = samples[9] = 255;
    samples[300] = 100;
    scope_column_t columns[sizeof(samples)];
    for (unsigned i=0; i<sizeof(samples); ++i)
        columns[i] = scope_column(samples[i], samples[i + (i+1u < sizeof(samples))]);
    memset(frame_buffer, 0, sizeof(frame_buffer));
    host_display_begin_render();
    scope_draw_columns(columns, sizeof(samples), 9, 29, 216, C_CH1);
    for (unsigned x = 0; x < LCD_WIDTH; ++x) {
        for (unsigned y = 0; y < LCD_HEIGHT; ++y) {
            int lit = 0;
            if (x >= 9 && x < 311 && y >= 29 && y <= 216) {
                unsigned i = x - 9, a = samples[i];
                unsigned b = i + 1 < sizeof(samples) ? samples[i + 1] : a;
                lit = y >= (a < b ? a : b) && y <= (a > b ? a : b);
            }
            assert(frame_buffer[y * LCD_WIDTH + x] == (lit ? C_CH1 : 0));
        }
    }
}

static void test_single_pixel_traces(void) {
    ui.mode = UI_MODE_SCOPE;
    ui.overlay = UI_OVERLAY_NONE;
    ui.chrome_visible = ui.softkeys_ms = 0;
    ui.scope_display = SCOPE_DISPLAY_YT;
    ui.scope_afterglow = 0;
    ui.scope_cursor_mode = SCOPE_CURSOR_OFF;
    ui.scope_trigger_mode = SCOPE_TRIGGER_FREE;
    scope_clear_menus();
    scope_math_mode = scope_hide_traces = scope_fft_src = scope_measure_visible = 0;
    scope_ch_enabled[0] = scope_ch_enabled[1] = ui.running = scope_frame_valid = 1;
    scope_ch_pos[0] = scope_ch_pos[1] = 0;
    scope_h_pos = scope_roll_display_offset = 0;
    memset(scope_samples, 128, sizeof(scope_samples));
    memset(scope_slow_roll_raw, 128, sizeof(scope_slow_roll_raw));
    scope_slow_roll_count = SCOPE_SLOW_ROLL_MAX_POINTS;

    for (uint8_t roll = 0; roll < 2; ++roll) {
        ui.scope_timebase = roll ? SCOPE_TIMEBASE_COUNT - 1u : SCOPE_TIMEBASE_DEFAULT;
        assert(scope_slow_roll_active() == roll);
        scope_trace_invalidate();
        render(UI_RENDER_FULL);
        for (uint8_t ch = 0; ch < 2; ++ch) {
            int16_t y = scope_channel_base_center_for(ch);
            uint16_t color = ch ? C_CH2 : C_CH1;
            for (unsigned x = PLOT_X + 20u; x < PLOT_X + PLOT_W - 20u; ++x) {
                assert(frame_buffer[y * LCD_WIDTH + x] == color);
                assert(frame_buffer[(y - 1) * LCD_WIDTH + x] != color);
                assert(frame_buffer[(y + 1) * LCD_WIDTH + x] != color);
            }
        }
    }
}

static void test_dense_trace(void) {
    scope_column_t cols[4];
    scope_plot_window_t w = {.start = 100, .count = 13};
    ui.scope_display = SCOPE_DISPLAY_YT;
    scope_frame_valid = 1;
    memset(scope_samples, 128, sizeof(scope_samples));
    for (unsigned ch=0; ch<2; ++ch) {
        scope_vdiv_ch[ch] = 5; scope_probe_x10[ch] = 0;
        scope_samples[2*105+ch] = 120-ch;
        scope_samples[2*107+ch] = 140+ch;
        scope_samples[2*113+ch] = 255; // first excluded sample
        scope_prepare_columns(cols, 4, w, ch, 120, 190, 3);
        uint8_t baseline = scope_scaled_sample_y(ch,128,120,190,0,255);
        scope_column_t mid = scope_column(scope_scaled_sample_y(ch,120-ch,120,190,0,255),
                                           scope_scaled_sample_y(ch,140+ch,120,190,0,255));
        assert(mid.top < baseline && mid.bottom > baseline);
        assert(cols[1].top==mid.top && cols[1].bottom==mid.bottom);
        for (unsigned i=0;i<4;++i) if (i!=1)
            assert(cols[i].top==baseline && cols[i].bottom==baseline);
    }
    scope_frame_valid=0;
}

static unsigned check_scope_pixels(int partial) {
    ui_render_job(UI_RENDER_SCOPE_FRAME);
    unsigned width = dirty_count ? dirty_rects[0].x1 - dirty_rects[0].x0 + 1u : 0;
    if (partial) {
        assert(dirty_count <= 1);
        if (dirty_count) assert(dirty_rects[0].y0 >= PLOT_Y && dirty_rects[0].y1 < PLOT_Y + PLOT_H);
    } else {
        assert(dirty_count == 1 && dirty_rects[0].x0 == 0 && dirty_rects[0].y0 == 0 &&
               dirty_rects[0].x1 == LCD_WIDTH - 1 && dirty_rects[0].y1 == LCD_HEIGHT - 1);
    }
    memcpy(previous_frame, frame_buffer, sizeof(previous_frame));
    lcd_render(ui_render_dispatch, 0);
    for (unsigned i = 0; i < LCD_WIDTH * LCD_HEIGHT; ++i) {
        if (previous_frame[i] != frame_buffer[i]) {
            fprintf(stderr, "Scope mismatch at %u,%u: %x != %x, count=%u offset=%d damage=%d,%d..%d,%d\n",
                    i % LCD_WIDTH, i / LCD_WIDTH, previous_frame[i], frame_buffer[i], scope_slow_roll_count,
                    scope_roll_display_offset, scope_damage.x0, scope_damage.y0, scope_damage.x1, scope_damage.y1);
            break;
        }
    }
    assert(!memcmp(previous_frame, frame_buffer, sizeof(previous_frame)));
    return width;
}

static void append_roll_snapshot_point(uint8_t a, uint8_t b) {
    roll_append(&roll_front, &(scope_roll_point_t){{a, b}, 0});
    ++scope_slow_roll_seq;
    scope_slow_roll_update_stats();
}

static void test_roll_damage(void) {
    current_render_job = UI_RENDER_SCOPE_FRAME;
    ui.mode = UI_MODE_SCOPE; ui.overlay = UI_OVERLAY_NONE;
    ui.chrome_visible = ui.softkeys_ms = 0;
    ui.scope_display = SCOPE_DISPLAY_YT;
    ui.scope_timebase = 21;
    scope_ch_enabled[0] = scope_ch_enabled[1] = ui.running = scope_frame_valid = 1;
    scope_hide_traces = scope_math_mode = scope_fft_src = 0;
    ui.scope_cursor_mode = SCOPE_CURSOR_TIME;
    scope_cursor_x[0] = 60; scope_cursor_x[1] = 200;
    scope_measure_visible = 1;
    scope_measure_mask[0] = scope_measure_mask[1] = scope_measure_bit(SCOPE_MEASURE_VPP);
    scope_slow_roll_count = scope_slow_roll_seq = 0;
    scope_painted.valid = 0;
    for (unsigned i = 0; i < SCOPE_SLOW_ROLL_MAX_POINTS + 27; ++i) {
        append_roll_snapshot_point(i % 31 ? 75 + i % 110 : 255, 170 - i % 85);
        if (i % 9 == 0 || i == SCOPE_SLOW_ROLL_MAX_POINTS - 1) {
            check_scope_pixels(i != 0);
        }
    }
    check_scope_pixels(1);
    check_scope_pixels(1); // Same displayed history and measurements, no LCD window.
    assert(scope_damage.x1 < scope_damage.x0);
    for (int offset = -57; offset <= 57; offset += 114) {
        scope_roll_display_offset = offset;
        check_scope_pixels(1);
        append_roll_snapshot_point(16, 225);
        check_scope_pixels(1);
    }
    ui.running = 0;
    check_scope_pixels(0); // HOLD replaces ROLL in the footer.
    ui.running = 1;
    check_scope_pixels(0);
    append_roll_snapshot_point(130, 125);
    ui_render_job(UI_RENDER_BATTERY); // Header-only updates preserve the last painted plot.
    check_scope_pixels(1);
    ui_render_job(UI_RENDER_LOCAL_CHANGE);
    check_scope_pixels(0);
    // A flat input still extends to the new point; it does not repaint the grid.
    ui.scope_timebase = SCOPE_TIMEBASE_COUNT - 1;
    scope_roll_display_offset = 0;
    scope_slow_roll_reset();
    append_roll_snapshot_point(128, 128);
    check_scope_pixels(0);
    append_roll_snapshot_point(128, 128);
    check_scope_pixels(1);
    assert(scope_damage.x0 == roll_x(0) && scope_damage.x1 == roll_x(1));
}

// Slow roll repaints only a damage rectangle. Since the trigger tag moves off
// the measurement pills, its place depends on the pill widths: when a value
// changes width (here CH2 goes to CLIP), the tag moves and the partial frame
// must still equal a full one.
static void test_roll_trigger_tag_follows_pills(void) {
    enum { FLAT_RAW = 10, POINTS = 168, TIMEBASE_ROLL = 21 };

    current_render_job = UI_RENDER_SCOPE_FRAME;
    ui.mode = UI_MODE_SCOPE; ui.overlay = UI_OVERLAY_NONE;
    ui.chrome_visible = ui.softkeys_ms = 0;
    scope_clear_menus();
    ui.scope_display = SCOPE_DISPLAY_YT;
    ui.scope_timebase = TIMEBASE_ROLL; // 500 ms/div, slow roll
    scope_ch_enabled[0] = scope_ch_enabled[1] = ui.running = scope_frame_valid = 1;
    scope_ch_pos[0] = scope_ch_pos[1] = 0;
    scope_hide_traces = scope_math_mode = scope_fft_src = 0;
    ui.scope_cursor_mode = 0;
    // Three pill rows per channel, so the trigger line lies in the pill band.
    scope_measure_visible = 1;
    scope_measure_mask[0] = scope_measure_mask[1] =
        (uint8_t)(scope_measure_bit(SCOPE_MEASURE_VPP) | scope_measure_bit(SCOPE_MEASURE_VMAX) |
                  scope_measure_bit(SCOPE_MEASURE_VMIN));
    scope_measure_hist_ready = 0;
    ui.scope_trigger_mode = SCOPE_TRIGGER_AUTO;
    ui.scope_trigger_source = 1; // CH1
    ui.scope_trigger_level = SCOPE_TRIGGER_RAW_MIN; // lowest line: the tag hits the CH2 pills
    scope_slow_roll_reset();
    scope_painted.valid = 0;
    for (unsigned i = 0; i < POINTS; ++i) {
        append_roll_snapshot_point(FLAT_RAW, FLAT_RAW);
    }
    check_scope_pixels(0); // first frame paints everything
    append_roll_snapshot_point(FLAT_RAW, FLAT_RAW);
    check_scope_pixels(1); // nothing but the new tail changes

    append_roll_snapshot_point(FLAT_RAW, 255); // CH2 Vpp and Vmax become "CLIP".
    assert(scope_levels[1].high_clip);
    ui_render_job(UI_RENDER_SCOPE_FRAME); // partial, or full if the fix falls back to one
    memcpy(previous_frame, frame_buffer, sizeof(previous_frame));
    lcd_render(ui_render_dispatch, 0); // reference: everything redrawn
    for (unsigned i = 0; i < LCD_WIDTH * LCD_HEIGHT; ++i) {
        if (previous_frame[i] != frame_buffer[i]) {
            fprintf(stderr, "Roll trigger tag stale at %u,%u: %x != %x\n",
                    i % LCD_WIDTH, i / LCD_WIDTH, previous_frame[i], frame_buffer[i]);
            break;
        }
    }
    assert(!memcmp(previous_frame, frame_buffer, sizeof(previous_frame)));
}

static void assert_measure_pill_rows(unsigned ch, unsigned top) {
    uint16_t fill = scope_tint(ch ? C_CH2 : C_CH1, D_PLOT);
    for (unsigned y = top; y < top + 17; ++y) {
        unsigned filled = 0;
        for (unsigned x = ch * (LCD_WIDTH / 2); x < (ch + 1) * (LCD_WIDTH / 2); ++x)
            filled += frame_buffer[y * LCD_WIDTH + x] == fill;
        assert(filled > 0);
    }
}

static void test_scope_measure_softkey_layout(void) {
    ui.mode = UI_MODE_SCOPE;
    ui.overlay = UI_OVERLAY_NONE;
    ui.chrome_visible = ui.softkeys_ms = 0;
    scope_clear_menus();
    scope_frame_valid = scope_measure_visible = scope_ch_enabled[0] = scope_ch_enabled[1] = 1;
    scope_measure_param = SCOPE_MEASURE_FREQ;
    scope_measure_mask[0] = scope_measure_bit(SCOPE_MEASURE_VRMS);
    scope_measure_mask[1] = 0;
    scope_toggle_measure_for_channel(0);
    scope_toggle_measure_for_channel(1);
    for (unsigned state = 0; state < 4; ++state) {
        ui.scope_measure_menu = state == 1;
        ui.softkeys_ms = state == 2 ? 100 : 0;
        render(UI_RENDER_SCOPE_FRAME);
        unsigned y = (state == 1 || state == 2) ? 177 : 198;
        assert_measure_pill_rows(0, y - 18); // Vrms stays above Freq.
        assert_measure_pill_rows(0, y);
        assert_measure_pill_rows(1, y);
    }
}

// MENU, then OK on the tool already running, must only close the menu: it
// used to restart the meter in AUTO with HOLD, REL and MIN/AVG/MAX cleared.
static void test_menu_back_to_same_tool_keeps_state(void) {
    ui.mode = UI_MODE_DMM;
    ui.dmm_mode = DMM_MODE_DIODE;
    dmm_hold_active = 1;
    ui.overlay = UI_OVERLAY_MODE_MENU;
    dmm_pause_for_menu_overlay();
    ui_open_mode_menu_item((uint8_t)UI_MODE_DMM);
    assert(ui.overlay == UI_OVERLAY_NONE && ui.mode == UI_MODE_DMM);
    assert(ui.dmm_mode == DMM_MODE_DIODE && dmm_hold_active);
}

// A held arrow repeats every 40-120 ms. In the meter that raced through the
// modes and re-commanded the meter IC each time; only a real press may step.
static void test_held_arrow_does_not_race_through_meter_modes(void) {
    ui.mode = UI_MODE_DMM;
    ui.overlay = UI_OVERLAY_NONE;
    ui.dmm_mode = DMM_MODE_DCV;
    ui_handle_horizontal_key(1, 1);
    ui_handle_vertical_key(-1, 1);
    assert(ui.dmm_mode == DMM_MODE_DCV);
    ui_handle_horizontal_key(1, 0);
    assert(ui.dmm_mode != DMM_MODE_DCV);
}

// Pixels of one colour in the status bar, and the rightmost column holding one.
static unsigned status_bar_pixels(uint16_t color, int16_t *rightmost) {
    unsigned count = 0;
    *rightmost = -1;
    for (uint16_t y = 0; y < DMM_STATUS_H; ++y) {
        for (uint16_t x = 0; x < LCD_WIDTH; ++x) {
            if (frame_buffer[(uint32_t)y * LCD_WIDTH + x] != color) continue;
            ++count;
            if ((int16_t)x > *rightmost) *rightmost = (int16_t)x;
        }
    }
    return count;
}

// A key row covers the scale bar, so the status bar carries V/div, timebase
// and RUN meanwhile, dropping values from the right before the icons.
static void test_scope_status_scale(void) {
    static const uint16_t widths[] = {33, 33, 29, 22};
    int16_t right;
    assert(ui_status_fit_count(widths, 4, 6, 200) == 4);
    assert(ui_status_fit_count(widths, 4, 6, 107) == 3);
    assert(ui_status_fit_count(widths, 4, 6, 106) == 2);
    assert(ui_status_fit_count(widths, 4, 6, 32) == 0);

    ui.mode = UI_MODE_SCOPE;
    ui.overlay = UI_OVERLAY_NONE;
    ui.chrome_visible = ui.softkeys_ms = 0;
    scope_clear_menus();
    scope_ch_enabled[0] = scope_ch_enabled[1] = 1;
    test_usb = test_charging = gen_running = 1;
    render(UI_RENDER_MODE_CONTENT);
    assert(!status_bar_pixels(C_CH1, &right) && !status_bar_pixels(C_CH2, &right));
    ui.scope_trigger_menu = 1;
    render(UI_RENDER_MODE_CONTENT);
    assert(status_bar_pixels(C_CH1, &right) && right < status_free_right);
    assert(status_bar_pixels(C_CH2, &right) && right < status_free_right);
    ui.scope_trigger_menu = 0;
    test_usb = test_charging = gen_running = 0;
}

static void setup_block_scope(void) {
    ui.mode = UI_MODE_SCOPE;
    ui.overlay = UI_OVERLAY_NONE;
    ui.chrome_visible = ui.softkeys_ms = 0;
    ui.scope_display = SCOPE_DISPLAY_YT;
    ui.scope_timebase = 12;
    ui.scope_afterglow = 0;
    scope_clear_menus();
    scope_ch_enabled[0] = scope_ch_enabled[1] = 1;
    scope_hide_traces = scope_math_mode = scope_fft_src = 0;
    ui.scope_cursor_mode = SCOPE_CURSOR_TIME;
    ui.scope_trigger_mode = SCOPE_TRIGGER_AUTO;
    scope_trigger_locked = 0;
    scope_measure_visible = 1;
    scope_measure_mask[0] = scope_measure_mask[1] = scope_measure_bit(SCOPE_MEASURE_VPP);
    scope_frame_valid = ui.running = 1;
    memset(scope_samples, 128, sizeof(scope_samples));
    scope_trace_invalidate();
    ui_render_job(UI_RENDER_MODE_CONTENT);
}

static void test_scope_readout_clock(void) {
    setup_block_scope();
    scope_measure_gate = MEAS_RECORD;
    scope_readouts.delay_ms = 0;
    scope_compute_stats();
    scope_refresh_readouts();
    const scope_readout_t *row = &scope_readouts.row[0][0];
    assert(scope_readouts.count[0] == 1 && row->measure == SCOPE_MEASURE_VPP);
    const char *value = row->value;
    char before[sizeof(row->value)];
    strcpy(before, value);
    scope_samples[1000] = 170;
    ++scope_frame_id;
    scope_compute_stats();
    assert(scope_readout_vpp(0) > 0); // Live measurements must not wait on the display.
    scope_elapse_readouts(249);
    scope_refresh_readouts();
    assert(!strcmp(value, before) && !scope_readouts.changed[0] && scope_readouts.pending);
    scope_elapse_readouts(1);
    scope_refresh_readouts();
    assert(strcmp(value, before) && scope_readouts.changed[0] && !scope_readouts.pending);
    scope_samples[1000] = 128;
    ++scope_frame_id;
    scope_compute_stats();
    ui.running = 0;
    scope_refresh_readouts();
    assert(!strcmp(value, before));
    scope_elapse_readouts(1000);
    assert(!scope_readouts.delay_ms);

    // Reuse a row for a different measurement inside the refresh interval.
    ui.running = 1;
    scope_refresh_readouts();
    scope_measure_mask[0] = scope_measure_bit(SCOPE_MEASURE_FREQ) | scope_measure_bit(SCOPE_MEASURE_FALL);
    scope_ch_enabled[1] = 0;
    scope_refresh_readouts();
    assert(scope_readouts.layout_changed && scope_readouts.count[0] == 2);
    assert(scope_readouts.count[1] == 0 && !scope_readouts.widest[1]);
    assert(row->measure == SCOPE_MEASURE_FREQ && row[1].measure == SCOPE_MEASURE_FALL);
    assert(row->width == scope_pill_width("Freq", row->value));
    assert(row[1].width == scope_pill_width("Fall", row[1].value));
    assert(scope_readouts.widest[0] == (row->width > row[1].width ? row->width : row[1].width));
    scope_refresh_readouts();
    assert(!scope_readouts.layout_changed && !scope_readouts.changed[0]);
}

static void test_block_damage(void) {
    setup_block_scope();
    scope_compute_stats();
    check_scope_pixels(0);
    assert(!check_scope_pixels(1));

    uint16_t center = scope_capture_window_start() + scope_visible_sample_count() / 2u;
    scope_samples[2u * center] += 15;
    scope_samples[2u * center + 1u] -= 15;
    ++scope_frame_id;
    unsigned width = check_scope_pixels(1);
    assert(width && width < 25);

    scope_samples[2u * center] = 255; // measurement pill changes to CLIP
    ++scope_frame_id;
    scope_compute_stats();
    assert(check_scope_pixels(1));
    assert(!check_scope_pixels(1));

    ui.running = 0; // SINGLE/HOLD must refresh the scale bar.
    check_scope_pixels(0);
}

static void test_fft_history_per_capture(void) {
    setup_block_scope();
    for (unsigned i = 0; i < SCOPE_SAMPLE_COUNT; ++i)
        scope_samples[2u * i] = ((i / 8u) & 1u) ? 180 : 80;
    scope_fft_src = 1;
    scope_fft_display = 0;
    ui_render_job(UI_RENDER_SCOPE_FRAME);
    unsigned peak = fft_result.peak;
    assert(fft_result.size >= scope_visible_sample_count() && fft_result.size <= FFT_ADC_MAX);
    assert(fft_result.peak_bin == fft_result.size / 16u);
    assert(fft_result.peak_label_hz == (uint32_t)(62500000.0f / scope_sample_interval_ns() + 0.5f));
    float ref = fft_history[peak];
    assert(ref > 0);
    scope_fft_display = 1;
    ui_render_job(UI_RENDER_SCOPE_FRAME);
    assert(fft_history[peak] == 0.25f * ref);
    memcpy(previous_frame, frame_buffer, sizeof(previous_frame));
    ui_render_job(UI_RENDER_SCOPE_FRAME);
    assert(fft_history[peak] == 0.25f * ref);
    assert(!memcmp(previous_frame, frame_buffer, sizeof(previous_frame)));
    ++scope_frame_id;
    scope_prepare_fft();
    assert(fft_history[peak] == 0.4375f * ref);

    ui.running = 0;
    ui_render_job(UI_RENDER_SCOPE_FRAME);
    assert(fft_history[peak] == 0.4375f * ref);
}

int main(void) {
    test_held_arrow_does_not_race_through_meter_modes();
    test_menu_back_to_same_tool_keeps_state();
    test_low_current_bar();
    test_gen_frequency_layout();
    test_dmm_damage();
    test_bar_ratios();
    test_status_snapshot();
    test_fw_update_error_overlay_times_out();
    test_no_manual_range_badge();
    test_dmm_softkeys();
    test_partial_headers();
    test_trigger_labels();
    test_trigger_line_position();
    test_scope_trace_columns();
    test_single_pixel_traces();
    test_dense_trace();
    test_roll_damage();
    test_roll_trigger_tag_follows_pills();
    test_scope_measure_softkey_layout();
    test_scope_status_scale();
    test_block_damage();
    test_scope_readout_clock();
    test_fft_history_per_capture();
    printf("UI rendering: bars, headers, trigger, roll pixel equivalence and dirty coverage passed (HW4=%d)\n", HW_TARGET_HW40);
    return 0;
}
