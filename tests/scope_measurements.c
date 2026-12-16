#define SCOPE_UI_SAFE_STUB 0
#include "../src/ui.c"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned math_lines;
static unsigned clipped_lines;
static int16_t clipped[4];
static int16_t math_first_y;
static int16_t math_last_y;
static unsigned arm_count;
static unsigned arms_at_read, panel_windows;
static unsigned configure_count;
static unsigned timer_starts;
static uint8_t configured_timer_roll;
static uint8_t configured_timebase;
static uint8_t configured_range[2];
static uint8_t configured_coupling[2];
static uint8_t capture_ready;
static uint8_t roll_snapshot_ready;
static unsigned flush_count;
static uint32_t test_cycles;
static const uint8_t *capture_input;
uint32_t board_wall_cycles(void) { return test_cycles; }

void scope_hw_arm(void) { ++arm_count; }
static char tx_meta[280], tx_ch2[620];
static unsigned tx_count;
static uint8_t cdc_connected = 1;
static usb_cdc_stream_t cdc_stream_state = USB_CDC_STREAM_READY;
uint8_t usb_cdc_is_configured(void) { return cdc_connected; }
usb_cdc_stream_t usb_cdc_stream_state(void) { return cdc_stream_state; }
void usb_cdc_send_bytes(const uint8_t *data, uint16_t len) {
    ++tx_count;
    if (tx_count == 1) {
        assert(len < sizeof(tx_meta) && !memcmp(data, "$SCOPE,", 7));
        memcpy(tx_meta, data, len);
        tx_meta[len] = 0;
    } else if (len >= 8 && !memcmp(data, "$WAVE,2,", 8)) {
        assert(len < sizeof(tx_ch2));
        memcpy(tx_ch2, data, len);
        tx_ch2[len] = 0;
    }
}

#if HW_TARGET_HW40
static unsigned pause_count;
#endif
void lcd_flush_pending(void) {
    assert(capture_ready && arm_count == arms_at_read);
    ++panel_windows;
    test_cycles += 900000u;
}
void lcd_defer_panel(uint8_t defer) { (void)defer; }
#if HW_TARGET_HW40
static uint8_t last_pause_ms;
uint32_t scope_hw4_wait_ms(uint8_t ms) {
    assert(capture_ready && arm_count == arms_at_read + 1);
    assert(ms != 0);
    ++pause_count;
    last_pause_ms = ms;
    test_cycles += ms * 240000u;
    return ms * 240000u;
}
#endif
void scope_hw_set_offsets(uint16_t dac0, uint16_t dac1) { (void)dac0; (void)dac1; }
void settings_note(const settings_state_t *settings) { (void)settings; }
void settings_flush(void) { ++flush_count; }
uint8_t scope_hw_enabled(void) { return 1; }
uint8_t scope_hw_ready(void) { return 1; }
uint8_t scope_hw_read_capture(uint8_t *dst, uint16_t len, uint8_t timebase) {
    (void)timebase;
    assert(len == SCOPE_SAMPLE_BYTES);
    if (!capture_ready) return 0;
    arms_at_read = arm_count;
    memcpy(dst, capture_input ? capture_input : scope_samples, len);
    return 1;
}
uint8_t scope_hw_capture_point(uint8_t sample[2], uint8_t timebase) {
    (void)sample; (void)timebase;
    return 0;
}
static scope_roll_point_t test_point = {{128,128},0};
uint8_t scope_hw_slow_take(scope_roll_point_t *point) {
    if (!roll_snapshot_ready) return 0;
    --roll_snapshot_ready;
    *point = test_point;
    return 1;
}
void scope_hw_slow_start(uint8_t timebase) { (void)timebase; ++timer_starts; }
void scope_hw_slow_stop(void) {}
void scope_hw_configure_channels(scope_sampling_t plan, uint8_t range0, uint8_t range1,
                                 uint8_t dc0, uint8_t dc1, uint16_t dac0, uint16_t dac1, uint8_t timer_roll) {
    configured_timer_roll = timer_roll;
    (void)dac0; (void)dac1;
    ++configure_count;
    configured_timebase = plan.timebase;
    configured_range[0] = range0;
    configured_range[1] = range1;
    configured_coupling[0] = dc0;
    configured_coupling[1] = dc1;
}

void compute_fft_bin(const float *input_real, uint16_t count, uint8_t window_type, uint16_t bin,
                     float *out_magnitude, float *out_phase_rad) {
    (void)input_real; (void)window_type; (void)bin;
    assert(count >= 2 && count <= FFT_SIZE);
    *out_magnitude = 1.0f;
    *out_phase_rad = 0.0f;
}

uint8_t lcd_collecting(void) { return 0; }
void lcd_mark_dirty(uint16_t x, uint16_t y, uint16_t w, uint16_t h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_pixel(int16_t x, int16_t y, uint16_t color) { (void)x; (void)y; (void)color; }
void lcd_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
    (void)x; (void)y; (void)w; (void)h; (void)color;
}
void lcd_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color) {
    if (color == 0xabcd) {
        ++clipped_lines;
        clipped[0] = x0; clipped[1] = y0; clipped[2] = x1; clipped[3] = y1;
    }
    (void)x0; (void)x1;
    if (color == RGB565(255, 0, 255)) {
        if (!math_lines) math_first_y = y0;
        math_last_y = y1;
        ++math_lines;
        assert(y0 >= 26 && y0 <= 173 && y1 >= 26 && y1 <= 173);
    }
}

void lcd_text(uint16_t x, uint16_t y, const char *text, uint16_t fg, uint16_t bg, uint8_t scale) {
    (void)x; (void)y; (void)text; (void)fg; (void)bg; (void)scale;
}

static void setup(void) {
    ui.mode = UI_MODE_SCOPE;
    ui.running = 1;
    scope_clear_hold_zoom();
    scope_trigger_target_valid = 0;
    ui.scope_display = SCOPE_DISPLAY_YT;
    ui.scope_timebase = 11;
    ui.active_ch = 1;
    ui.scope_trigger_source = 1;
    ui.scope_trigger_edge = 0;
    ui.scope_trigger_level = 128;
    ui.scope_trigger_mode = SCOPE_TRIGGER_AUTO;
    scope_frame_valid = 1;
    scope_frame_id = 0;
    scope_frame_age_ms = 0;
    scope_auto_zero_active = 0;
    scope_auto_cancel();
    scope_trigger_locked = 0;
    scope_h_pos = 0;
    scope_measure_hist_ready = 0;
    scope_measure_hist_pos = 0;
    scope_gate_known = 0;
    scope_measure_visible = 1;
    scope_measure_gate = MEAS_RECORD;
    scope_slow_roll_reset();
    scope_measure_mask[0] = scope_measure_mask[1] = scope_measure_bit(SCOPE_MEASURE_VPP);
    scope_stream_active = 0;
    scope_slow_roll_count = 0;
    scope_roll_display_offset = 0;
    for (uint8_t ch = 0; ch < 2; ++ch) {
        scope_ch_enabled[ch] = 1;
        scope_probe_x10[ch] = 0;
        scope_vdiv_ch[ch] = 5;
        scope_coupling_dc[ch] = 1;
        scope_zero_offset[ch] = 0;
        scope_ch_pos[ch] = 0;
    }
    math_lines = arm_count = configure_count = 0;
#if HW_TARGET_HW40
    pause_count = 0;
    last_pause_ms = 0;
#endif
    capture_ready = 0;
    roll_snapshot_ready = 0;
    capture_input = NULL;
    test_cycles = 0;
    scope_auto_sweep = SWEEP_IDLE;
}

static void fill_square(uint16_t period, uint16_t high_samples, uint8_t low, uint8_t high) {
    for (uint16_t i = 0; i < SCOPE_SAMPLE_COUNT; ++i) {
        scope_samples[i * 2u] = i % period < high_samples ? high : low;
        scope_samples[i * 2u + 1u] = 128;
    }
}

static void test_hardware_timing(void) {
    setup();
    for (uint8_t tb = 0; tb < SCOPE_TIMEBASE_COUNT; ++tb) {
        ui.scope_timebase = tb;
        assert(scope_slow_roll_active() == (scope_timebase_unit_ns[tb] >=
                                            (HW_TARGET_HW40 ? 10000000u : 5000000u)));
        uint32_t tick = HW_TARGET_HW40 ? 20u : 25u;
        uint8_t dense = !HW_TARGET_HW40 && tb >= 15u && tb <= 17u;
        uint32_t span = (dense ? 209715200u : 52428800u) / scope_timebase_unit_ns[tb];
        uint8_t bridge = !HW_TARGET_HW40 && tb == 14u;
        if (bridge) span = 461u;
        if (span > 0x100000u) span = 0x100000u;
        uint32_t expected = scope_slow_roll_active() ?
            (scope_timebase_unit_ns[tb] * 2u + 2u) / 5u :
            (tick * 0x100000u + span / 2u) / span;
        assert(scope_sample_period_ns() == expected);
        uint64_t screen_ns = (uint64_t)scope_timebase_unit_ns[tb] * 120u;
        uint64_t visible = (screen_ns + expected / 2u) / expected;
        if (visible < 2u) visible = 2u;
        if (!dense && !bridge && visible > 300u) visible = 300u;
        if (dense) assert(visible > 940u && visible < 980u);
        assert(scope_visible_sample_count() == visible);
        if (scope_slow_roll_active()) assert(scope_visible_sample_count() == 300u);
    }
    ui.scope_timebase = 0;
    assert(scope_sample_period_ns() == (HW_TARGET_HW40 ? 20u : 25u));
    assert(scope_visible_sample_count() == (HW_TARGET_HW40 ? 30u : 24u));
    ui.scope_timebase = 4;
    assert(scope_sample_period_ns() == (HW_TARGET_HW40 ? 40u : 50u));
    assert(scope_visible_sample_count() == (HW_TARGET_HW40 ? 300u : 240u));
    ui.scope_timebase = 5;
    assert(scope_sample_period_ns() == (HW_TARGET_HW40 ? 80u : 100u));
    ui.scope_timebase = 17;
    assert(scope_sample_period_ns() == (HW_TARGET_HW40 ? 806597u : 252062u));
    assert(scope_visible_sample_count() == (HW_TARGET_HW40 ? 298u : 952u));
#if !HW_TARGET_HW40
    assert(scope_hw_span_for_unit_ns(100000u) > scope_hw_span_for_unit_ns(200000u));
    assert(scope_hw_span_for_unit_ns(200000u) > scope_hw_span_for_unit_ns(500000u));
    ui.scope_timebase = 14;
    assert(scope_visible_sample_count() == 422u);
    uint8_t saved_tick = fpga_adc_tick_ns;
    fpga_adc_tick_ns = 20u;
    assert(scope_visible_sample_count() == 528u);
    fpga_adc_tick_ns = saved_tick;
#endif
#if HW_TARGET_HW40
    // Last HW4 block span, followed by the first two timer timebases.
    ui.scope_timebase = 18;
    assert(scope_sample_period_ns() == 2097152u);
    assert(scope_visible_sample_count() == 286u);
    ui.scope_timebase = 19;
    assert(scope_sample_period_ns() == 4000000u);
    assert(scope_visible_sample_count() == 300u);
    ui.scope_timebase = 20;
    assert(scope_sample_period_ns() == 8000000u);
    assert(scope_visible_sample_count() == 300u);
#endif
}

static void test_frequency(void) {
    setup();
    ui.scope_timebase = 3;
    fill_square(2, 1, 96, 160);
    assert(scope_estimate_freq_hz_window(0, 0, SCOPE_SAMPLE_COUNT, 96, 160) == (HW_TARGET_HW40 ? 25000000u : 20000000u));
    fill_square(5, 2, 96, 160);
    assert(scope_estimate_freq_hz_window(0, 2, 2046, 96, 160) == (HW_TARGET_HW40 ? 10000000u : 8000000u));
    assert(scope_estimate_freq_hz_window(0, 0, 2, 96, 160) == 0);
    for (uint8_t tb = 4; tb < SCOPE_TIMEBASE_COUNT; ++tb) {
        ui.scope_timebase = tb;
        fill_square(25, 12, 96, 160);
        uint64_t period = 25ull * scope_sample_period_ns();
        float expected = 1e9f / (float)period;
        assert(scope_estimate_freq_hz_window(0, 2, 2046, 96, 160) == expected);
    }
    ui.scope_timebase = 19;
    assert(scope_estimate_freq_hz_window(0, 2, 2046, 96, 160) ==
           1e9f / (25.0f * scope_sample_period_ns()));
#if HW_TARGET_HW40
    // A 1 Hz square wave at 200MS spans five divisions of real time.
    ui.scope_timebase = 20;
    scope_slow_roll_count = SCOPE_SLOW_ROLL_MAX_POINTS;
    for (unsigned i = 0; i < scope_slow_roll_count; ++i)
        scope_slow_roll_raw[0][i] = i % 125 < 62 ? 160 : 96;
    scope_slow_roll_update_stats();
    float hz = scope_filtered_freq_hz(0);
    assert(hz > 0.99f && hz < 1.01f);
    assert(scope_visible_sample_count() * 5u / 12u == 125u);
#endif
    ui.scope_timebase = 15;
    // CH2 rings at the midpoint on the way down; CH1 and the real period are unchanged.
    for (unsigned i = 0; i < SCOPE_SAMPLE_COUNT; ++i) {
        unsigned phase = i % 92u;
        scope_samples[2*i] = phase < 46 ? 184 : 128;
        scope_samples[2*i+1] = phase >= 40 && phase < 52 ?
                              (phase & 1u ? 158 : 154) : scope_samples[2*i];
    }
    float expected = 1e9f / (92.0f * scope_sample_period_ns());
    for (uint8_t ch = 0; ch < 2; ++ch)
        assert((uint32_t)(scope_estimate_freq_hz_window(ch, 2, 2046, 128, 184) + 0.5f) == (uint32_t)(expected + 0.5f));
}

static void test_mean(void) {
    setup();
    ui.running = 1;
    fill_square(256, 64, 128, 192);
    scope_compute_stats();
    assert(scope_filtered_mean_mv(0) == 602);
    char value[12];
    scope_measure_value_for(value, 0, SCOPE_MEASURE_VAVG);
    assert(strcmp(value, "0.602V") == 0);
    fill_square(256, 64, 128, 255);
    scope_compute_stats();
    scope_measure_value_for(value, 0, SCOPE_MEASURE_VAVG);
    assert(strcmp(value, "CLIP") == 0);
    scope_measure_value_for(value, 0, SCOPE_MEASURE_VMIN);
    assert(strcmp(value, "CLIP") != 0);
    for (uint8_t ch = 0; ch < 2; ++ch) {
        for (uint8_t range = 0; range < SCOPE_VDIV_COUNT; ++range) {
            scope_vdiv_ch[ch] = range;
            for (uint8_t probe = 0; probe < 2; ++probe) {
                scope_probe_x10[ch] = probe;
                for (uint16_t count = 1; count <= SCOPE_SAMPLE_COUNT; count *= 2) {
                    for (uint16_t raw = 0; raw <= 255; raw += 17) {
                        assert(scope_sample_mean_mv(ch, (uint32_t)raw * count, count) ==
                               scope_raw_delta_mv(ch, (uint8_t)raw));
                    }
                }
            }
        }
    }
    setup();
    fill_square(20, 10, 128, 128);
    scope_compute_stats();
    fill_square(20, 10, 129, 129);
    scope_compute_stats();
    assert(scope_filtered_mean_mv(0) < scope_mean_mv[0]);
    assert(scope_filtered_mean_mv(1) == 0);
    fill_square(20, 10, 160, 160);
    scope_compute_stats();
    assert(scope_filtered_mean_mv(0) == scope_mean_mv[0]);
    ui.scope_timebase = 17;
    assert(scope_filtered_mean_mv(0) == scope_mean_mv[0]);
    assert(scope_filtered_mean_mv(1) == 0);
    scope_measure_hist_ready = 0;
    scope_slow_roll_count = 100;
    for (uint16_t i = 0; i < 100; ++i) {
        scope_slow_roll_raw[0][i] = i < 25 ? 192 : 128;
        scope_slow_roll_raw[1][i] = i < 25 ? 64 : 128;
    }
    scope_slow_roll_update_stats();
    assert(scope_filtered_mean_mv(0) == 603);
    assert(scope_filtered_mean_mv(1) == -603);
    scope_ch_enabled[1] = 0;
    scope_slow_roll_update_stats();
    assert(scope_filtered_mean_mv(1) == 0);
}

static void test_optional_frequency(void) {
    setup();
    ui.scope_timebase = 15;
    scope_measure_visible = 0;
    scope_ch_enabled[1] = 0;
    fill_square(256, 64, 96, 160);
    scope_compute_stats();
    assert(!scope_freq_window.known && scope_min_raw[1] == 128 && scope_max_raw[1] == 128 &&
           scope_avg_raw[1] == 128 && !scope_levels[1].count && !scope_levels[1].mean_square);
    float expected = scope_estimate_freq_hz_window(0, SCOPE_CAPTURE_GUARD, SCOPE_CAPTURE_VALID_END,
                                                   scope_min_raw[0], scope_max_raw[0]);
    assert(expected > 0 && scope_filtered_freq_hz(0) == expected && scope_freq_window.known == 1);
    assert(!scope_filtered_freq_hz(1));
    ui.running = 0;
    scope_compute_stats();
    char value[12];
    scope_measure_value_for(value, 0, SCOPE_MEASURE_DUTY);
    assert(scope_filtered_freq_hz(0) == expected);
    ui.running = 1;
    scope_measure_visible = 1;
    scope_measure_mask[0] = scope_measure_bit(SCOPE_MEASURE_FREQ);
    scope_compute_stats();
    assert(scope_freq_window.known == 1 && scope_filtered_freq_hz(0) == expected);
}

static void test_stream_flow(void) {
    setup();
    cdc_connected = 0;
    tx_count = 0;
    scope_stream_telemetry(500);
    assert(!tx_count && !scope_stream_active);
    cdc_connected = 1;
    cdc_stream_state = USB_CDC_STREAM_PROBE;
    scope_compute_stats();
    scope_stream_telemetry(80);
    assert(tx_count == 1 && !scope_stream_active);
    cdc_stream_state = USB_CDC_STREAM_BLOCKED;
    tx_count = 0;
    for (unsigned i = 0; i < 10; ++i) scope_stream_telemetry(80);
    assert(!tx_count && !scope_stream_active);
    cdc_stream_state = USB_CDC_STREAM_READY;
    scope_stream_telemetry(1);
    assert(tx_count == 3 && scope_stream_active && strlen(tx_ch2) == 610);
    cdc_stream_state = USB_CDC_STREAM_BLOCKED;
    tx_count = 0;
    scope_stream_telemetry(100);
    assert(!tx_count && scope_stream_active);
    scope_stream_telemetry(200);
    assert(!tx_count && !scope_stream_active);
    cdc_connected = 0;
    scope_stream_telemetry(0);
    cdc_connected = 1;
    cdc_stream_state = USB_CDC_STREAM_READY;
}

static void test_math(void) {
    setup();
    scope_math_mode = 1;
    scope_math_op = 1;
    scope_vdiv_ch[1] = 6;
    for (uint16_t i = 0; i < SCOPE_SAMPLE_COUNT; ++i) {
        scope_samples[i * 2u] = 160;
        scope_samples[i * 2u + 1u] = 144;
    }
    assert(scope_raw_delta_mv(0, 160) == scope_raw_delta_mv(1, 144));
    // Deliberately wrong/clipped cached pixels must not affect the math result.
    scope_trace_cache[0].valid = scope_trace_cache[1].valid = 0;
    ui_draw_math_waveform(10, 25, 300, 150);
    assert(math_lines && math_first_y == 100 && math_last_y == 100);
    math_lines = 0;
    scope_math_op = 0;
    ui_draw_math_waveform(10, 25, 300, 150);
    assert(math_lines && math_first_y == 55 && math_last_y == 55);
    math_lines = 0;
    scope_math_op = 2;
    scope_probe_x10[1] = 1;
    ui_draw_math_waveform(10, 25, 300, 150);
    assert(math_lines && math_first_y == 90 && math_last_y == 90);
    math_lines = 0;
    scope_ch_enabled[1] = 0;
    ui_draw_math_waveform(10, 25, 300, 150);
    assert(math_lines == 0);
    scope_ch_enabled[1] = 1;
    scope_probe_x10[1] = 0;
    scope_math_op = 1;
    ui.scope_timebase = 21;
    scope_slow_roll_count = 20;
    for (uint16_t i = 0; i < 20; ++i) {
        scope_slow_roll_raw[0][i] = 160;
        scope_slow_roll_raw[1][i] = 144;
    }
    ui_draw_math_waveform(10, 25, 300, 150);
    assert(math_lines == 19 && math_first_y == 100 && math_last_y == 100);
}

static void test_bode_limits(void) {
    setup();
    scope_fft_src = 4;
    for (uint32_t value = 0; value <= 9999; ++value) {
        uint8_t clamped = bode_clamp_steps(value);
        assert(clamped >= SETTINGS_BODE_MIN_STEPS && clamped <= BODE_MAX_STEPS);
        if (value >= SETTINGS_BODE_MIN_STEPS && value <= BODE_MAX_STEPS) assert(clamped == value);
    }
    for (uint16_t value = 0; value <= 255; ++value) {
        bode_steps = (uint8_t)value;
        bode_is_sweeping = 0;
        ui_draw_bode(10, 25, 300, 150);
        bode_is_sweeping = 1;
        bode_current_step = 254;
        ui_draw_bode(10, 25, 300, 150);
    }
    bode_is_sweeping = 0;
    // Bode steps must never select a roll timebase, which leaves scope_samples stale.
    for (uint32_t freq = 10; freq <= SETTINGS_SIGGEN_MAX_FREQ_HZ; freq += freq < 1000 ? 1u : 997u) {
        assert(bode_auto_timebase(freq) < SCOPE_SLOW_ROLL_TIMEBASE_START);
    }
    assert(bode_auto_timebase(10) == (HW_TARGET_HW40 ? 18 : 17) && bode_auto_timebase(13) == 17);
    bode_step_freq_hz = 10;
    ui.scope_timebase = 17;
    assert(bode_measure_step(0));
    ui.scope_timebase = SCOPE_SLOW_ROLL_TIMEBASE_START;
    assert(!bode_measure_step(0));
}

static void auto_assert_applied(void) {
    assert(configured_timebase == ui.scope_timebase);
    assert(configured_range[0] == scope_vdiv_ch[0]);
    assert(configured_range[1] == scope_vdiv_ch[1]);
    assert(ui.scope_vdiv == scope_vdiv_ch[ui.active_ch == 2u ? 1u : 0u]);
}

static void auto_fill_channel(uint8_t ch, uint16_t period, uint8_t low, uint8_t high) {
    for (uint16_t i = 0; i < SCOPE_SAMPLE_COUNT; ++i) {
        scope_samples[i * 2u + ch] = i % period < period / 2u ? high : low;
    }
}

static void auto_frame(void) {
    ++scope_frame_id;
    scope_frame_valid = 1;
    scope_compute_stats();
    if (!scope_auto_time_service()) {
        scope_auto_channel_service();
    }
    auto_assert_applied();
}

static unsigned auto_finish(void) {
    unsigned frames = 0;
    while ((scope_auto_time_active || scope_auto_channel_mask) && frames < 40u) {
        auto_frame();
        ++frames;
    }
    assert(!scope_auto_time_active && !scope_auto_channel_mask);
    return frames;
}

static void test_auto_noise_and_no_signal(void) {
    setup();
    scope_vdiv_ch[1] = 0;
    scope_auto_setup_request(3);
    assert(scope_vdiv_ch[0] == 1 && scope_vdiv_ch[1] == 1);
    assert(ui.scope_timebase == 0 && !scope_frame_valid);
    auto_fill_channel(0, 2, 125, 131);
    auto_fill_channel(1, 2, 124, 132);
    assert(auto_finish() == SCOPE_AUTO_TIMEBASE_MAX + 1u + SCOPE_AUTO_STABLE_FRAMES);
    assert(ui.scope_timebase == SCOPE_AUTO_TIMEBASE_MAX);
    assert(scope_vdiv_ch[0] == 1 && scope_vdiv_ch[1] == 1);

    setup();
    scope_vdiv_ch[0] = 8;
    scope_auto_setup_request(3);
    auto_fill_channel(0, 2, 128, 128);
    auto_fill_channel(1, 2, 128, 128);
    auto_finish();
    assert(scope_vdiv_ch[0] == 1 && scope_vdiv_ch[1] == 1);
    assert(ui.scope_timebase == SCOPE_AUTO_TIMEBASE_MAX);
}

static void test_auto_range_boundary_and_budget(void) {
    setup();
    scope_vdiv_ch[0] = 0;
    scope_auto_channel_request(1);
    assert(scope_vdiv_ch[0] == 1);
    unsigned frames = 0;
    while (scope_auto_channel_mask && frames < 20u) {
        // The old bidirectional rule oscillated between these two gain steps.
        uint8_t pp = configured_range[0] == 1u ? 71u : 178u;
        auto_fill_channel(0, 50, (uint8_t)(128u - pp / 2u), (uint8_t)(128u + (pp + 1u) / 2u));
        auto_fill_channel(1, 2, 128, 128);
        auto_frame();
        ++frames;
    }
    assert(frames == SCOPE_AUTO_STABLE_FRAMES && !scope_auto_channel_mask);
    assert(scope_vdiv_ch[0] == 1 && configure_count == 1);

    setup();
    scope_auto_channel_request(1);
    scope_auto_channel_steps_left[0] = 1;
    auto_fill_channel(0, 50, 28, 228);
    auto_fill_channel(1, 2, 128, 128);
    auto_frame();
    assert(scope_vdiv_ch[0] == 2 && !scope_auto_channel_steps_left[0]);
    unsigned configs = configure_count;
    auto_finish();
    assert(scope_vdiv_ch[0] == 2 && configure_count == configs);
    auto_assert_applied();

    setup();
    scope_auto_channel_request(1);
    scope_vdiv_ch[0] = 0;
    scope_apply_settings();
    auto_fill_channel(0, 50, 39, 217);
    auto_frame();
    assert(scope_vdiv_ch[0] == 1);
    auto_fill_channel(0, 50, 93, 164);
    auto_finish();
    assert(scope_vdiv_ch[0] == 1);
}

static void test_auto_channel_progress(void) {
    setup();
    scope_auto_channel_request(3);
    auto_fill_channel(0, 2, 125, 131);
    auto_fill_channel(1, 2, 255, 255);
    auto_frame();
    assert(scope_auto_channel_stable_count[0] == 1 && scope_auto_channel_mask == 3);
    scope_auto_channel_service();
    assert(scope_auto_channel_stable_count[0] == 1 && scope_auto_channel_mask == 3);
    auto_frame();
    assert(scope_auto_channel_mask == 2 && scope_vdiv_ch[0] == 1);
    auto_fill_channel(0, 50, 28, 228);
    auto_finish();
    assert(scope_vdiv_ch[0] == 1 && scope_vdiv_ch[1] == 8);

    setup();
    scope_frame_id = UINT16_MAX;
    scope_auto_channel_request(1);
    auto_fill_channel(0, 2, 128, 128);
    auto_fill_channel(1, 2, 128, 128);
    auto_frame();
    assert(scope_frame_id == 0 && scope_auto_channel_stable_count[0] == 1);
    auto_frame();
    assert(!scope_auto_channel_mask);
}

static void test_auto_selected_and_disabled(void) {
    setup();
    ui.active_ch = 2;
    scope_auto_channel_request(2);
    assert(!scope_auto_time_active && ui.scope_timebase == 11);
    assert(scope_vdiv_ch[0] == 5 && scope_vdiv_ch[1] == 1);
    auto_fill_channel(0, 2, 255, 255);
    auto_fill_channel(1, 2, 124, 132);
    assert(auto_finish() == SCOPE_AUTO_STABLE_FRAMES);
    assert(scope_vdiv_ch[0] == 5 && scope_vdiv_ch[1] == 1);

    setup();
    scope_ch_enabled[0] = 0;
    scope_ch_pos[0] = 21;
    scope_auto_setup_request(3);
    assert(scope_auto_time_mask == 2 && ui.scope_trigger_source == 2);
    assert(!scope_ch_enabled[0] && scope_vdiv_ch[0] == 5 && scope_ch_pos[0] == 21);
    auto_fill_channel(0, 2, 255, 255);
    auto_fill_channel(1, 2, 128, 128);
    auto_finish();
    assert(!scope_ch_enabled[0] && scope_vdiv_ch[0] == 5);

    setup();
    scope_ch_enabled[1] = 0;
    scope_auto_channel_request(2);
    assert(!scope_ch_enabled[1] && scope_vdiv_ch[1] == 5);
    assert(!scope_auto_channel_mask && !scope_auto_time_active && !configure_count);
    scope_ch_enabled[0] = 0;
    scope_auto_setup_request(3);
    assert(!scope_auto_time_active && !configure_count);

    setup();
    scope_coupling_dc[1] = 0;
    scope_probe_x10[1] = 1;
    scope_auto_channel_request(3);
    auto_fill_channel(0, 2, 128, 128);
    auto_fill_channel(1, 2, 128, 128);
    auto_frame();
    scope_ch_enabled[1] = 0;
    auto_finish();
    assert(!scope_ch_enabled[1] && !scope_coupling_dc[1] && scope_probe_x10[1]);
    assert(!configured_coupling[1]);
}

static void test_auto_single_channel_centering(void) {
    for (uint8_t ch = 0; ch < 2; ++ch) {
        setup();
        ui.chrome_visible = 0;
        uint8_t other = ch ^ 1u;
        scope_ch_enabled[other] = 0;
        scope_ch_pos[other] = 21;
        scope_auto_setup_request(3);
        assert(scope_channel_base_center_for(ch) + scope_ch_pos[ch] == scope_visible_grid_mid_y());

        // A DC offset must not shift the zero marker away from the centre.
        auto_fill_channel(ch, 80, 142, 160);
        auto_fill_channel(other, 2, 128, 128);
        auto_finish();
        assert(scope_channel_base_center_for(ch) + scope_ch_pos[ch] == scope_visible_grid_mid_y());
        assert(ui.scope_trigger_source == ch + 1u && ui.scope_trigger_level == 151u);
        assert(!scope_ch_enabled[other] && scope_ch_pos[other] == 21);

        scope_ch_pos[ch] = 0;
        scope_auto_channel_request((uint8_t)(1u << ch));
        auto_finish();
        assert(scope_channel_base_center_for(ch) + scope_ch_pos[ch] == scope_visible_grid_mid_y());
    }
}

static void test_auto_grid_fit(void) {
    for (uint8_t ch = 0; ch < 2; ++ch) {
        for (int sign = -1; sign <= 1; sign += 2) {
            setup();
            ui.chrome_visible = 0;
            scope_ch_enabled[ch ^ 1u] = 0;
            scope_auto_setup_request(3);
            // 4.22 V is in the ADC range at 1 V/div but outside the centered graticule.
            for (int i = 0; (scope_auto_time_active || scope_auto_channel_mask) && i < 40; ++i) {
                int code = scope_vdiv_ch[ch] < 5 ? 127 : scope_vdiv_ch[ch] == 5 ? 112 : 56;
                uint8_t level = (uint8_t)(128 + sign * code);
                auto_fill_channel(ch, 2, level, level);
                auto_frame();
            }
            assert(!scope_auto_time_active && !scope_auto_channel_mask);
            assert(scope_vdiv_ch[ch] == 6 && scope_vdiv_ch[ch ^ 1u] == 5);
            int16_t center = scope_channel_center(scope_channel_base_center_for(ch), ch);
            assert(center == scope_visible_grid_mid_y());
            int16_t y = scope_scaled_sample_y(ch, scope_min_raw[ch], center, PLOT_H, 0, 255);
            assert(y > PLOT_Y && y < PLOT_Y + PLOT_H - 1);
        }
    }
}

static void test_trigger_voltage_ranges(void) {
    for (uint8_t ch = 0; ch < 2; ++ch) {
        for (int sign = -1; sign <= 1; sign += 2) {
            setup();
            ui.running = 1;
            ui.scope_trigger_source = ch + 1;
            ui.active_ch = 2u - ch;
            ui.scope_trigger_level = (uint8_t)(128 + sign * 27);
            scope_set_channel_vdiv(ch ^ 1u, 6);
            assert(ui.scope_trigger_level == 128 + sign * 27);
            scope_set_channel_vdiv(ch, 6);
            assert(scope_trigger_tenths(ch) == sign * 10);
            scope_set_channel_vdiv(ch, 0);
            assert(ui.scope_trigger_level == (sign > 0 ? SCOPE_TRIGGER_RAW_MAX : SCOPE_TRIGGER_RAW_MIN));
            scope_set_channel_vdiv(ch, 5);
            assert(ui.scope_trigger_level == 128 + sign * 27);
            scope_adjust_trigger_level(sign);
            scope_set_channel_vdiv(ch, 4);
            assert(scope_trigger_tenths(ch) == sign * 11);
            scope_set_channel_vdiv(ch, 5);
            assert(scope_trigger_tenths(ch) == sign * 11);
        }
    }
}

static void test_auto_weak_signal_and_source(void) {
    setup();
    scope_vdiv_ch[0] = 8;
    scope_auto_setup_request(1);
    auto_fill_channel(0, 50, 122, 134);
    auto_fill_channel(1, 2, 128, 128);
    auto_frame();
    assert(!scope_auto_time_active && ui.scope_timebase == 1);
    auto_finish();
    assert(scope_vdiv_ch[0] == 1 && scope_vdiv_ch[1] == 5);

    setup();
    scope_auto_setup_request(3);
    auto_fill_channel(0, 2, 128, 128);
    auto_fill_channel(1, 50, 122, 134);
    auto_frame();
    assert(!scope_auto_time_active && ui.scope_timebase == 1 && ui.scope_trigger_source == 2);
    auto_finish();
}

static void test_auto_clipped(void) {
    setup();
    scope_auto_setup_request(3);
    assert(scope_coupling_dc[0] == 1 && scope_coupling_dc[1] == 1);
    auto_fill_channel(0, 2, 255, 255);
    auto_fill_channel(1, 2, 0, 0);
    auto_frame();
    assert(ui.scope_timebase == 0 && scope_auto_time_steps_left == SCOPE_AUTO_TIMEBASE_MAX);
    assert(scope_vdiv_ch[0] == 2 && scope_vdiv_ch[1] == 2);
    assert(scope_auto_time_active && !scope_frame_valid && arm_count == 2);
    assert(configure_count == 2 && configured_timebase == 0);
    assert(configured_range[0] == 2 && configured_range[1] == 2);
    assert(configured_coupling[0] == 1 && configured_coupling[1] == 1);
    auto_fill_channel(0, 50, 100, 150);
    auto_fill_channel(1, 50, 100, 150);
    auto_frame();
    assert(ui.scope_timebase == 1 && !scope_auto_time_active);
    assert(scope_auto_channel_mask == 3);
    auto_finish();

    setup();
    scope_auto_setup_request(1);
    auto_fill_channel(0, 2, 255, 255);
    auto_fill_channel(1, 2, 255, 255);
    assert(auto_finish() <= SCOPE_AUTO_TIMEBASE_MAX + SCOPE_VDIV_COUNT + SCOPE_AUTO_STABLE_FRAMES);
    assert(scope_vdiv_ch[0] == 8 && scope_vdiv_ch[1] == 5);
    assert(ui.scope_timebase == SCOPE_AUTO_TIMEBASE_MAX);
}

static uint8_t test_poll_frame(void) {
    uint8_t later;
    uint8_t got = scope_poll_frame(&later);
    if (later) scope_hw_arm();
    return got;
}

static void test_free_trigger(void) {
    setup();
    ui.scope_trigger_mode = SCOPE_TRIGGER_FREE;
    ui.running = 1;
    assert(!test_poll_frame());
    capture_ready = 1;
    memset(scope_samples, 128, sizeof(scope_samples));
    assert(test_poll_frame() && scope_frame_id == 1 && !scope_trigger_locked);
    fill_square(50, 25, 100, 150);
    assert(test_poll_frame() && scope_frame_id == 2 && !scope_trigger_locked && !scope_trigger_offset);
    assert(ui.running && scope_auto_sweep == SWEEP_IDLE);
    ui.scope_timebase = SCOPE_SLOW_ROLL_TIMEBASE_START;
    roll_snapshot_ready = 1;
    assert(test_poll_frame() && scope_frame_id == 3 && !scope_trigger_locked);
    scope_roll_trigger_pending = 1;
    roll_snapshot_ready = 1;
    assert(test_poll_frame() && !scope_roll_trigger_pending && !scope_roll_display_offset && ui.running);
    ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
    roll_snapshot_ready = 1;
    assert(!test_poll_frame() && scope_frame_id == 4);
}

static void test_scope_measure_gates(void) {
    setup();
    ui.running = 1;
    scope_measure_mask[0] = scope_measure_bit(SCOPE_MEASURE_DUTY) | scope_measure_bit(SCOPE_MEASURE_RISE);
    fill_square(40, 10, 100, 160);
    scope_compute_stats();
    const scope_edges_t *e = &scope_record_edges[0];
    assert(e->period == 40 && e->high == 10 && e->low == 30 && e->duty == 25);
    assert(!e->rise && !e->fall);
    char value[12];
    scope_measure_value_for(value, 0, SCOPE_MEASURE_DUTY);
    assert(!strcmp(value, "25.0%"));
    scope_measure_value_for(value, 0, SCOPE_MEASURE_RISE);
    assert(!strcmp(value, "--"));
    float slopes[] = {0, 5, 10, 50, 90, 95, 100, 95, 90, 50, 10, 5, 0};
    scope_levels_t levels = {.min=0,.max=100,.count=13};
    scope_edges_t edge = scope_edges((scope_signal_t){.roll=slopes, .count=13}, &levels, 1);
    assert(edge.rise == 2 && edge.fall == 2);
    float pulse[] = {100, 0, 0, 0, 100, 0};
    levels.count = 6;
    edge = scope_edges((scope_signal_t){.roll=pulse, .count=6}, &levels, 0);
    assert(edge.period == 4 && edge.duty == 25 && edge.high == 1 && edge.low == 3);
    pulse[2] = SCOPE_NO_SAMPLE;
    edge = scope_edges((scope_signal_t){.roll=pulse, .count=6}, &levels, 0);
    assert(!edge.period && !edge.duty && edge.high == 1 && !edge.low);
    ui.scope_measure_menu_sel = SCOPE_MEASURE_MENU_VISIBLE;
    scope_adjust_measure_menu_item(1);
    assert(scope_measure_gate == MEAS_SCREEN);
    scope_adjust_measure_menu_item(1);
    assert(scope_measure_gate == MEAS_CURSORS && ui.scope_cursor_mode == SCOPE_CURSOR_TIME);
    scope_adjust_measure_menu_item(1);
    assert(!scope_measure_visible);
    scope_adjust_measure_menu_item(1);
    assert(scope_measure_visible && scope_measure_gate == MEAS_RECORD);
    // A record with 50% at 0 and 50% one ADC code above zero.
    fill_square(2, 1, 128, 129);
    ui.scope_trigger_mode = SCOPE_TRIGGER_SINGLE;
    scope_compute_stats();
    scope_measure_value_for(value, 0, SCOPE_MEASURE_VRMS);
    assert(!strcmp(value, "0.027V"));
    scope_measure_value_for(value, 0, SCOPE_MEASURE_AC_RMS);
    assert(!strcmp(value, "0.019V"));
    ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
    fill_square(1, 1, 158, 158);
    scope_compute_stats();
    assert(scope_filtered_mean_mv(0) == 1131);
    ui.running = 0;
    scope_plot_window_t w = scope_plot_window();
    memset(scope_samples, 128, sizeof scope_samples);
    scope_samples[2 * (w.start + 2)] = 148;
    scope_samples[2 * (w.start + w.count/2)] = 138;
    scope_samples[2 * (w.start + w.count/2) + 1] = 118;
    scope_measure_gate = MEAS_SCREEN;
    assert(scope_readout_vpp(0) == 754);
    scope_measure_gate = MEAS_CURSORS;
    scope_cursor_x[0] = 190; scope_cursor_x[1] = 65;
    assert(scope_readout_vpp(0) == 377 && scope_readout_vpp(1) == 377);
    scope_cursor_x[1] = 190;
    scope_measure_value_for(value, 0, SCOPE_MEASURE_VPP);
    assert(!strcmp(value, "--"));
    scope_cursor_x[0] = 80; scope_cursor_x[1] = 176;
}

static void test_roll_history(void) {
    setup();
    ui.running = 1;
    ui.scope_trigger_mode = SCOPE_TRIGGER_FREE;
    ui.scope_timebase = SCOPE_SLOW_ROLL_TIMEBASE_START;
    scope_slow_roll_reset();
    test_point = (scope_roll_point_t){{148,108},0x66};
    roll_snapshot_ready = 3;
    assert(test_poll_frame());
    int32_t mean = scope_filtered_mean_mv(0);
    scope_measure_gate = MEAS_SCREEN;
    assert(scope_gate_results(0, 0)->levels.mean == 20.0f);
    unsigned starts = timer_starts;
    scope_cycle_active_channel_vdiv(-1);
    assert(!arm_count && timer_starts == starts && roll_front.count == 3);
    assert(scope_gate_results(0, 0)->levels.mean == 40.0f);
    scope_measure_gate = MEAS_RECORD;
    assert(roll_mv(0,0) == mean && scope_slow_roll_raw_at(0,0) == 168);
    test_point = (scope_roll_point_t){{168,108},0x65};
    roll_snapshot_ready = 3;
    assert(test_poll_frame() && roll_front.count == 6 && scope_readout_vpp(0) == 0);
    test_point.ranges = SCOPE_ROLL_GAP;
    roll_snapshot_ready = 1;
    assert(test_poll_frame() && roll_gap(6) && roll_front.count == 7);
    assert(scope_filtered_mean_mv(0) == mean && scope_levels[0].count == 6);
    uint16_t frame = scope_frame_id;
    ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
    test_point = (scope_roll_point_t){{80,108},0x65};
    roll_snapshot_ready = 3;
    assert(!test_poll_frame());
    test_point = (scope_roll_point_t){{168,108},0x66};
    roll_snapshot_ready = 2;
    assert(!test_poll_frame() && !scope_roll_trigger_pending);
    test_point.raw[0] = 80;
    roll_snapshot_ready = 2;
    assert(!test_poll_frame());
    test_point.raw[0] = 160;
    roll_snapshot_ready = 1;
    assert(!test_poll_frame() && scope_roll_trigger_pending && scope_roll_post_left == 149);
    assert(scope_frame_id == frame && roll_front.count == 7 && roll_gap(6));
    roll_snapshot_ready = 151;
    assert(test_poll_frame() && scope_frame_id == frame + 1 && roll_snapshot_ready == 2);
    assert(scope_roll_display_offset + 7 == 150);
    cdc_connected = 1;
    cdc_stream_state = USB_CDC_STREAM_READY;
    scope_stream_telemetry(100);
    assert(!strncmp(tx_ch2, "$WAVE,2,808080", 14));
    assert(!strncmp(tx_ch2 + 8 + 2 * scope_roll_display_offset, "6C6C6C", 6));
    assert(!test_poll_frame());
    ui.scope_trigger_mode = SCOPE_TRIGGER_SINGLE;
    test_point.raw[0] = 80;
    roll_snapshot_ready = 220;
    assert(!test_poll_frame());
    test_point.raw[0] = 160;
    roll_snapshot_ready = 150;
    assert(test_poll_frame() && !ui.running && !scope_roll_display_offset);
    assert(scope_slow_roll_raw_at(0,149) < 128 && scope_slow_roll_raw_at(0,150) > 128);
    test_point = (scope_roll_point_t){{128,128},0};
}

static void test_auto_sweep_keeps_real_frame(void) {
    static uint8_t raw[SCOPE_SAMPLE_BYTES];
    setup();
    ui.scope_timebase = 0;
    capture_input = raw;
    memset(raw, 150, sizeof(raw));
    memset(raw, 100, 600);
    capture_ready = 1;
    assert(test_poll_frame() && scope_trigger_locked);
    uint16_t id = scope_frame_id;
    uint16_t offset = scope_trigger_offset;
    int32_t crossing = scope_crossing_q12;
    assert(crossing == 300 * SCOPE_PHASE_ONE - 1802);
    memset(raw, 128, sizeof(raw));
    test_cycles = SCOPE_AUTO_SWEEP_CYCLES - 1u;
    assert(!test_poll_frame() && arm_count == 2);
    assert(scope_frame_id == id && scope_trigger_locked && scope_trigger_offset == offset);
    assert(scope_crossing_q12 == crossing);
    assert(scope_samples[598] == 100 && scope_samples[600] == 150);
    ++test_cycles;
    assert(test_poll_frame() && !scope_trigger_locked && scope_frame_id == id + 1u);
    assert(scope_crossing_q12 == -1);
    assert(scope_samples[600] == 128);
    memset(raw, 132, sizeof(raw)); // Free-run shows changing DC, not a synthetic zero.
    assert(test_poll_frame() && !scope_trigger_locked && scope_samples[600] == 132);
    memset(raw, 100, 600);
    assert(test_poll_frame() && scope_trigger_locked);
    capture_input = NULL;
}

#if HW_TARGET_HW40
static void stream_scope_frame(void) {
    tx_count = 0;
    tx_ch2[0] = tx_meta[0] = 0;
    scope_stream_telemetry(66);
    assert(tx_count && strlen(tx_meta) >= 2);
    assert(strstr(tx_meta, "\r\n") == tx_meta + strlen(tx_meta) - 2);
}

static void test_hw4_period_at_capture_edge(void) {
    setup();
    ui.scope_timebase = 12; // 500 us/div
    for (uint8_t ch = 0; ch < 2; ++ch) {
        scope_min_raw[ch] = 96;
        scope_max_raw[ch] = 160;
        for (unsigned i = 0; i < SCOPE_SAMPLE_COUNT; ++i)
            scope_samples[2*i + ch] = (i >= 2 && i < 10) || i >= 20 ? 160 : 96;
        uint16_t half_period;
        // The rise at 2 starts in the guard, leaving only one valid rise at 20.
        assert(!scope_auto_measure_half_period(ch, &half_period));
        assert(scope_filtered_freq_hz(ch) == 0);
        scope_samples[2*2 + ch] = 96; // Move the first rise to 3, inside the window.
        assert(scope_auto_measure_half_period(ch, &half_period) && half_period == 7);
        assert(scope_filtered_freq_hz(ch) > 0);
    }
}

static void test_hw4_capture_boundaries(void) {
    static uint8_t raw[SCOPE_SAMPLE_BYTES];
    for (uint8_t tb = 10; tb <= 12; ++tb) {
        setup();
        ui.scope_timebase = tb;
        ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
        scope_frame_id = UINT16_MAX - 1u;
        capture_input = raw;
        capture_ready = 1;
        for (unsigned i = 0; i < SCOPE_SAMPLE_COUNT; ++i) {
            raw[2*i] = i < 900 ? 100 : 150;
            raw[2*i+1] = i < 2 ? 0 : i >= 2046 ? 255 : 128;
        }
        // The first and last two samples are outside the measurement window.
        raw[2*2+1] = raw[2*3+1] = 110;
        raw[2*2045+1] = 145;
        for (unsigned i = 2032; i < 2048; ++i) raw[2*i] = (uint8_t)(0xa0 + i - 2032);
        raw[2*2047+1] = raw[2*2047];
        assert(test_poll_frame() && scope_frame_id == UINT16_MAX);
        assert(!memcmp(scope_samples, raw, sizeof(raw)));
        assert(scope_min_raw[1] == 110 && scope_max_raw[1] == 145);
        assert(scope_readout_vpp(1) == scope_raw_span_mv(1, 35));
        unsigned first = scope_capture_window_start(), end = first + scope_visible_sample_count();
        assert(first > 2 && end <= 2045 && first < 900 && end > 900);
        stream_scope_frame();
        assert(tx_count == 3 && strlen(tx_ch2) == 610);
        for (unsigned i = 0; i < 300; ++i) assert(!memcmp(tx_ch2 + 8 + i*2, "80", 2));

        // A rejected frame must not replace the last triggered record.
        raw[2*2+1] = raw[2*3+1] = raw[2*2045+1] = 128;
        for (unsigned i = 0; i < 900; ++i) raw[2*i] = 150;
        assert(!test_poll_frame() && scope_frame_id == UINT16_MAX);
        assert(scope_samples[2*2+1] == 110 && scope_samples[2*2045+1] == 145);
        assert(scope_readout_vpp(1) == scope_raw_span_mv(1, 35));
        for (unsigned i = 0; i < 900; ++i) raw[2*i] = 100;
        assert(test_poll_frame() && !scope_frame_id);
        assert(!memcmp(scope_samples, raw, sizeof(raw)));
        assert(scope_min_raw[1] == 128 && scope_max_raw[1] == 128);
        assert(scope_readout_vpp(1) == 0);
        char value[12];
        scope_measure_value_for(value, 1, SCOPE_MEASURE_VPP);
        assert(!strcmp(value, "0.000V"));

        scope_ch_enabled[1] = 0;
        stream_scope_frame();
        assert(!tx_ch2[0]);
        scope_ch_enabled[1] = 1;
        scope_frame_valid = 0;
        stream_scope_frame();
        assert(tx_count == 1);
    }
    capture_input = NULL;
}

static void test_hw4_post_arm_pause(void) {
    for (uint8_t tb = 0; tb < SCOPE_TIMEBASE_COUNT; ++tb) {
        setup();
        panel_windows = 0;
        ui.scope_timebase = tb;
        uint8_t ms = !strcmp(scope_timebases[tb], "100us") ? 5 :
                     !strcmp(scope_timebases[tb], "200us") ? 10 :
                     !strcmp(scope_timebases[tb], "500us") ? 25 : 0;
        unsigned quiet = !strcmp(scope_timebases[tb], "500us");
        if (scope_slow_roll_active()) {
            test_poll_frame();
            assert(!ms && !pause_count);
            continue;
        }
        assert(!test_poll_frame() && !pause_count && !arm_count);
        assert(!panel_windows);
        capture_ready = 1;
        fill_square(50, 25, 100, 150);
        assert(test_poll_frame() && scope_trigger_locked);
        assert(arm_count == 1 && pause_count == (ms != 0) && last_pause_ms == ms);
        assert(panel_windows == quiet);
        if (!ms) continue;
        memset(scope_samples, 128, sizeof(scope_samples));
        test_cycles = UINT32_MAX - 99u;
        scope_auto_sweep_arm(test_cycles - SCOPE_AUTO_SWEEP_CYCLES + 1u);
        assert(!test_poll_frame()); // Wait crosses wrap and the deadline; this capture predates both.
        assert(panel_windows == 2u * quiet); // The LCD doesn't depend on trigger acceptance.
        assert(test_poll_frame() && !scope_trigger_locked);
        ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
        assert(!test_poll_frame());
        ui.scope_trigger_mode = SCOPE_TRIGGER_SINGLE;
        ui.running = 1;
        unsigned before = arm_count;
        assert(!test_poll_frame() && ui.running);
        assert(arm_count == before + 1);
        fill_square(50, 25, 100, 150);
        assert(test_poll_frame() && scope_trigger_locked && !ui.running);
        assert(arm_count == before + 1);
    }
}
#else
static void test_legacy_panel_gap(void) {
    for (uint8_t tb = 9; tb <= 13; ++tb) {
        setup();
        panel_windows = 0;
        ui.scope_timebase = tb;
        ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
        const unsigned quiet = tb >= 10 && tb <= 12;
        memset(scope_samples, 128, sizeof(scope_samples));
        assert(!test_poll_frame() && !panel_windows && !arm_count);
        capture_ready = 1;
        assert(!test_poll_frame() && panel_windows == quiet && arm_count == 1);
        fill_square(50, 25, 100, 150);
        assert(test_poll_frame() && scope_trigger_locked);
        assert(panel_windows == 2u * quiet && arm_count == 2);
    }
}
#endif

static void test_capture_ownership(void) {
    setup();
    ui.scope_timebase = 15;
    ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
    uint8_t later = 1;
    assert(!scope_poll_frame(&later) && !later && !arm_count);
    capture_ready = 1;
    auto_fill_channel(0, 2, 128, 128);
    assert(!scope_poll_frame(&later) && !later && arm_count == 1);
    ui.scope_trigger_mode = SCOPE_TRIGGER_SINGLE;
    auto_fill_channel(0, 50, 100, 150);
    assert(scope_poll_frame(&later) && !ui.running);
    assert(!later && arm_count == 1);
}

static void test_auto_channel_trigger_modes(void) {
    setup();
    ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
    scope_auto_channel_request(1);
    capture_ready = 1;
    auto_fill_channel(0, 2, 128, 128);
    auto_fill_channel(1, 2, 128, 128);
    for (unsigned i = 0; i < SCOPE_AUTO_STABLE_FRAMES; ++i) {
        assert(test_poll_frame());
        auto_assert_applied();
    }
    assert(!scope_auto_channel_mask && ui.scope_trigger_mode == SCOPE_TRIGGER_NORMAL);
    assert(!test_poll_frame());

    setup();
    ui.scope_trigger_mode = SCOPE_TRIGGER_SINGLE;
    scope_auto_channel_request(1);
    capture_ready = 1;
    auto_fill_channel(0, 50, 100, 150);
    auto_fill_channel(1, 2, 128, 128);
    for (unsigned i = 0; i < SCOPE_AUTO_STABLE_FRAMES; ++i) {
        assert(test_poll_frame() && ui.running);
        auto_assert_applied();
    }
    assert(!scope_auto_channel_mask && ui.scope_trigger_mode == SCOPE_TRIGGER_SINGLE);
    assert(test_poll_frame() && !ui.running);
}

static void test_auto_timeout_and_cancel(void) {
    setup();
    scope_auto_setup_request(3);
    uint32_t timeout = scope_auto_frame_timeout_ms();
    unsigned configs = configure_count;
    scope_frame_age_ms = (uint16_t)(timeout - 1u);
    assert(!test_poll_frame() && scope_auto_time_active);
    scope_frame_age_ms = (uint16_t)timeout;
    assert(!test_poll_frame() && !scope_auto_time_active && !scope_auto_channel_mask);
    assert(configure_count == configs);
    auto_assert_applied();

    setup();
    ui.scope_timebase = 17;
    scope_auto_channel_request(1);
    uint32_t capture_ms = (uint32_t)(((uint64_t)scope_sample_period_ns() * SCOPE_SAMPLE_COUNT + 999999u) / 1000000u);
    timeout = scope_auto_frame_timeout_ms();
    assert(timeout >= capture_ms * 2u && timeout <= 60000u);
    scope_frame_age_ms = (uint16_t)capture_ms;
    assert(!test_poll_frame() && scope_auto_channel_mask == 1);
    scope_frame_age_ms = (uint16_t)timeout;
    assert(!test_poll_frame() && !scope_auto_channel_mask);
    auto_assert_applied();

    for (uint8_t tb = 0; tb < SCOPE_TIMEBASE_COUNT; ++tb) {
        setup();
        ui.scope_timebase = tb;
        scope_auto_channel_request(1);
        uint32_t points = scope_slow_roll_active() ? 1u : SCOPE_SAMPLE_COUNT;
        capture_ms = (uint32_t)(((uint64_t)scope_sample_period_ns() * points + 999999u) / 1000000u);
        timeout = scope_auto_frame_timeout_ms();
        assert(timeout >= capture_ms * 2u && timeout <= 60000u);
        scope_frame_age_ms = (uint16_t)(timeout - 1u);
        scope_auto_timeout_service();
        assert(scope_auto_channel_mask == 1);
        scope_frame_age_ms = (uint16_t)timeout;
        scope_auto_timeout_service();
        assert(!scope_auto_channel_mask);
        auto_assert_applied();
    }

    setup();
    scope_auto_setup_request(3);
    scope_cycle_active_channel_vdiv(1);
    assert(!scope_auto_time_active && !scope_auto_channel_mask);
    auto_assert_applied();
    scope_auto_setup_request(3);
    scope_step_timebase(1);
    assert(!scope_auto_time_active && !scope_auto_channel_mask);
    auto_assert_applied();
}

#if HW_TARGET_HW40
static void test_stock_voltage_scale(void) {
    setup();
    const float gain[2][2] = {{5.25f, 5.50f}, {5.75f, 6.00f}};
    memcpy(ui_settings.scope_gain_bits, gain, sizeof(gain));
    scope_load_gain_scale();
    for (unsigned ch = 0; ch < 2; ++ch) {
        for (unsigned r = 0; r < 9; ++r) {
            scope_vdiv_ch[ch] = r;
            for (unsigned probe = 0; probe < 2; ++probe) {
                scope_probe_x10[ch] = probe;
                double k = 1e6 * (probe ? 10 : 1) / (255.0 * gain[ch][r >= 4] * scope_vdiv_range_code[r]);
                int mv = (int)(40.0 * k + 0.5);
                assert(scope_raw_delta_mv(ch, 168) == mv && scope_raw_delta_mv(ch, 88) == -mv);
                assert(scope_rms_raw_mv(ch, 40) == (unsigned)mv && scope_raw_span_mv(ch, 40) == (unsigned)mv);
                assert(scope_sample_mean_mv(ch, 295, 2) == (int)(19.5 * k + 0.5));
            }
        }
        scope_vdiv_ch[ch] = 5;
        scope_probe_x10[ch] = 0;
        ui.scope_trigger_source = ch + 1;
        ui.scope_trigger_level = 128;
        scope_adjust_trigger_level(1);
        assert(scope_trigger_tenths(ch) == 1 && ui.scope_trigger_level == 128 +
            (unsigned)(100.0 * 255 * gain[ch][1] * 20 / 1e6 + 0.5));
        ui.running = 1;
        for (unsigned probe = 0; probe <= 1; ++probe) {
            scope_probe_x10[ch] = probe;
            scope_trigger_target_valid = 0;
            ui.scope_trigger_level = 128;
            scope_vdiv_ch[ch] = 3;
            scope_adjust_trigger_level(1);
            uint8_t initial = ui.scope_trigger_level;
            scope_set_channel_vdiv(ch, 4); // crosses the HW4 low/high gain boundary
            int target = probe ? 10 : 100;
            int nearest = (int)(target * 255 * gain[ch][1] * scope_vdiv_range_code[4] / 1e6 + 0.5);
            assert(ui.scope_trigger_level == 128 + nearest);
            scope_set_channel_vdiv(ch, 3);
            assert(ui.scope_trigger_level == initial);
        }
        scope_probe_x10[ch] = 0;
        scope_vdiv_ch[ch] = 5;
    }
    memset(ui_settings.scope_gain_bits, 0, sizeof(gain));
    scope_load_gain_scale();
    assert(scope_raw_delta_mv(1, 168) == 1508); // unchanged for existing HW4 settings
}
#endif

static void test_ground_calibration(void) {
    setup();
    scope_vdiv_ch[0] = 5;
    scope_vdiv_ch[1] = 3;
    ui.running = 0;
    for (unsigned ch = 0; ch < 2; ++ch)
        for (unsigned r = 0; r < 9; ++r) ui_settings.scope_bias[ch][r] = 1861;
    for (unsigned pass = 0; pass < 3; ++pass) {
        ui_settings.scope_bias_source[0] = SETTINGS_BIAS_STOCK;
        ui_settings.scope_bias_source[1] = SETTINGS_BIAS_UNKNOWN;
#if HW_TARGET_HW40
        ui_settings.scope_scale_source[0] = SETTINGS_BIAS_STOCK;
#endif
        capture_ready = pass != 2;
        scope_auto_zero_begin(1);
        for (unsigned step = 0; scope_auto_zero_active && step < 1200; ++step) {
            unsigned r = scope_cal.range;
            int target = 1854 + (int)r * 2 + (pass ? 5 : 0);
            int value = 128 + (int)scope_cal.bias[0][r] - target;
            for (unsigned i = 0; i < SCOPE_SAMPLE_COUNT; ++i)
                scope_samples[2*i] = (pass == 1 && r == 4) ? (i & 1u ? 90 : 160) :
                                     value < 0 ? 0 : value > 255 ? 255 : (uint8_t)value;
            scope_auto_zero_tick(20);
        }
        assert(!scope_auto_zero_active && !ui.running);
        assert(scope_cal.failed == (pass != 0));
        assert(ui_settings.scope_bias_source[0] == (pass ? SETTINGS_BIAS_STOCK : SETTINGS_BIAS_CALIBRATED));
        assert(ui_settings.scope_bias_source[1] == SETTINGS_BIAS_UNKNOWN);
#if HW_TARGET_HW40
        assert(ui_settings.scope_scale_source[0] == SETTINGS_BIAS_STOCK);
#endif
        assert(flush_count == 1 && configured_range[0] == 5 && configured_range[1] == 3);
        for (unsigned r = 0; r < 9; ++r) {
            assert(ui_settings.scope_bias[0][r] == 1854 + 2*r);
            assert(ui_settings.scope_bias[1][r] == 1861);
        }
    }
}

static void test_roll_frequencies(void) {
    setup();
    ui.scope_timebase = SCOPE_SLOW_ROLL_TIMEBASE_START;
    scope_slow_roll_count = SCOPE_SLOW_ROLL_MAX_POINTS;
    uint32_t hz = HW_TARGET_HW40 ? 5u : 10u;
    for (unsigned i = 0; i < scope_slow_roll_count; ++i) {
        scope_slow_roll_raw[0][i] = (i % 50 < 25) ? 130 : 180;
        scope_slow_roll_raw[1][i] = (i % 25 < 12) ? 145 : 212;
    }
    scope_slow_roll_update_stats();
    for (unsigned ch = 0; ch < 2; ++ch) {
        float expected = (ch + 1) * hz;
        assert(scope_filtered_freq_hz(ch) > expected - 0.001f &&
               scope_filtered_freq_hz(ch) < expected + 0.001f);
    }
    scope_measure_hist_ready = 0;
    scope_slow_roll_count = 12;
    scope_slow_roll_update_stats();
    assert(!scope_filtered_freq_hz(0) && !scope_filtered_freq_hz(1));
    ui.mode = UI_MODE_SCOPE;
    ui.scope_timebase = 22; // 1 s/div, 40 ms per point
    scope_frame_valid = 1;
    scope_slow_roll_count = 300;
    for (unsigned i = 0; i < 300; ++i)
        scope_slow_roll_raw[0][i] = i % 62 < 31 ? 188 : 128;
    scope_slow_roll_update_stats();
    char text[12];
    ui_scope_frequency_text(text, 0);
    assert(!strcmp(text, "0.4Hz"));
    scope_measure_hist_ready = 0;
    scope_slow_roll_count = SCOPE_SLOW_ROLL_MAX_POINTS;
    memset(scope_slow_roll_raw[0], 145, scope_slow_roll_count);
    scope_ch_enabled[1] = 0;
    scope_slow_roll_update_stats();
    assert(!scope_filtered_freq_hz(0) && !scope_filtered_freq_hz(1));
}

static void test_roll_transitions(void) {
    setup();
    ui.scope_display = SCOPE_DISPLAY_YT;
    ui.scope_timebase = SCOPE_SLOW_ROLL_TIMEBASE_START - 1u;
    timer_starts = 0;
    scope_step_timebase(1);
    assert(configured_timer_roll && timer_starts == 1);
    assert(configured_timebase == ui.scope_timebase);
    assert(scope_sample_period_ns() == (HW_TARGET_HW40 ? 4000000u : 2000000u));
    scope_step_timebase(1);
    assert(configured_timer_roll && timer_starts == 2);
    assert(scope_sample_period_ns() == (HW_TARGET_HW40 ? 8000000u : 4000000u));
    scope_step_timebase(-1);
    assert(configured_timer_roll && timer_starts == 3);
    scope_step_timebase(-1);
    assert(!configured_timer_roll && timer_starts == 3);
    assert(scope_timebase_unit_ns[configured_timebase] == (HW_TARGET_HW40 ? 5000000u : 2000000u));
}

int main(void) {
    test_scope_measure_gates();
    test_roll_history();
    test_optional_frequency();
    test_stream_flow();
    test_roll_transitions();
    scope_trace_line(0, -20, 100, -10, 0, 50, 0xabcd);
    scope_trace_line(0, 51, 100, 60, 0, 50, 0xabcd);
    assert(!clipped_lines);
    scope_trace_line(0, -25, 100, 75, 0, 50, 0xabcd);
    assert(clipped_lines == 1 && clipped[0] == 25 && clipped[1] == 0 && clipped[2] == 75 && clipped[3] == 50);
    scope_trace_line(0, 0, 100, 0, 0, 50, 0xabcd);
    assert(clipped_lines == 2 && clipped[0] == 0 && clipped[2] == 100);
    test_hardware_timing();
    test_ground_calibration();
#if HW_TARGET_HW40
    test_stock_voltage_scale();
#endif
    test_frequency();
    test_roll_frequencies();
    test_capture_ownership();
#if HW_TARGET_HW40
    test_hw4_post_arm_pause();
    test_hw4_period_at_capture_edge();
    test_hw4_capture_boundaries();
#else
    test_legacy_panel_gap();
#endif
    test_auto_sweep_keeps_real_frame();
    test_free_trigger();
    test_mean();
    test_math();
    test_bode_limits();
    test_auto_noise_and_no_signal();
    test_auto_range_boundary_and_budget();
    test_auto_channel_progress();
    test_auto_selected_and_disabled();
    test_auto_single_channel_centering();
    test_auto_grid_fit();
    test_trigger_voltage_ranges();
    test_auto_weak_signal_and_source();
    test_auto_clipped();
    test_auto_channel_trigger_modes();
    test_auto_timeout_and_cancel();
    printf("scope measurements regression tests passed (HW4=%d)\n", HW_TARGET_HW40);
    return 0;
}
