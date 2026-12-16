#define SCOPE_UI_SAFE_STUB 0
#include "../src/ui.c"
#include "../src/fpga.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t tuning_word;
static uint32_t scope_span;
static unsigned timing_writes;
static unsigned buffer_writes;
static uint32_t tuning_at_buffer_write;
static uint8_t output_buffer[FPGA_SAMPLE_COUNT];
static uint8_t file_load_ok;
static uint8_t available_files = 2;
static unsigned boot_exports;

void fpga_init_once(void) {}
uint8_t fpga_ready(void) { return 1; }
void fpga_write_generator_timing(uint32_t word) {
    tuning_word = word;
    ++timing_writes;
}
void fpga_write_scope_timing(uint32_t span) { scope_span = span; }
void fpga_write_signal_buffer(const uint8_t *data, uint16_t len) {
    assert(len == FPGA_SAMPLE_COUNT);
    memcpy(output_buffer, data, len);
    tuning_at_buffer_write = tuning_word;
    ++buffer_writes;
}
void delay_ms(uint32_t ms) { (void)ms; }
void dmm_pause(void) {}
void dmm_hw4_set_mode_gate(uint8_t active) { (void)active; }
void dmm_reenter(uint8_t mode) { (void)mode; }
static unsigned dmm_set_mode_calls;
void dmm_set_mode(uint8_t mode) { (void)mode; ++dmm_set_mode_calls; }
void settings_note(const settings_state_t *settings) { (void)settings; }
void settings_flush(void) {}
void board_buzzer_set_volume(uint8_t level) { (void)level; }
void board_backlight_set_level(uint8_t level) { (void)level; }
boot_export_result_t usb_msc_export_bootloader(const char *version,
                                               boot_export_progress_fn_t progress) {
    assert(!strcmp(version, FIRMWARE_VERSION_TEXT));
    ++boot_exports;
    progress(100);
    return BOOT_EXPORT_OK;
}

void scope_hw_configure_channels(scope_sampling_t plan, uint8_t r0, uint8_t r1,
                                 uint8_t dc0, uint8_t dc1, uint16_t dac0, uint16_t dac1, uint8_t timer_roll) {
    (void)timer_roll;
    (void)r0; (void)r1; (void)dc0; (void)dc1; (void)dac0; (void)dac1;
    fpga_write_scope_timing(50000u + plan.timebase);
}
void scope_hw_arm(void) {}
void scope_hw_set_offsets(uint16_t ch1_dac, uint16_t ch2_dac) { (void)ch1_dac; (void)ch2_dac; }
uint8_t usb_msc_store_screenshot(void) { return 0; }
screenshot_save_t usb_msc_save_screenshot(void) { return SCREENSHOT_SAVE_ERROR; }
uint8_t usb_msc_storage_free_kb(uint32_t *free_kb, uint32_t *total_kb) {
    (void)free_kb; (void)total_kb;
    return 0;
}
static unsigned reboots;
static unsigned factory_resets;
void board_reboot(void) { ++reboots; }
void settings_factory_reset(void) { ++factory_resets; }
uint8_t usb_cdc_is_configured(void) { return 0; }
void usb_cdc_send_bytes(const uint8_t *data, uint16_t len) { (void)data; (void)len; }
void usb_cdc_send_dmm(const char *mode, const char *val, const char *unit, uint8_t valid) {
    (void)mode; (void)val; (void)unit; (void)valid;
}
const char *dmm_mode_name(void) { return "DCV"; }
void scope_hw_slow_start(uint8_t timebase) { (void)timebase; }
void scope_hw_slow_stop(void) {}
uint8_t scope_hw_enabled(void) { return 1; }
uint8_t scope_hw_ready(void) { return 1; }
uint8_t scope_hw_read_capture(uint8_t *dst, uint16_t len, uint8_t tb) {
    (void)dst; (void)len; (void)tb; return 0;
}
uint8_t scope_hw_capture_point(uint8_t sample[2], uint8_t tb) {
    (void)sample; (void)tb; return 0;
}
uint8_t scope_hw_slow_take(scope_roll_point_t *point) {
    (void)point; return 0;
}

uint8_t arb_file_count(void) { return available_files; }
uint8_t arb_scan_files(void) { return available_files != 0; }
uint16_t arb_file_sample_count(uint8_t index) { (void)index; return 3; }
uint8_t arb_load_file(uint8_t index, uint8_t *buffer, uint16_t max) {
    (void)index;
    assert(max >= 3);
    if (!file_load_ok) return 0;
    buffer[0] = 0; buffer[1] = 255; buffer[2] = 64;
    return 1;
}
const char *arb_file_name(uint8_t index) { (void)index; return "test"; }
uint8_t dmm_has_reading(void) { return 0; }
uint8_t dmm_value_is_numeric(void) { return 0; }
int32_t dmm_value_milli_units(void) { return 0; }
int32_t dmm_value_fixed_units(void) { return 0; }
const char *dmm_value_text(void) { return ""; }
const char *dmm_unit_text(void) { return ""; }
uint8_t dmm_unit_is_fahrenheit(void) { return 0; }
uint8_t dmm_reading_is_ac(void) { return 0; }
const char *dmm_status_text(void) { return ""; }
uint8_t dmm_reading_is_real(void) { return 0; }
uint8_t dmm_diode_continuity_active(void) { return 0; }
uint8_t dmm_live_wire_active(void) { return 0; }
void lcd_render(lcd_render_fn_t fn, void *ctx) { (void)fn; (void)ctx; }
void lcd_defer_panel(uint8_t defer) { (void)defer; }
void lcd_flush_pending(void) {}
void lcd_region(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, lcd_render_fn_t fn, void *ctx) {
    (void)x0; (void)y0; (void)x1; (void)y1; (void)fn; (void)ctx;
}
void lcd_fill(uint16_t color) { (void)color; }
void lcd_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
    (void)x; (void)y; (void)w; (void)h; (void)color;
}
void lcd_frame(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
    (void)x; (void)y; (void)w; (void)h; (void)color;
}
void lcd_line(int16_t x, int16_t y, int16_t x1, int16_t y1, uint16_t color) {
    (void)x; (void)y; (void)x1; (void)y1; (void)color;
}
void lcd_text(uint16_t x, uint16_t y, const char *str, uint16_t fg, uint16_t bg, uint8_t scale) {
    (void)x; (void)y; (void)str; (void)fg; (void)bg; (void)scale;
}
void lcd_text_transparent(uint16_t x, uint16_t y, const char *str, uint16_t fg, uint8_t scale) {
    (void)x; (void)y; (void)str; (void)fg; (void)scale;
}
void lcd_text_center(uint16_t x, uint16_t y, uint16_t w, const char *str, uint16_t fg, uint16_t bg, uint8_t scale) {
    (void)x; (void)y; (void)w; (void)str; (void)fg; (void)bg; (void)scale;
}
uint16_t lcd_text_width(const char *text, uint8_t scale) { return (uint16_t)(strlen(text) * 6u * scale); }
uint8_t lcd_collecting(void) { return 0; }
void lcd_mark_dirty(uint16_t x, uint16_t y, uint16_t w, uint16_t h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_pixel(int16_t x, int16_t y, uint16_t color) { (void)x; (void)y; (void)color; }
uint32_t load_counter_read(void) { return 0; }
uint32_t board_wall_cycles(void) { return 0; }
uint32_t load_counter_elapsed(uint32_t start, uint32_t end) { return end - start; }
void battery_update(void) {}
void battery_update_charging_status(void) {}
uint16_t battery_millivolts(void) { return 4000; }
uint8_t battery_percent(void) { return 80; }
uint8_t battery_is_charging(void) { return 0; }
static uint32_t keys_down;
uint32_t input_read_keys(void) { return keys_down; }
void fw_update_status(fw_update_status_t *status) { memset(status, 0, sizeof(*status)); }

static void setup(void) {
    siggen_shutdown();
    gen_sweep_mode = gen_fm_mode = 0;
    gen_sweep_elapsed_ms = gen_fm_phase = 0;
    gen_deferred_apply = gen_deferred_apply_ms = 0;
    bode_siggen_active = bode_is_sweeping = bode_saved.valid = 0;
    scope_fft_src = 0;
    gen_running = ui.running = 1;
    gen_user_enabled = 1;
    gen_output_applied = 0;
    ui.mode = UI_MODE_GEN;
    ui.overlay = UI_OVERLAY_NONE;
    ui.gen_param = GEN_PARAM_FREQ;
    ui.gen_wave = SIGGEN_WAVE_SINE;
    ui.gen_freq_hz = 1000;
    ui.gen_duty_percent = 50;
    ui.gen_amp_tenths_v = 33;
    ui.scope_timebase = 7;
    gen_apply();
}

static void assert_zero_output(void) {
    for (unsigned i = 0; i < FPGA_SAMPLE_COUNT; ++i) assert(output_buffer[i] == 0);
}

static void test_mode_switches(void) {
    for (uint8_t modulation = 0; modulation < 3; ++modulation) {
        setup();
        gen_sweep_mode = modulation == 1;
        gen_fm_mode = modulation == 2;
        gen_sweep_ms = 1000;
        siggen_sweep_start_hz = 100;
        siggen_sweep_stop_hz = 10000;
        gen_apply();
        ui_switch_mode(UI_MODE_SCOPE);
        uint32_t span = scope_span;
        assert(gen_running && gen_output_applied && tuning_word);
        ui_tick(20);
        assert(gen_running && tuning_word && scope_span == span);
        ui_switch_mode(UI_MODE_DMM);
        assert(!tuning_word && !gen_running && !gen_output_applied && !gen_deferred_apply);
        assert_zero_output();
        unsigned writes = timing_writes;
        for (unsigned i = 0; i < 10; ++i) ui_tick(20);
        assert(!tuning_word && timing_writes == writes);
        // Behaviour change: the generator the user had left running is brought
        // back when leaving the multimeter, instead of staying silent with no
        // indication. The stock firmware never cuts the output at all.
        // (previously: assert(!ui.running && !gen_running && !tuning_word))
        ui_switch_mode(UI_MODE_GEN);
        assert(ui.running && gen_running && tuning_word);
        ui.running = gen_running = 1;
        gen_apply();
        assert(tuning_word && gen_output_applied);
    }
}

static void test_arbitrary_wave_focus(void) {
    setup();
    for (available_files = 0; available_files <= 1; ++available_files) {
        file_load_ok = 1;
        for (int dir = -1; dir <= 1; dir += 2) {
            ui.gen_param = GEN_PARAM_WAVE;
            ui.gen_wave = dir < 0 ? SIGGEN_WAVE_DC : SIGGEN_WAVE_SAW;
            gen_adjust_current_value(dir, 0);
            assert(ui.gen_wave == SIGGEN_WAVE_ARBITRARY && ui.gen_param == GEN_PARAM_WAVE);
            assert(arb_loaded == available_files);
            gen_adjust_current_value(dir, 0);
            assert(ui.gen_wave == (dir < 0 ? SIGGEN_WAVE_SAW : SIGGEN_WAVE_DC));
        }
    }
    available_files = 2;
}

static void test_failed_csv(void) {
    setup();
    ui.gen_wave = SIGGEN_WAVE_ARBITRARY;
    arb_file_index = 0;
    file_load_ok = 1;
    arb_load_waveform();
    gen_apply();
    uint16_t count;
    assert(siggen_get_arb_waveform(&count) && count == 3 && output_buffer[FPGA_SAMPLE_COUNT / 3u] > 200);
    unsigned uploads = buffer_writes;
    arb_file_index = 1;
    file_load_ok = 0;
    arb_load_waveform();
    gen_apply();
    assert(!arb_loaded && !arb_sample_count && !siggen_get_arb_waveform(&count) && !count);
    assert(buffer_writes == uploads + 1);
    assert_zero_output();
    ui.gen_amp_tenths_v = 20;
    gen_apply();
    assert_zero_output();
    file_load_ok = 1;
    arb_load_waveform();
    gen_apply();
    assert(arb_loaded && output_buffer[FPGA_SAMPLE_COUNT / 3u] > 100);
    available_files = 0;
    arb_load_waveform();
    gen_apply();
    assert(!siggen_get_arb_waveform(&count) && !count);
    assert_zero_output();
    available_files = 2;
}

static void test_deferred_uploads(void) {
    for (uint8_t fm = 0; fm < 2; ++fm) {
        setup();
        gen_sweep_mode = !fm;
        gen_fm_mode = fm;
        gen_fm_freq_hz = 5;
        gen_sweep_ms = 1000;
        siggen_sweep_start_hz = 100;
        siggen_sweep_stop_hz = 10000;
        gen_apply();
        for (uint8_t param = GEN_PARAM_DUTY; param <= GEN_PARAM_AMP; ++param) {
            ui.gen_wave = SIGGEN_WAVE_SQUARE;
            gen_apply();
            ui.gen_param = param;
            gen_freq_edit_pos = param == GEN_PARAM_DUTY ? 2u : 1u;
            unsigned uploads = buffer_writes;
            uint32_t old_word = tuning_word;
            assert(gen_adjust_current_value(-1, 0) == 2);
            for (unsigned i = 0; i < 4; ++i) ui_tick(20);
            assert(buffer_writes == uploads && gen_deferred_apply && gen_deferred_apply_ms == 20);
            assert(tuning_word != old_word);
            assert(gen_adjust_current_value(-1, 0) == 2);
            for (unsigned i = 0; i < 4; ++i) ui_tick(20);
            assert(buffer_writes == uploads && gen_deferred_apply);
            ui_tick(20);
            assert(buffer_writes == uploads + 1 && !gen_deferred_apply);
        }
    }
    siggen_shutdown();
    unsigned writes = timing_writes;
    siggen_set_frequency(2000);
    assert(!tuning_word && writes == timing_writes);
}

static void test_bode_ownership(void) {
    setup();
    gen_sweep_mode = 1;
    gen_sweep_ms = 1000;
    siggen_sweep_start_hz = 100;
    siggen_sweep_stop_hz = 10000;
    ui.gen_amp_tenths_v = 20;
    gen_schedule_deferred_apply();
    ui.mode = UI_MODE_SCOPE;
    ui.running = 0;
    bode_start_hz = 1000;
    bode_stop_hz = 10000;
    ui_settings.siggen_amp_tenths_v = 33;
    bode_begin_sweep();
    assert(bode_siggen_active);
    uint32_t word = tuning_word;
    uint32_t span = scope_span;
    unsigned uploads = buffer_writes;
    unsigned writes = timing_writes;
    for (unsigned i = 0; i < 10; ++i) ui_tick(20);
    assert(tuning_word == word && scope_span == span);
    assert(buffer_writes == uploads && timing_writes == writes && gen_deferred_apply);
    ++bode_current_step;
    bode_apply_step_freq();
    assert(tuning_word != word && buffer_writes == uploads && timing_writes == writes + 1);
    bode_shutdown(1);
    assert(!bode_siggen_active && gen_running && !gen_deferred_apply);
    ui_tick(20);
    assert(timing_writes > writes);
}

static void test_generator_start(void) {
    unsigned timing = timing_writes, uploads = buffer_writes;
    uint32_t word = fpga_phase_increment(500000);
    fpga_write_scope_timing(0x80000);
    siggen_configure(1, SIGGEN_WAVE_SQUARE, 500000, 50, 33);
    assert(buffer_writes == uploads + 1 && tuning_word == word && scope_span == 0x80000);
    assert(timing_writes == timing + 2);
    assert(tuning_at_buffer_write == (word | FPGA_DDS_HOLD_PHASE));
    for (unsigned i = 0; i < FPGA_SAMPLE_COUNT; ++i)
        assert(output_buffer[i] == (i < FPGA_SAMPLE_COUNT/2 ? 255 : 0));
    timing = timing_writes;
    siggen_configure(1, SIGGEN_WAVE_SQUARE, 500000, 50, 33);
    assert(timing_writes == timing && buffer_writes == uploads + 1);
    siggen_set_frequency(1000000);
    assert(timing_writes == timing + 1 && tuning_word == fpga_phase_increment(1000000));
    assert(buffer_writes == uploads + 1);
    siggen_shutdown();
    assert_zero_output();
}

static void test_sine_retune(void) {
    uint8_t expected[FPGA_SAMPLE_COUNT];
    siggen_configure(1, SIGGEN_WAVE_SINE, 1000, 50, 33);
    memcpy(expected, output_buffer, sizeof(expected));
    unsigned timing = timing_writes, uploads = buffer_writes;
    uint32_t word = tuning_word;

    siggen_configure(1, SIGGEN_WAVE_SINE, 2000, 50, 33);
    assert(timing_writes == timing + 1 && buffer_writes == uploads + 1);
    assert(tuning_word != word && tuning_word == tuning_at_buffer_write);
    assert(!memcmp(expected, output_buffer, sizeof(expected)));
    siggen_configure(1, SIGGEN_WAVE_SINE, 2000, 50, 33);
    assert(timing_writes == timing + 1 && buffer_writes == uploads + 1);

    siggen_set_frequency(3000);
    assert(timing_writes == timing + 2 && buffer_writes == uploads + 1);
    siggen_configure(1, SIGGEN_WAVE_SQUARE, 3000, 50, 33);
    uploads = buffer_writes;
    siggen_configure(1, SIGGEN_WAVE_SQUARE, 4000, 50, 33);
    assert(timing_writes == timing + 3 && buffer_writes == uploads);
}

static void test_waveform_bounds(void) {
    static const uint8_t duties[] = {1, 10, 49, 50, 99, 100};
    uint8_t arb[] = {0, 255, 0, 64};
    siggen_set_arb_waveform(arb, sizeof(arb));
    for (uint8_t wave = 0; wave < SIGGEN_WAVE_COUNT; ++wave) {
        for (uint8_t amp = 1; amp <= 33; ++amp) {
            for (unsigned d = 0; d < sizeof(duties); ++d) {
                siggen_configure(1, wave, 1000, duties[d], amp);
                for (unsigned i = 0; i < FPGA_SAMPLE_COUNT; ++i) {
                    assert(output_buffer[i] <= (uint32_t)amp * 100u * 255u / 3300u);
                }
            }
        }
    }
    siggen_shutdown();
    assert_zero_output();
    siggen_set_arb_waveform(0, 0);
}

static void test_sweep_units(void) {
    setup();
    ui_settings.siggen_sweep_start_hz = 50000;
    ui_settings.siggen_sweep_stop_hz = 500;
    sweep_start_unit = sweep_stop_unit = 0;
    ui_apply_saved_runtime_settings();
    assert(sweep_start_unit == 1 && freq_clamp_display(siggen_sweep_start_hz, sweep_start_unit) == 50);
    assert(sweep_stop_unit == 0 && freq_clamp_display(siggen_sweep_stop_hz, sweep_stop_unit) == 500);
    ui_settings.siggen_sweep_start_hz = 9999;
    ui_settings.siggen_sweep_stop_hz = 2000000;
    ui_apply_saved_runtime_settings();
    assert(sweep_start_unit == 0 && sweep_stop_unit == 1);
    assert(freq_clamp_display(siggen_sweep_stop_hz, sweep_stop_unit) == 2000);
    siggen_shutdown();
}

// Switching a running sweep or FM off in its menu must put the carrier back:
// the output used to stay on the last swept frequency while the UI showed 1 kHz.
static void test_sweep_off_restores_carrier(void) {
    uint32_t carrier_word;

    setup();
    carrier_word = tuning_word;
    siggen_sweep_start_hz = 100;
    siggen_sweep_stop_hz = 9000;
    gen_sweep_ms = 1000;
    gen_sweep_menu_active = 1;
    gen_sweep_row_selected = 0;
    assert(ui_handle_keys_gen_sweep_menu(KEY_RIGHT) && gen_sweep_mode == 1);
    ui_tick(500);
    assert(tuning_word != carrier_word);
    assert(ui_handle_keys_gen_sweep_menu(KEY_LEFT) && gen_sweep_mode == 0);
    assert(tuning_word == carrier_word);

    gen_sweep_row_selected = 4;
    assert(ui_handle_keys_gen_sweep_menu(KEY_RIGHT) && gen_fm_mode == 1);
    ui_tick(130);
    assert(ui_handle_keys_gen_sweep_menu(KEY_LEFT) && gen_fm_mode == 0);
    assert(tuning_word == carrier_word);
    gen_sweep_menu_active = 0;
    siggen_shutdown();
}

// The card's large text is the frequency, so a frequency step must redraw
// the card, not only the parameter row: 1000 -> 1001 Hz left "1.000 kHz".
static void test_frequency_step_redraws_card(void) {
    setup();
    ui.gen_param = GEN_PARAM_FREQ;
    gen_freq_edit_pos = GEN_FREQ_EDIT_DIGITS - 1u;
    assert(gen_adjust_current_value(1, 0) == 2);
    assert(ui.gen_freq_hz == 1001u);
    siggen_shutdown();
}

static void test_frequency_editor_hz(void) {
    const uint32_t panel_up = KEY_DOWN, panel_down = KEY_UP;
    char digits[GEN_FREQ_EDIT_DIGITS + 1u];
    setup();
    ui_gen_set_wave(SIGGEN_WAVE_SQUARE);
    ui_handle_keys(KEY_MOVE);
    ui_handle_keys(KEY_F2);
    assert(ui.gen_param == GEN_PARAM_FREQ && gen_freq_edit_pos == 0);

    for (uint32_t step = 1000000, pos = 0; step; step /= 10, ++pos) {
        assert(ui.gen_param == GEN_PARAM_FREQ && gen_freq_edit_pos == pos);
        ui_gen_set_frequency(1);
        ui_handle_keys(panel_up);
        assert(ui_gen_frequency() == 1 + step && tuning_word == fpga_phase_increment(1 + step));
        if (step > 1) ui_handle_keys(pos & 1u ? KEY_F2 : KEY_RIGHT);
    }

    ui_gen_set_frequency(9999);
    format_gen_freq_digits(digits);
    assert(!strcmp(digits, "0009999"));
    ui_handle_keys(panel_up);
    assert(ui_gen_frequency() == 10000);
    ui_handle_keys(panel_down);
    assert(ui_gen_frequency() == 9999);

    ui_gen_set_frequency(1250000);
    ui_handle_keys(panel_up);
    assert(ui_gen_frequency() == 1250001);
    format_gen_freq_digits(digits);
    assert(!strcmp(digits, "1250001"));

    ui_gen_set_frequency(1999999);
    ui_handle_keys(panel_up);
    ui_handle_keys(panel_up);
    assert(ui_gen_frequency() == GEN_MAX_FREQ_HZ && tuning_word == fpga_phase_increment(GEN_MAX_FREQ_HZ));
    format_gen_freq_digits(digits);
    assert(!strcmp(digits, "2000000"));
    ui_gen_set_frequency(1);
    ui_handle_keys(panel_down);
    assert(ui_gen_frequency() == GEN_MIN_FREQ_HZ);
    format_gen_freq_digits(digits);
    assert(!strcmp(digits, "0000001"));

    ui_handle_keys(KEY_RIGHT);
    assert(ui.gen_param == GEN_PARAM_DUTY && gen_freq_edit_pos == 0);
    ui_handle_keys(KEY_F2);
    ui_handle_keys(KEY_LEFT);
    assert(ui.gen_param == GEN_PARAM_WAVE && ui_gen_frequency() == 1);
    siggen_shutdown();
}

static void test_bode_units(void) {
    setup();
    ui.mode = UI_MODE_SCOPE;
    ui_math_menu_visible = 0;
    ui_settings.bode_start_hz = 100;
    ui_settings.bode_stop_hz = 100000;
    bode_start_unit = bode_stop_unit = 0;
    ui_handle_keys(KEY_CH1_LONG);
    assert(ui_math_menu_visible);
    assert(bode_start_unit == 0 && freq_clamp_display(bode_start_hz, bode_start_unit) == 100);
    assert(bode_stop_unit == 1 && freq_clamp_display(bode_stop_hz, bode_stop_unit) == 100);
    ui_math_menu_visible = 0;
    ui.mode = UI_MODE_GEN;
    siggen_shutdown();
}

static void test_scope_vertical_keys(void) {
    setup();
    ui.mode = UI_MODE_SCOPE;
    scope_ch_enabled[0] = scope_ch_enabled[1] = 1;
    ui_math_menu_visible = 0;
    const uint32_t panel_up = KEY_DOWN;
    const uint32_t panel_down = KEY_UP;
    for (uint8_t ch = 0; ch < 2; ++ch) {
        ui.active_ch = ch + 1;
        scope_open_move_mode();
        scope_ch_pos[0] = scope_ch_pos[1] = 0;
        int16_t base = scope_channel_center(scope_channel_base_center_for(ch), ch);
        scope_reset_move_positions();
        assert(!strcmp(scope_y_pos_label(), "+0MV"));
        base = scope_channel_center(scope_channel_base_center_for(ch), ch);
        ui_handle_keys(panel_down);
        assert(scope_y_pos_label()[0] == '-');
        assert(scope_channel_center(scope_channel_base_center_for(ch), ch) == base + 1);
        ui_handle_keys(panel_up);
        ui_handle_keys(panel_up | KEY_REPEAT);
        assert(scope_y_pos_label()[0] == '+');
        assert(scope_channel_center(scope_channel_base_center_for(ch), ch) == base - 1);
        assert(!scope_ch_pos[1u - ch]);
        ui_dispatch_keys(KEY_DOWN, 0);
        assert(!strcmp(scope_y_pos_label(), "+0MV"));
        ui_dispatch_keys(KEY_UP, 0);
        assert(scope_channel_center(scope_channel_base_center_for(ch), ch) == base - 1);
        assert(!scope_h_pos);

        if (ch == 0) scope_close_move_mode();
        else scope_clear_menus(); // Same menu state as after the timeout.
        const uint32_t arrows[] = {KEY_UP, KEY_DOWN, KEY_UP | KEY_REPEAT, KEY_DOWN | KEY_REPEAT};
        for (unsigned i = 0; i < sizeof(arrows) / sizeof(arrows[0]); ++i) {
            for (uint8_t panel = 0; panel <= 1; ++panel) {
                ui_dispatch_keys(arrows[i], panel);
                assert(scope_channel_center(scope_channel_base_center_for(ch), ch) == base - 1);
                assert(!scope_ch_pos[1u - ch]);
                assert(!scope_any_menu_open());
            }
        }

        ui.scope_trigger_source = ch + 1;
        ui.active_ch = 2u - ch; // Trigger conversion belongs to its source, not the active trace.
        scope_open_trigger_menu(SCOPE_PARAM_TRIG_LEVEL);
        scope_vdiv_ch[1u - ch] = 8;
        scope_vdiv_ch[ch] = 5;
        scope_probe_x10[ch] = 0;
        ui.scope_trigger_level = 213;
        assert(!strcmp(scope_trigger_level_label(), "+3.2V"));
        ui_handle_keys(panel_up);
        assert(!strcmp(scope_trigger_level_label(), "+3.3V"));
        ui_handle_keys(panel_up | KEY_REPEAT);
        assert(!strcmp(scope_trigger_level_label(), "+3.4V"));
        ui_handle_keys(panel_down);
        assert(!strcmp(scope_trigger_level_label(), "+3.3V"));
        ui.scope_trigger_level = 128;
        ui_handle_keys(panel_down);
        assert(!strcmp(scope_trigger_level_label(), "-0.1V"));
        ui_handle_keys(panel_up);
        assert(ui.scope_trigger_level == 128 && !strcmp(scope_trigger_level_label(), "+0.0V"));
        ui_dispatch_keys(KEY_UP, 0);
        assert(!strcmp(scope_trigger_level_label(), "+0.1V"));
        assert(scope_scaled_sample_y(ch, ui.scope_trigger_level, 110, 160, 20, 200) < 110);
        ui_dispatch_keys(KEY_DOWN, 0);
        assert(ui.scope_trigger_level == 128);

        scope_vdiv_ch[ch] = 8;
        scope_probe_x10[ch] = 1;
        ui_handle_keys(panel_up);
        assert(ui.scope_trigger_level == 129 && !strcmp(scope_trigger_level_label(), "+3.8V"));
        ui_handle_keys(panel_down);
        assert(ui.scope_trigger_level == 128);
        ui.scope_trigger_level = SCOPE_TRIGGER_RAW_MIN;
        ui_handle_keys(panel_down);
        assert(ui.scope_trigger_level == SCOPE_TRIGGER_RAW_MIN);
        ui.scope_trigger_level = SCOPE_TRIGGER_RAW_MAX;
        ui_handle_keys(panel_up);
        assert(ui.scope_trigger_level == SCOPE_TRIGGER_RAW_MAX);
    }
    scope_clear_menus();
}

static void test_scope_direct_vdiv_keys(void) {
    setup();
    ui.mode = UI_MODE_SCOPE;
    ui.scope_display = SCOPE_DISPLAY_YT;
    ui_math_menu_visible = 0;
    scope_clear_menus();
    scope_ch_enabled[0] = scope_ch_enabled[1] = 1;
    scope_vdiv_ch[0] = scope_vdiv_ch[1] = 5;
    ui.active_ch = 2;
    int8_t pos[2] = {scope_ch_pos[0], scope_ch_pos[1]};

    ui_handle_keys(KEY_DOWN); // Physical up.
    assert(scope_vdiv_ch[0] == 5 && scope_vdiv_ch[1] == 6);
    ui_dispatch_keys(KEY_DOWN, 0); // Logical down over USB.
    ui_handle_keys(KEY_DOWN | KEY_REPEAT);
    assert(scope_vdiv_ch[0] == 5 && scope_vdiv_ch[1] == 5);
    assert(scope_ch_pos[0] == pos[0] && scope_ch_pos[1] == pos[1]);

    ui_handle_keys(KEY_CH1);
    ui_handle_keys(KEY_F4);
    assert(ui.scope_channel_menu && ui.scope_param == SCOPE_PARAM_GAIN);
    ui_handle_keys(KEY_DOWN);
    assert(scope_vdiv_ch[0] == 6 && scope_vdiv_ch[1] == 5);
    ui_handle_keys(KEY_CH1);
    scope_ch_enabled[0] = 0; // The only enabled channel takes priority.
    ui_handle_keys(KEY_DOWN);
    assert(scope_vdiv_ch[0] == 6 && scope_vdiv_ch[1] == 6);

    ui.running = 0;
    scope_frame_valid = 1;
    ui_handle_keys(KEY_DOWN);
    assert(scope_vdiv_ch[1] == 6 && scope_frame_valid);
    ui.running = 1;
    ui.scope_display = SCOPE_DISPLAY_XY;
    ui_handle_keys(KEY_DOWN);
    assert(scope_vdiv_ch[1] == 6 && scope_frame_valid);
    ui.scope_display = SCOPE_DISPLAY_YT;
    scope_vdiv_ch[1] = SCOPE_VDIV_COUNT - 1u;
    ui_handle_keys(KEY_DOWN);
    assert(scope_vdiv_ch[1] == SCOPE_VDIV_COUNT - 1u && scope_frame_valid);
    scope_ch_enabled[1] = 0;
    ui_handle_keys(KEY_UP);
    assert(scope_vdiv_ch[0] == 6 && scope_vdiv_ch[1] == SCOPE_VDIV_COUNT - 1u && scope_frame_valid);
}

static void test_move_disabled_channel(void) {
    setup();
    ui.mode = UI_MODE_SCOPE;
    ui.scope_display = SCOPE_DISPLAY_YT;
    scope_clear_menus();
    for (uint8_t ch = 0; ch < 2; ++ch) {
        uint32_t key = ch ? KEY_CH2 : KEY_CH1;
        scope_ch_enabled[0] = scope_ch_enabled[1] = 1;
        ui_handle_keys(key);
        ui_handle_keys(KEY_DOWN);
        ui_handle_keys(key);
        assert(!scope_ch_enabled[ch] && !scope_any_menu_open());
        ui_handle_keys(KEY_MOVE);
        assert(ui.scope_move_mode && ui.active_ch == 2u - ch && !scope_ch_enabled[ch]);
        ui_handle_keys(KEY_MOVE);
    }
    scope_ch_enabled[0] = scope_ch_enabled[1] = 0;
    ui_handle_keys(KEY_MOVE);
    assert(!scope_any_menu_open() && !scope_ch_enabled[0] && !scope_ch_enabled[1]);
    scope_ch_enabled[0] = scope_ch_enabled[1] = 1;
}

static void test_hold_keys(void) {
    for (unsigned single = 0; single < 2; ++single) {
        setup();
        ui.mode = UI_MODE_SCOPE;
        ui.scope_display = SCOPE_DISPLAY_YT;
        ui.scope_trigger_mode = single ? SCOPE_TRIGGER_SINGLE : SCOPE_TRIGGER_NORMAL;
        scope_clear_menus();
        ui.running = 0;
        scope_frame_valid = scope_trigger_locked = 1;
        scope_h_pos = scope_h_value_pos = 0;
        scope_trigger_offset = 700;
        scope_vdiv_ch[0] = 5;
        uint16_t before = scope_visible_sample_count();
        uint16_t edge = scope_capture_window_start() + scope_trigger_screen_sample_pos();
        uint32_t period = scope_sample_period_ns();
        uint16_t id = scope_frame_id;
        ui_handle_keys(KEY_RIGHT);
        assert(scope_frame_held() && scope_trigger_locked && scope_frame_id == id);
        assert(scope_view_timebase() == 8 && scope_safe_timebase() == 7);
        assert(scope_visible_sample_count() > before && scope_sample_period_ns() == period);
        assert(scope_capture_window_start() + scope_trigger_screen_sample_pos() == edge);
        ui_scope_step_timebase(-1);
        assert(!scope_hold_view.count && scope_visible_sample_count() == before);
        ui_handle_keys(KEY_LEFT);
        assert(scope_visible_sample_count() < before && scope_frame_held());
        ui_scope_step_vdiv(0, 1);
        ui_handle_keys(KEY_CH1);
        ui_handle_keys(KEY_F4);
        ui_handle_keys(KEY_DOWN);
        assert(scope_vdiv_ch[0] == 5 && scope_frame_held());
        ui_handle_keys(KEY_OK);
        assert(ui.running && !scope_hold_view.count && scope_view_timebase() == 7);

        scope_clear_menus();
        ui.running = 0;
        ui.scope_timebase = SCOPE_SLOW_ROLL_TIMEBASE_START;
        scope_slow_roll_count = 135;
        ui_handle_keys(KEY_LEFT);
        assert(scope_frame_held() && scope_slow_roll_active() && scope_slow_roll_count == 135);
        assert(!scope_hold_view.count);
    }
    scope_frame_valid = scope_trigger_locked = 0;
}

static void test_free_trigger_keys(void) {
    setup();
    ui.mode = UI_MODE_SCOPE;
    ui.scope_trigger_source = 2;
    ui.scope_trigger_edge = 1;
    ui.scope_trigger_level = 213;
    ui.scope_trigger_mode = SCOPE_TRIGGER_SINGLE;
    scope_open_trigger_menu(SCOPE_PARAM_TRIG_TYPE);
    ui_handle_keys(KEY_OK);
    assert(!ui.running && ui.scope_trigger_mode == SCOPE_TRIGGER_SINGLE);
    ui_handle_keys(KEY_OK);
    assert(ui.running && ui.scope_trigger_mode == SCOPE_TRIGGER_SINGLE);
    ui_handle_keys(KEY_UP);
    assert(ui.scope_trigger_mode == SCOPE_TRIGGER_FREE && !strcmp(scope_trigger_chip_label(), "FREE"));
    scope_ch_enabled[1] = 0;
    ui_handle_keys(KEY_MOVE);
    ui_handle_keys(KEY_F2);
    ui_handle_keys(KEY_F4);
    ui_handle_keys(KEY_AUTO);
    ui_handle_keys(KEY_LEFT);
    ui_handle_keys(KEY_RIGHT);
    assert(ui.scope_param == SCOPE_PARAM_TRIG_TYPE);
    scope_close_trigger_menu();
    scope_open_trigger_menu(SCOPE_PARAM_TRIG_LEVEL);
    assert(ui.scope_param == SCOPE_PARAM_TRIG_TYPE && !scope_ch_enabled[1]);
    ui_handle_keys(KEY_UP);
    assert(ui.scope_trigger_mode == SCOPE_TRIGGER_AUTO && ui.scope_trigger_source == 2);
    assert(ui.scope_trigger_edge == 1 && ui.scope_trigger_level == 213);
    scope_clear_menus();
    scope_open_cursor_menu();
    ui.scope_cursor_mode = SCOPE_CURSOR_TIME;
    ui.scope_cursor_menu_sel = SCOPE_CURSOR_MENU_MODE;
    ui_handle_keys(KEY_OK);
    assert(!ui.running && ui.scope_cursor_mode == SCOPE_CURSOR_TIME);
    ui_handle_keys(KEY_UP);
    assert(ui.scope_cursor_mode == SCOPE_CURSOR_LEVEL);
    ui_handle_keys(KEY_OK);
    assert(ui.running && ui.scope_cursor_mode == SCOPE_CURSOR_LEVEL);
    ui_handle_keys(KEY_DOWN);
    assert(ui.scope_cursor_mode == SCOPE_CURSOR_TIME);
    scope_clear_menus();
}

static void test_mode_menu_keys(void) {
    // The menu is two rows of two cards: up/down swap rows, left/right walk.
    ui.overlay = UI_OVERLAY_MODE_MENU;
    ui.menu_index = 0;
    ui_handle_menu_keys(KEY_DOWN);
    assert(ui.menu_index == 2);
    ui_handle_menu_keys(KEY_DOWN);
    assert(ui.menu_index == 0);
    ui.menu_index = 3;
    ui_handle_menu_keys(KEY_UP);
    assert(ui.menu_index == 1);
    ui_handle_menu_keys(KEY_RIGHT);
    assert(ui.menu_index == 2);
    ui.overlay = UI_OVERLAY_NONE;
}

static void test_settings_export(void) {
    ui.overlay = UI_OVERLAY_SETTINGS;
    ui.settings_row = SETTINGS_BOOT_EXPORT_ROW;
    ui.boot_export_state = BOOT_EXPORT_UI_NONE;
    // INFO is the wide read-only tile on the bottom line. It has to stay
    // out of the cursor's reach, which is the whole job of keeping it past
    // SETTINGS_SELECTABLE_COUNT, and it has to be the last row drawn.
    assert(SETTINGS_SELECTABLE_COUNT == SETTINGS_ROW_INFO);
    assert(SETTINGS_ROW_COUNT == SETTINGS_ROW_INFO + 1u);
    // One tile label and icon per selectable row; INFO draws its own card.
    assert(sizeof(settings_tile_labels) / sizeof(settings_tile_labels[0]) == SETTINGS_ROW_INFO);
    assert(sizeof(settings_tile_icons) / sizeof(settings_tile_icons[0]) == SETTINGS_ROW_INFO);
    assert(!strcmp(settings_tile_labels[SETTINGS_ROW_RESET], "Reset"));
    ui_handle_menu_keys(KEY_AUTO);
    assert(ui.boot_export_state == BOOT_EXPORT_UI_NONE && !boot_exports);
    ui_handle_menu_keys(KEY_OK);
    assert(ui.boot_export_state == BOOT_EXPORT_UI_CONFIRM && !boot_exports);
    ui_handle_menu_keys(KEY_OK | KEY_REPEAT);
    assert(ui.boot_export_state == BOOT_EXPORT_UI_CONFIRM && !boot_exports);
    ui_handle_menu_keys(KEY_MENU);
    assert(ui.boot_export_state == BOOT_EXPORT_UI_NONE && ui.overlay == UI_OVERLAY_SETTINGS);
    ui_handle_menu_keys(KEY_OK);
    ui_handle_menu_keys(KEY_OK);
    assert(boot_exports == 1 && ui.boot_export_state == BOOT_EXPORT_UI_RESULT);
    assert(ui.boot_export_result == BOOT_EXPORT_OK && ui.boot_export_percent == 100);
    ui_handle_menu_keys(KEY_RIGHT);
    assert(ui.settings_row == SETTINGS_ROW_RESET && ui.boot_export_state == BOOT_EXPORT_UI_NONE);
    for (uint8_t i = 0; i < SETTINGS_SELECTABLE_COUNT; ++i) {
        ui_handle_menu_keys(KEY_RIGHT);
        assert(ui.settings_row < SETTINGS_SELECTABLE_COUNT);
    }
}

// The multimeter silences the generator on purpose, but the user never asked
// for it: leaving the multimeter must bring the output back. The stock
// firmware never cuts it at all, so losing it silently is a regression.
static void test_generator_resumes_after_dmm(void) {
    setup();
    ui_switch_mode(UI_MODE_SCOPE);
    assert(gen_running && tuning_word);

    // Entering the multimeter still silences the output.
    ui_switch_mode(UI_MODE_DMM);
    assert(!gen_running && !tuning_word);
    assert_zero_output();

    // Leaving it towards the scope brings the generator back.
    ui_switch_mode(UI_MODE_SCOPE);
    assert(gen_running && tuning_word);

    // Same when going straight back to the generator screen.
    ui_switch_mode(UI_MODE_DMM);
    assert(!gen_running);
    ui_switch_mode(UI_MODE_GEN);
    assert(gen_running && ui.running && tuning_word);

    // A generator the user stopped must stay stopped across the multimeter.
    ui.running = 0;
    ui_switch_mode(UI_MODE_SCOPE);
    assert(!gen_running && !gen_user_enabled);
    ui_switch_mode(UI_MODE_DMM);
    ui_switch_mode(UI_MODE_SCOPE);
    assert(!gen_running);
    assert_zero_output();
}

// Only the rectangles something drew into reach the glass, so a screen
// that draws less than the one before it used to leave the difference
// behind -- three modes at once in a capture taken mid-switch. A full
// render of a different screen has to start from a clean background; one
// of the same screen must not, or every frame would flicker.
static void test_full_render_clears_on_scene_change(void) {
    ui.overlay = UI_OVERLAY_NONE;
    ui.chrome_visible = 1;
    ui.mode = UI_MODE_DMM;
    last_full_scene_key = 0xFF;

    ui_render_job(UI_RENDER_FULL);
    assert(full_scene_clear);            // first render of this screen
    ui_render_job(UI_RENDER_FULL);
    assert(!full_scene_clear);           // same screen again: no clear

    ui.mode = UI_MODE_SCOPE;
    ui_render_job(UI_RENDER_FULL);
    assert(full_scene_clear);
    ui_render_job(UI_RENDER_FULL);
    assert(!full_scene_clear);

    // The immersive layout covers different ground from the framed one.
    ui.chrome_visible = 0;
    ui_render_job(UI_RENDER_FULL);
    assert(full_scene_clear);
    ui.chrome_visible = 1;

    // An overlay paints its own background, and leaves the mode screen
    // underneath it owing a clear when it comes back.
    ui_render_job(UI_RENDER_FULL);
    ui.overlay = UI_OVERLAY_SETTINGS;
    ui_render_job(UI_RENDER_FULL);
    ui.overlay = UI_OVERLAY_NONE;
    ui_render_job(UI_RENDER_FULL);
    assert(full_scene_clear);

    // A partial render cannot repay the debt: it does not repaint enough.
    ui.mode = UI_MODE_GEN;
    ui_render_job(UI_RENDER_MODE_CONTENT);
    assert(!full_scene_clear);
    ui_render_job(UI_RENDER_FULL);
    assert(full_scene_clear);
}

// A mode change asked for over USB has to repaint like the key-driven
// shortcuts do. It did not, and the previous screen's title stayed on the
// glass -- seen on the device as MULTIMETER content under an OSCILLOSCOPE
// title, two seconds after the switch.
static void test_remote_mode_change_repaints(void) {
    setup();
    ui_switch_mode(UI_MODE_SCOPE);
    ui_render_job(UI_RENDER_FULL);

    full_scene_clear = 0;
    ui_set_main_mode(0);                 // DMM
    assert(ui.mode == UI_MODE_DMM);
    assert(full_scene_clear);            // the repaint happened, and cleared

    // Asking again for the mode already shown must not repaint at all.
    full_scene_clear = 0;
    ui_set_main_mode(0);
    assert(!full_scene_clear);

    ui_set_dmm_mode(DMM_MODE_CONT);
    assert(ui.dmm_mode == DMM_MODE_DIODE);
    unsigned mode_calls = dmm_set_mode_calls;
    ui_set_dmm_mode(DMM_MODE_CONT);
    assert(dmm_set_mode_calls == mode_calls);
}

// Leading zeros are placeholders: the editors keep them in place so the
// digit under edit never moves, but they must not read as loudly as the
// digits that carry the value. The last place is never a placeholder.
static void test_editor_leading_zeros(void) {
    assert(editor_dim_digits("0001", 4) == 3);
    assert(editor_dim_digits("4999", 4) == 0);
    assert(editor_dim_digits("0500", 4) == 1);
    assert(editor_dim_digits("0000", 4) == 3);   // one solid 0 is left
    assert(editor_dim_digits("0", 1) == 0);
    assert(editor_dim_digits(0, 4) == 0);

    // Blended colours (anti-aliasing, tints) have to sit between the two
    // inputs, channel by channel, and blending a colour with itself or at
    // full strength must give it back unchanged.
    uint16_t fg = RGB565(255, 255, 255);
    uint16_t bg = RGB565(30, 30, 45);
    uint16_t dim = gfx_blend(fg, bg, 8);
    assert((dim >> 11) < (fg >> 11) && (dim >> 11) > (bg >> 11));
    assert(((dim >> 5) & 0x3Fu) < ((fg >> 5) & 0x3Fu));
    assert(((dim >> 5) & 0x3Fu) > ((bg >> 5) & 0x3Fu));
    assert(gfx_blend(fg, fg, 8) == fg);
    assert(gfx_blend(fg, bg, 16) == fg && gfx_blend(fg, bg, 0) == bg);
}

// A factory reset throws away the calibration as well as the preferences,
// so it may only happen on a deliberate, confirmed press -- never on AUTO,
// and never on the key repeat of the press that opened the confirmation.
static void test_settings_factory_reset(void) {
    setup();
    unsigned resets_before = factory_resets;
    unsigned reboots_before = reboots;

    ui.overlay = UI_OVERLAY_SETTINGS;
    ui.settings_row = SETTINGS_ROW_RESET;
    ui.reset_confirm = 0;
    ui.boot_export_state = BOOT_EXPORT_UI_NONE;

    ui_handle_menu_keys(KEY_AUTO);
    assert(!ui.reset_confirm && factory_resets == resets_before);

    ui_handle_menu_keys(KEY_OK);
    assert(ui.reset_confirm && factory_resets == resets_before);
    ui_handle_menu_keys(KEY_OK | KEY_REPEAT);
    assert(ui.reset_confirm && factory_resets == resets_before);
    ui_handle_menu_keys(KEY_MENU);
    assert(!ui.reset_confirm && factory_resets == resets_before);
    assert(ui.overlay == UI_OVERLAY_SETTINGS);

    // A double press no longer resets: OK has to be released, then held 2 s.
    ui_handle_menu_keys(KEY_OK);
    keys_down = KEY_OK;
    ui_tick(3000); // still the press that opened the dialog
    ui_handle_menu_keys(KEY_OK);
    assert(factory_resets == resets_before);
    keys_down = 0;
    ui_tick(20);
    keys_down = KEY_OK;
    for (unsigned ms = 0; ms < 1980u; ms += 20u) {
        ui_tick(20);
    }
    assert(factory_resets == resets_before);
    ui_tick(20);
    keys_down = 0;
    assert(factory_resets == resets_before + 1u);
    assert(reboots == reboots_before + 1u);
    assert(!gen_running && !tuning_word);
    assert_zero_output();
    ui.reset_confirm = 0;
}

// Remote (USB) generator control must work from any screen, so that the
// output can be driven while the scope keeps streaming its telemetry.
static void test_remote_generator_control(void) {
    setup();
    ui_switch_mode(UI_MODE_SCOPE);
    assert(ui.mode == UI_MODE_SCOPE);

    // Stopped: no output is configured.
    ui_gen_set_output(0);
    assert(!ui_gen_is_running());

    ui_gen_set_output(1);
    assert(ui_gen_is_running());
    assert(ui.mode == UI_MODE_SCOPE);  // the screen must not switch

    // setup() already left the generator at 1 kHz, so ask for a new value:
    // siggen_configure() deliberately skips identical reconfigurations.
    unsigned timing_before = timing_writes;
    ui_gen_set_frequency(1500u);
    assert(ui_gen_frequency() == 1500u);
    assert(timing_writes > timing_before);
    uint32_t word_1500 = tuning_word;

    // The tuning word must track the requested frequency.
    ui_gen_set_frequency(3000u);
    assert(ui_gen_frequency() == 3000u);
    assert(tuning_word + 1u >= 2u * word_1500 && tuning_word <= 2u * word_1500 + 1u);

    // Out-of-range values are clamped by gen_prepare_state().
    ui_gen_set_frequency(0u);
    assert(ui_gen_frequency() >= 1u);
    ui_gen_set_frequency(50000000u);
    assert(ui_gen_frequency() <= GEN_MAX_FREQ_HZ);

    // Waveform selection reloads the FPGA sample buffer.
    ui_gen_set_frequency(1000u);
    unsigned buffers_before = buffer_writes;
    ui_gen_set_wave(SIGGEN_WAVE_SQUARE);
    assert(ui_gen_wave() == SIGGEN_WAVE_SQUARE);
    assert(buffer_writes > buffers_before);
    ui_gen_set_wave(SIGGEN_WAVE_SINE);
    assert(ui_gen_wave() == SIGGEN_WAVE_SINE);

    // An unknown waveform index is rejected outright.
    ui_gen_set_wave(SIGGEN_WAVE_COUNT);
    assert(ui_gen_wave() == SIGGEN_WAVE_SINE);

    // Amplitude is clamped to the hardware range (0.1 V .. 3.3 V).
    ui_gen_set_amplitude(33u);
    assert(ui_gen_amplitude() == 33u);
    ui_gen_set_amplitude(200u);
    assert(ui_gen_amplitude() <= 33u);
    ui_gen_set_amplitude(0u);
    assert(ui_gen_amplitude() >= 1u);

    ui_gen_set_duty(150u);
    assert(ui_gen_duty() == 100u);
    ui_gen_set_duty(0u);
    assert(ui_gen_duty() == GEN_DEFAULT_DUTY_PERCENT);

    // Stopping must silence the output, and the screen still must not change.
    ui_gen_set_output(0);
    assert(!ui_gen_is_running());
    assert(ui.mode == UI_MODE_SCOPE);

    ui_switch_mode(UI_MODE_DMM);
    ui_switch_mode(UI_MODE_SCOPE);
    assert(!gen_running && !tuning_word);
    assert_zero_output();

    ui_switch_mode(UI_MODE_DMM);
    ui_gen_set_output(1);
    assert(gen_user_enabled && !gen_running && !tuning_word);
    ui_switch_mode(UI_MODE_SCOPE);
    assert(gen_running && tuning_word);

    bode_begin_sweep();
    uint32_t bode_word = tuning_word;
    ui_gen_set_frequency(1500u);
    ui_gen_set_output(0);
    assert(bode_siggen_active && tuning_word == bode_word);
    bode_shutdown(1);
    assert(!gen_running && !tuning_word);
}

// The card shows the set frequency large, with its unit and four
// significant digits, and the other settings in one line above it.
static void test_card_texts(void) {
    char text[32];
    static const struct { uint32_t hz; const char *shown; } freqs[] = {
        {1u, "1 Hz"}, {50u, "50 Hz"}, {999u, "999 Hz"}, {1000u, "1.000 kHz"}, {12345u, "12.34 kHz"},
        {250000u, "250.0 kHz"}, {999999u, "999.9 kHz"}, {1000000u, "1.000 MHz"}, {2000000u, "2.000 MHz"},
    };
    for (unsigned i = 0; i < sizeof(freqs) / sizeof(freqs[0]); ++i) {
        format_frequency_hz(text, freqs[i].hz);
        assert(!strcmp(text, freqs[i].shown));
    }
    format_gen_summary(text, "Sine", 33, 0);
    assert(!strcmp(text, "Sine, 3.3 V"));
    format_gen_summary(text, "Sinker pulse", 5, 100);
    assert(!strcmp(text, "Sinker pulse, 0.5 V, 100 %"));
    format_gen_summary(text, "", 12, 0);
    assert(!strcmp(text, "1.2 V"));
}

int main(void) {
    memset(output_buffer, 0xa5, sizeof(output_buffer));
    tuning_word = 1234;
    siggen_shutdown();
    assert(!tuning_word && buffer_writes == 1 && timing_writes == 1);
    assert_zero_output();
    siggen_shutdown();
    assert(buffer_writes == 1 && timing_writes == 1);
    test_generator_start();
    test_mode_switches();
    test_generator_resumes_after_dmm();
    test_arbitrary_wave_focus();
    test_failed_csv();
    test_deferred_uploads();
    test_bode_ownership();
    test_sine_retune();
    test_waveform_bounds();
    test_sweep_units();
    test_sweep_off_restores_carrier();
    test_frequency_step_redraws_card();
    test_frequency_editor_hz();
    test_bode_units();
    test_mode_menu_keys();
    test_settings_export();
    test_settings_factory_reset();
    test_editor_leading_zeros();
    test_card_texts();
    test_full_render_clears_on_scene_change();
    test_remote_mode_change_repaints();
    test_remote_generator_control();
    test_scope_vertical_keys();
    test_scope_direct_vdiv_keys();
    test_move_disabled_channel();
    test_hold_keys();
    test_free_trigger_keys();
    setup();
    ui.mode = UI_MODE_SCOPE;
    ui.running = 0;
    ui.scope_channel_menu = 1;
    ui.scope_move_menu_ms = 5000;
    ui_tick(4963);
    ui_tick(36);
    assert(ui.scope_channel_menu && ui.scope_move_menu_ms == 1);
    ui_tick(1);
    assert(!scope_any_menu_open());
    printf("generator: mode transitions, CSV failures, deferred uploads, Bode ownership, waveforms and remote control passed (HW4=%d)\n", HW_TARGET_HW40);
    return 0;
}
