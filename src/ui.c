#include "ui.h"

#include "board.h"
#include "dmm.h"
#include "dmm_stats.h"
#include "dmm_text.h"
#include "hold_confirm.h"
#include "display.h"
#include "fw_update.h"
#include "hw.h"
#include "screenshot.h"
#include "settings.h"
#include "siggen.h"
#include "scope.h"
#include "fpga.h"
#include "usb_msc.h"
#include "bootloader.h"
#include "fft.h"
#include "gfx.h"
#include "ui_icons.h"
#include "ui_palette.h"
#include "ui_text.h"
#include "ui_status.h"
#include "scope_overlay.h"
#include "scope_metrics.h"
#include "arb_csv.h"

#include <stdint.h>

#define GEN_DEFAULT_AMP_TENTHS 33u
#define GEN_DEFAULT_DUTY_PERCENT 50u
#define GEN_DEFAULT_FREQ_HZ 1000u
#define GEN_MIN_FREQ_HZ 1u
#define GEN_MAX_FREQ_HZ 2000000u
#define GEN_DEFAULT_PARAM 1u
#define UI_PARAM_ROW_X 7u
#define UI_PARAM_CHIP_W 72u
#define UI_PARAM_CHIP_GAP 6u
#define GEN_PARAM_ROW_X UI_PARAM_ROW_X
#define GEN_PARAM_CHIP_GAP UI_PARAM_CHIP_GAP
#define GEN_WAVE_CHIP_W 72u
#define GEN_FREQ_CHIP_W 96u
#define GEN_DUTY_CHIP_W 58u
#define GEN_AMP_CHIP_W 62u
#define GEN_OUTPUT_X (GEN_PARAM_ROW_X + GEN_WAVE_CHIP_W + GEN_FREQ_CHIP_W + GEN_DUTY_CHIP_W + 3u * GEN_PARAM_CHIP_GAP)
#define GEN_OUTPUT_W GEN_AMP_CHIP_W
#define GEN_FREQ_EDIT_DIGITS 7u
#define GEN_FREQ_UNIT_COUNT 3u
#define GEN_DUTY_EDIT_DIGITS 3u
#define GEN_AMP_EDIT_DIGITS 2u
// The build sets this (see VERSION in the Makefile); the literal is the
// fallback for host builds, and tests/dmm.c checks the two agree.
#ifndef FIRMWARE_VERSION_TEXT
#define FIRMWARE_VERSION_TEXT "v2026.12.10"
#endif
#ifndef SCOPE_UI_SAFE_STUB
#define SCOPE_UI_SAFE_STUB 1
#endif
#define SCOPE_ZERO_STEP 3
#define SCOPE_H_POS_LIMIT 120
#define SCOPE_V_POS_LIMIT 120
#define SCOPE_Y_DIVS 8u
#define SCOPE_AUTO_TIMEBASE_MAX 16u
#define SCOPE_AUTO_VDIV_START 1u
#define SCOPE_AUTO_STABLE_FRAMES 2u
#define SCOPE_AUTO_HALFPERIOD_MIN 5u
#define SCOPE_AUTO_HALFPERIOD_MAX 60u
#define SCOPE_AUTO_Y_TARGET_MAX 176u
#define SCOPE_AUTO_Y_CLIP_LOW 8u
#define SCOPE_AUTO_Y_CLIP_HIGH 247u
#define SCOPE_MOVE_SEL_CHANNEL 0u
#define SCOPE_MOVE_SEL_Y 1u
#define SCOPE_MOVE_SEL_X 2u
#define SCOPE_MOVE_SEL_ZERO 3u
#define SCOPE_CURSOR_MENU_DELTA 0u
#define SCOPE_CURSOR_MENU_MODE 1u
#define SCOPE_CURSOR_MENU_FIRST 2u
#define SCOPE_CURSOR_MENU_SECOND 3u
#define SCOPE_CURSOR_MENU_COUNT 4u
#define SCOPE_MEASURE_MENU_CH1 0u
#define SCOPE_MEASURE_MENU_VALUE 1u
#define SCOPE_MEASURE_MENU_CH2 2u
#define SCOPE_MEASURE_MENU_VISIBLE 3u
#define SCOPE_MEASURE_MENU_COUNT 4u
#define SCREENSHOT_OVERLAY_MS 1400u
#define FW_UPDATE_ERROR_OVERLAY_MS 3000u

enum {
    SCREENSHOT_STATE_SAVING,
    SCREENSHOT_STATE_OK,
    SCREENSHOT_STATE_ERROR,
};

typedef enum {
    UI_MODE_DMM,
    UI_MODE_SCOPE,
    UI_MODE_GEN,
    UI_MODE_COUNT,
} ui_mode_t;

typedef enum {
    UI_OVERLAY_NONE,
    UI_OVERLAY_MODE_MENU,
    UI_OVERLAY_SETTINGS,
} ui_overlay_t;

typedef enum {
    MENU_ITEM_PLOT = 0,
    MENU_ITEM_FFT_WINDOW,
    MENU_ITEM_FFT_DISPLAY,
    MENU_ITEM_MATH_MODE,
    MENU_ITEM_MATH_OP,
    MENU_ITEM_HIDE_TRACES,
#if LEGACY_RING_TRIGGER
    MENU_ITEM_ACQUISITION,
#endif

    MENU_ITEM_BODE_START,
    MENU_ITEM_BODE_STOP,
    MENU_ITEM_BODE_STEPS,
    MENU_ITEM_BODE_SWEEP
} math_menu_item_t;

static const uint8_t math_menu_order[] = {
    MENU_ITEM_PLOT,
    MENU_ITEM_FFT_WINDOW,
    MENU_ITEM_FFT_DISPLAY,
    MENU_ITEM_MATH_MODE,
    MENU_ITEM_MATH_OP,
    MENU_ITEM_HIDE_TRACES,
#if LEGACY_RING_TRIGGER
    MENU_ITEM_ACQUISITION,
#endif
};

_Static_assert(sizeof(math_menu_order) / sizeof(math_menu_order[0]) == SETTINGS_SCOPE_ANALYSIS_ROWS,
               "Analysis menu and persisted row limit must agree");

static const uint8_t bode_menu_order[] = {
    MENU_ITEM_PLOT,
    MENU_ITEM_BODE_START,
    MENU_ITEM_BODE_STOP,
    MENU_ITEM_BODE_STEPS,
    MENU_ITEM_BODE_SWEEP
};


typedef struct {
    ui_mode_t mode;
    ui_overlay_t overlay;
    uint8_t running;
    uint8_t auto_range;
    uint8_t chrome_visible;
    uint8_t active_ch;
    uint8_t dmm_mode;
    uint8_t scope_timebase;
    uint8_t scope_vdiv;
    uint8_t scope_display;
    uint8_t scope_cursor_mode;
    uint8_t scope_cursor_sel;
    uint8_t scope_param;
    uint8_t scope_channel_menu;
    uint8_t scope_trigger_menu;
    uint8_t scope_measure_menu;
    uint8_t scope_measure_menu_sel;
    uint8_t scope_cursor_menu;
    uint8_t scope_cursor_menu_sel;
    uint8_t scope_move_mode;
    uint8_t scope_move_sel;
    uint8_t scope_trigger_source;
    uint8_t scope_trigger_mode;
    uint8_t scope_trigger_edge;
    uint8_t scope_trigger_level;
    uint8_t scope_afterglow;
    uint8_t gen_wave;
    uint8_t gen_param;
    uint8_t gen_duty_percent;
    uint8_t gen_amp_tenths_v;
    uint32_t gen_freq_hz;
    uint32_t sleep_ms;
    uint16_t idle_ms;
    uint16_t battery_ms;
    uint16_t charger_ms;
    uint16_t softkeys_ms;
    uint16_t scope_move_menu_ms;
    uint16_t scope_ms;
    uint16_t dmm_render_ms;
    uint16_t screenshot_overlay_ms;
    uint16_t boot_export_overlay_ms;
    uint16_t scope_phase;
    uint8_t menu_index;
    uint8_t settings_row;
    uint8_t sleep_due;
    uint8_t dmm_render_pending;
    uint8_t screenshot_state;
    uint8_t screenshot_reason;
    uint8_t reset_confirm;
    uint8_t storage_known;
    uint32_t storage_free_kb;
    uint32_t storage_total_kb;
    uint8_t boot_export_state;
    uint8_t boot_export_result;
    uint8_t boot_export_percent;
} ui_state_t;

typedef struct {
    uint8_t valid;
    uint8_t pct;
    uint8_t charging;
    uint8_t full;
    uint8_t usb_configured;
    uint8_t generator;
} battery_snapshot_t;

typedef struct {
    uint8_t valid;
    uint8_t mode;
    uint8_t decimals;
    uint8_t zero_count;
    uint8_t zero_idle;
    uint8_t is_ac;
    dmm_running_t run;
    char unit[6];
} dmm_stats_t;

enum {
    SCOPE_TRACE_MAX_POINTS = LCD_WIDTH,
    SCOPE_SAMPLE_COUNT = FPGA_SAMPLE_COUNT,
    SCOPE_SAMPLE_BYTES = FPGA_SCOPE_BUFFER_BYTES,
    SCOPE_CAPTURE_GUARD = 2, // Stock block measurements omit two samples at each end.
    SCOPE_CAPTURE_VALID_END = SCOPE_SAMPLE_COUNT - SCOPE_CAPTURE_GUARD, // exclusive
    SCOPE_SAMPLES_PER_DIV = 25,
    SCOPE_READOUT_INTERVAL_MS = 250,
    SCOPE_VISIBLE_SAMPLE_COUNT = SCOPE_X_DIVS * SCOPE_SAMPLES_PER_DIV,
    SCOPE_SLOW_ROLL_MIN_MS = 20,
    SCOPE_MEASURE_WINDOW = 10,
    SCOPE_FREQ_AVG_START = 3,
    SCOPE_FREQ_AVG_COUNT = 4,
};

typedef struct { uint8_t top, bottom; } scope_column_t;

typedef struct {
    uint8_t valid;
    uint8_t ch2;
    uint8_t timebase;
    uint16_t count;
    uint16_t phase;
    uint16_t frame_id;
    uint16_t width;
    int16_t x0;
    int16_t center;
    int16_t grid_height;
    int16_t min_y;
    int16_t max_y;
    scope_column_t columns[SCOPE_TRACE_MAX_POINTS];
} scope_trace_cache_t;
_Static_assert(LCD_HEIGHT < UINT8_MAX, "trace cache needs an off-screen Y code");

static ui_state_t ui = {
    .mode = UI_MODE_DMM,
    .overlay = UI_OVERLAY_NONE,
    .running = 1,
    .auto_range = 1,
    .chrome_visible = 1,
    .active_ch = 1,
    .gen_param = GEN_DEFAULT_PARAM,
    .gen_duty_percent = GEN_DEFAULT_DUTY_PERCENT,
    .gen_amp_tenths_v = GEN_DEFAULT_AMP_TENTHS,
    .gen_freq_hz = GEN_DEFAULT_FREQ_HZ,
};

static uint8_t ui_load_pct;
static uint8_t ui_load_peak_pct;
static uint16_t ui_render_ms_x10;
static uint16_t scope_frame_age_ms;
static uint8_t scope_paint_pending;
static uint16_t scope_frame_interval_x10ms;
// DWT wall time, independent of LCD transfers and the UI polling cadence.
// About 750 ms at 192 MHz and 600 ms at 240 MHz.
enum { SCOPE_AUTO_SWEEP_CYCLES = 144000000u };
static enum { SWEEP_IDLE, SWEEP_ARMED, SWEEP_RETRY, SWEEP_FREE } scope_auto_sweep;
static uint32_t scope_auto_sweep_start;
static uint32_t ui_last_render_ticks;
static uint32_t ui_fw_update_sequence;
static uint16_t ui_fw_update_error_ms;
static scope_trace_cache_t scope_trace_cache[2];
static battery_snapshot_t battery_snapshot;
static dmm_stats_t dmm_stats;
static uint8_t dmm_hold_active;
static uint8_t dmm_rel_active;
static uint8_t dmm_live_wire_alert;
static uint8_t beep_preview_requested;
static uint8_t gen_freq_edit_pos;
static uint8_t gen_deferred_apply;
static uint16_t gen_deferred_apply_ms;
static uint8_t gen_output_applied;
static uint8_t gen_running;
// What the user asked for, as opposed to what the hardware is doing.
// Entering the multimeter silences the generator through gen_stop(), which
// clears gen_running; this flag survives so the output can be brought back
// on the way out instead of disappearing without the user asking.
static uint8_t gen_user_enabled;
static uint8_t gen_sweep_menu_active = 0;
static uint8_t gen_sweep_row_selected = 0; // 0 to 4
static uint8_t ui_edit_digit_index = 0; // 0 to 3 (which of the 4 digits is active)
static uint8_t ui_edit_digit_active = 0; // 1 if we clicked into a digit editor field 
static uint8_t gen_sweep_mode = 0;
static uint32_t siggen_sweep_start_hz = 0;
static uint32_t siggen_sweep_stop_hz = 9999;
static uint16_t gen_sweep_ms = 1000;
static uint8_t gen_fm_mode = 0;
static uint8_t gen_fm_source = 0;
static uint32_t gen_fm_freq_hz = 5;
static uint32_t gen_sweep_elapsed_ms = 0;
static uint8_t sweep_start_unit = 0;
static uint8_t sweep_stop_unit = 0;
static uint8_t fm_freq_unit = 0;
static uint16_t gen_fm_phase;
static uint8_t arb_file_index;
static uint8_t arb_loaded;
static uint16_t arb_sample_count;
static uint8_t arb_samples[2048];
// Capture, rendering and USB run in the main loop. Only publish a complete
// accepted record; rejected frames and calibration use the other bank.
// Timer ROLL and block acquisition are mutually exclusive. Keep linearised
// ROLL voltages in the visible bank without consuming another 2400 bytes.
static union {
    uint8_t raw[SCOPE_SAMPLE_BYTES];
    float roll[2][SCOPE_SLOW_ROLL_MAX_POINTS];
} scope_banks[2];
static uint8_t scope_front;
#define scope_samples scope_banks[scope_front].raw
#define scope_capture_samples scope_banks[scope_front ^ 1u].raw
#define scope_roll_codes scope_banks[scope_front].roll
static uint8_t scope_frame_valid;
#if LEGACY_RING_TRIGGER
static uint8_t scope_peak_requested;
static uint8_t scope_frame_peak; // The published bank, not the next arm or the HOLD zoom.
static uint8_t scope_record_channel; // 0 = interleaved, 1/2 = all 4096 bytes from this ADC.
#else
#define scope_frame_peak 0
#define scope_record_channel 0
#endif

static inline uint16_t scope_record_count(void) {
    return scope_record_channel ? SCOPE_SAMPLE_BYTES : SCOPE_SAMPLE_COUNT;
}

static inline unsigned scope_stride(void) {
    return scope_record_channel ? 1u : 2u;
}

static inline unsigned scope_raw_index(unsigned pos, unsigned ch) {
    return scope_record_channel ? pos : 2u * pos + ch;
}

// Digital zoom is a view of the frozen capture, never a new acquisition rate.
static struct {
    uint16_t count, anchor;
    uint8_t timebase;
} scope_hold_view;
static uint16_t scope_frame_id;
static uint8_t scope_min_raw[2];
static uint8_t scope_max_raw[2];
static uint8_t scope_avg_raw[2];
static int32_t scope_mean_mv[2];
static scope_levels_t scope_levels[2];
static scope_edges_t scope_record_edges[2];
static float scope_smooth_mean[2], scope_smooth_square[2];
static uint8_t scope_gate_known;
static float scope_measure_freq_hist[2][SCOPE_MEASURE_WINDOW];
static uint8_t scope_measure_hist_pos;
static uint8_t scope_measure_hist_ready;
static struct {
    uint16_t start, count;
    uint8_t roll, known, transitions;
} scope_freq_window;
static uint8_t scope_stream_active;
static uint8_t scope_ch_enabled[2] = {1, 1};
static uint8_t scope_probe_x10[2];
static uint8_t scope_vdiv_ch[2];
// Keep the voltage requested before a series of gain changes, even across clipping.
static int32_t scope_trigger_target_mv;
static uint8_t scope_trigger_target_valid;
static uint8_t scope_coupling_dc[2] = {1, 1};
static int16_t scope_zero_offset[2];
static uint8_t scope_auto_zero_active;
static uint8_t scope_auto_zero_mask;
static struct {
    uint16_t bias[2][SETTINGS_SCOPE_RANGE_COUNT];
    struct { int16_t lo, hi; uint16_t best, error; } search[2];
    uint16_t delay_ms, age_ms, result_ms;
    uint8_t range, done, arm, failed;
} scope_cal;
static uint8_t scope_auto_time_active;
static uint8_t scope_auto_time_mask;
static uint8_t scope_auto_time_steps_left;
static uint8_t scope_auto_channel_mask;
static uint8_t scope_auto_channel_steps_left[2];
static uint8_t scope_auto_channel_stable_count[2];
static uint16_t scope_auto_last_frame;
static uint8_t scope_cursor_x[2] = {80, 176};
static uint8_t scope_cursor_y[2] = {86, 170};
static int16_t scope_cursor_time_value[2] = {-48, 48};
static uint8_t scope_cursor_timebase[2] = {SCOPE_TIMEBASE_DEFAULT, SCOPE_TIMEBASE_DEFAULT};
static int32_t scope_cursor_level_mv[2] = {263, -263};
static int8_t scope_ch_pos[2];
static int8_t scope_h_pos;
#if LEGACY_RING_TRIGGER
enum {
    SCOPE_RING_RADIUS = 32,
    SCOPE_RING_SIDE = SCOPE_SAMPLE_COUNT / 2 - SCOPE_RING_RADIUS - 4,
    SCOPE_RING_TARGET = 150 * SCOPE_X_DIVS,
    SCOPE_RING_WIDE = 125 * SCOPE_X_DIVS,
    SCOPE_RING_MID = 100 * SCOPE_X_DIVS,
    SCOPE_RING_EDGE = 80 * SCOPE_X_DIVS,
};
_Static_assert(SCOPE_RING_EDGE <= SCOPE_RING_SIDE, "edge trigger must fit in half the ring");
static uint16_t scope_record_target = SCOPE_RING_TARGET;
#endif
static int8_t scope_h_value_pos;
static uint8_t scope_h_value_timebase;
static uint8_t scope_measure_param;
static uint16_t scope_measure_mask[2] = {1u, 1u};
enum { MEAS_RECORD, MEAS_SCREEN, MEAS_CURSORS };
static uint8_t scope_measure_gate;
static uint8_t scope_measure_visible = 1;
static uint16_t scope_roll_offset;
typedef struct {
    uint8_t raw[2][SCOPE_SLOW_ROLL_MAX_POINTS];
    uint8_t ranges[SCOPE_SLOW_ROLL_MAX_POINTS];
    uint16_t first, count;
} scope_roll_record_t;
// Triggered ROLL needs a stable front record even when keys, menus or USB
// request a redraw before the next trigger. Free running writes directly.
static scope_roll_record_t roll_front, roll_pending;
#define scope_slow_roll_raw roll_front.raw
#define scope_slow_roll_count roll_front.count
static uint8_t scope_slow_roll_timebase = 0xFFu;
static uint16_t scope_slow_roll_seq = 0xFFFFu;
static uint16_t scope_trigger_offset;
static uint8_t scope_trigger_locked;
enum { SCOPE_PHASE_ONE = 4096 };
static int32_t scope_crossing_q12 = -1;
static uint8_t scope_roll_trigger_pending;
static uint16_t scope_roll_post_left;
static int16_t scope_roll_display_offset;
static scope_column_t scope_after_columns[2][SCOPE_TRACE_MAX_POINTS];
static uint16_t scope_after_count[2];
static uint8_t scope_after_valid[2];
static uint8_t ui_math_menu_visible = 0; // 0 = Hidden, 1 = Displayed on Screen
static uint8_t scope_math_selected;
static uint8_t scope_math_mode = 0; // 0 = OFF, 1 = ON
static uint8_t scope_math_op = 0; // 0 = A+B, 1 = A-B, 2 = B-A
static uint8_t scope_fft_src = 0; // 0 = OFF, 1 = CH1, 2 = CH2, 3 = XY MODE, 4 = BODE
static uint8_t scope_fft_window = 0;  // 0 = HANN, 1 = HAMMING, 2 = BLACKMAN, 3 = RECTANGLE
static uint8_t scope_fft_display = 0; // 0 = NORMAL, 1 = AVERAGING, 2 = MAX HOLD
enum { PLOT_X = 8, PLOT_Y = 28, PLOT_W = 304, PLOT_H = 190, FFT_COLUMNS = PLOT_W - 2 };
static float fft_history[FFT_COLUMNS];
static union {
    fft_peak_t columns[FFT_COLUMNS];
    float bode[FFT_SIZE];
} spectrum;
static struct {
    uint16_t frame, base, count, peak, peak_bin, size, label_ms;
    uint8_t src, window, display, range, probe, timebase;
    float amplitude, hz_per_bin;
    uint32_t peak_label_hz;
} fft_result;
static uint8_t scope_hide_traces = 0; // 0=NONE, 1=CH1, 2=CH2, 3=ALL
static uint32_t bode_start_hz = 100u;
static uint32_t bode_stop_hz = 100000u;
static uint8_t bode_steps = 40u;
static uint8_t bode_start_unit = 0;
static uint8_t bode_stop_unit = 0;
static uint8_t bode_current_step = 0;
static uint8_t bode_is_sweeping = 0;
static uint8_t bode_cursor_sub = 0;  // 0=F (freq), 1=DB, 2=DEG
enum {
    BODE_MAX_STEPS = SETTINGS_BODE_MAX_STEPS,
    BODE_DWELL_FRAMES = 4u,
};
static float bode_gain_db[BODE_MAX_STEPS];
static float bode_phase_deg[BODE_MAX_STEPS];
static uint8_t bode_dwell_frames = 0;
static uint32_t bode_step_freq_hz = 0;
static uint8_t bode_siggen_active = 0;
static uint8_t scope_fft_src_menu_saved = 0;

static uint8_t bode_clamp_steps(uint32_t steps) {
    if (steps < SETTINGS_BODE_MIN_STEPS) return SETTINGS_BODE_MIN_STEPS;
    if (steps > BODE_MAX_STEPS) return BODE_MAX_STEPS;
    return (uint8_t)steps;
}
typedef struct {
    uint8_t valid;
    uint8_t scope_timebase;
    uint8_t trigger_source;
    uint8_t trigger_mode;
    uint8_t ch_enabled[2];
    uint8_t hide_traces;
} bode_saved_state_t;
static bode_saved_state_t bode_saved;
static int32_t dmm_rel_ref_fixed;
static char dmm_hold_value[10];
static const char *dmm_hold_title;
static uint8_t dmm_hold_range_decimals;
static char dmm_hold_unit[6];
static char dmm_rel_unit[6];
static char dmm_rel_value[12];
static char dmm_rel_ref_value[10];
static settings_state_t ui_settings;

static void ui_settings_copy(settings_state_t *dst, const settings_state_t *src) {
    dst->dmm_mode = src->dmm_mode;
    dst->beep_level = src->beep_level;
    dst->brightness_level = src->brightness_level;
    dst->startup_screen = src->startup_screen;
    dst->last_screen = src->last_screen;
    dst->sleep_enabled = src->sleep_enabled;
    dst->scope_timebase = src->scope_timebase;
    dst->scope_display = src->scope_display;
    dst->scope_cursor_mode = src->scope_cursor_mode;
    dst->scope_trigger_source = src->scope_trigger_source;
    dst->scope_trigger_mode = src->scope_trigger_mode;
    dst->scope_trigger_edge = src->scope_trigger_edge;
    dst->scope_trigger_level = src->scope_trigger_level;
    dst->scope_afterglow = src->scope_afterglow;
    dst->scope_active_ch = src->scope_active_ch;
    dst->scope_measure_param = src->scope_measure_param;
    dst->scope_measure_visible = src->scope_measure_visible;
    dst->scope_h_value_pos = src->scope_h_value_pos;
    dst->scope_h_value_timebase = src->scope_h_value_timebase;
    dst->scope_math_mode = src->scope_math_mode;
    dst->scope_math_op = src->scope_math_op;
    dst->scope_fft_src = src->scope_fft_src;
    dst->scope_math_selected = src->scope_math_selected;
    dst->scope_fft_window = src->scope_fft_window;
    dst->scope_fft_display = src->scope_fft_display;
    dst->scope_hide_traces = src->scope_hide_traces;
    dst->siggen_wave = src->siggen_wave;
    dst->siggen_param = src->siggen_param;
    dst->siggen_duty_percent = src->siggen_duty_percent;
    dst->siggen_amp_tenths_v = src->siggen_amp_tenths_v;
    dst->siggen_freq_unit = src->siggen_freq_unit;
    dst->siggen_running = src->siggen_running;
    dst->siggen_freq_hz = src->siggen_freq_hz;
    dst->siggen_sweep_mode = src->siggen_sweep_mode;
    dst->siggen_sweep_ms = src->siggen_sweep_ms;
    dst->siggen_sweep_start_hz = src->siggen_sweep_start_hz;
    dst->siggen_sweep_stop_hz = src->siggen_sweep_stop_hz;
    dst->siggen_fm_mode = src->siggen_fm_mode;
    dst->siggen_fm_source = src->siggen_fm_source;
    dst->siggen_fm_freq_hz = src->siggen_fm_freq_hz;
    dst->bode_start_hz = src->bode_start_hz;
    dst->bode_stop_hz = src->bode_stop_hz;
    dst->bode_steps = src->bode_steps;
    for (uint8_t ch = 0; ch < SETTINGS_SCOPE_CHANNEL_COUNT; ++ch) {
        dst->scope_ch_enabled[ch] = src->scope_ch_enabled[ch];
        dst->scope_probe_x10[ch] = src->scope_probe_x10[ch];
        dst->scope_vdiv[ch] = src->scope_vdiv[ch];
        dst->scope_coupling_dc[ch] = src->scope_coupling_dc[ch];
        dst->scope_ch_pos[ch] = src->scope_ch_pos[ch];
        dst->scope_measure_mask[ch] = src->scope_measure_mask[ch];
        dst->scope_bias_source[ch] = src->scope_bias_source[ch];
#if HW_TARGET_HW40
        dst->scope_scale_source[ch] = src->scope_scale_source[ch];
        for (unsigned b = 0; b < 2; ++b) dst->scope_gain_bits[ch][b] = src->scope_gain_bits[ch][b];
#endif
        for (uint8_t range = 0; range < SETTINGS_SCOPE_RANGE_COUNT; ++range) {
            dst->scope_bias[ch][range] = src->scope_bias[ch][range];
            dst->scope_bias_rate[ch][range] = src->scope_bias_rate[ch][range];
        }
    }
}

enum {
    Y_HEADER = 0,
    H_HEADER = 27,
    Y_BODY = 27,
    H_BODY = 174,
    Y_SOFT = 201,
    H_SOFT = 39,
    SCOPE_SOFTKEY_TOP = Y_SOFT - 4,
    SCOPE_PILL_H = 17,
    SCOPE_MEASURE_ROW_H = SCOPE_PILL_H + 1,
    CHROME_IDLE_MS = 2200,
    SOFTKEY_FLASH_MS = 1400,
    SCOPE_CHANNEL_MENU_MS = 5000,
    SCOPE_MOVE_MENU_MS = SCOPE_CHANNEL_MENU_MS,
    CHARGER_POLL_MS = 1000,
    BATTERY_MEASURE_MS = 10000,
    // The status-bar battery turns amber, then red with an alert icon.
    BATTERY_WARN_PCT = 20,
    STATUS_BATTERY_X = 279,
    BATTERY_LOW_PCT = 10,
    SCOPE_FRAME_MS = 40,
    SCOPE_STUB_FRAME_MS = 90,
    DMM_FAST_RENDER_MS = 80,
    DMM_STATS_ZERO_RESET_SAMPLES = 8,
    // The settings page is a 3-wide grid of tiles with one wide tile on the
    // last line. INFO is that wide tile: it is read-only, so it sits past
    // the selectable rows and the cursor simply never reaches it.
    SETTINGS_ROW_BEEP = 0,
    SETTINGS_ROW_DISPLAY = 1,
    SETTINGS_ROW_START = 2,
    SETTINGS_ROW_SLEEP = 3,
    SETTINGS_ROW_BOOT_EXPORT = 4,
    SETTINGS_ROW_RESET = 5,
    SETTINGS_ROW_INFO = 6,
    SETTINGS_ROW_COUNT = 7,
    SETTINGS_SELECTABLE_COUNT = SETTINGS_ROW_INFO,
    SETTINGS_BOOT_EXPORT_ROW = SETTINGS_ROW_BOOT_EXPORT,
    SETTINGS_GRID_COLUMNS = 3,
    GEN_PREVIEW_CYCLES = 3,
    GEN_DEFERRED_APPLY_MS = 100,
};

enum {
    SCOPE_DISPLAY_YT,
    SCOPE_DISPLAY_ROLL,
    SCOPE_DISPLAY_XY,
    SCOPE_DISPLAY_COUNT,
};

enum {
    SCOPE_CURSOR_OFF,
    SCOPE_CURSOR_TIME,
    SCOPE_CURSOR_LEVEL,
    SCOPE_CURSOR_BODE,
    SCOPE_CURSOR_COUNT,
};


enum {
    DMM_GROUP_VOLTAGE,
    DMM_GROUP_TEST,
    DMM_GROUP_SENSE,
    DMM_GROUP_CURRENT,
    DMM_GROUP_COUNT,
};

static const struct {
    uint8_t count;
    uint8_t modes[4];
} dmm_groups[DMM_GROUP_COUNT] = {
    {3, {DMM_MODE_DCV, DMM_MODE_ACV, DMM_MODE_RES}},
    {2, {DMM_MODE_DIODE, DMM_MODE_CAP}},
    {3, {DMM_MODE_TEMP, DMM_MODE_TEMP_F, DMM_MODE_LIVE}},
    {4, {DMM_MODE_DC_HI_CURR, DMM_MODE_DC_LO_CURR, DMM_MODE_AC_HI_CURR, DMM_MODE_AC_LO_CURR}},
};
static uint8_t dmm_group_choice[DMM_GROUP_COUNT];

enum {
    GEN_PARAM_WAVE,
    GEN_PARAM_FREQ,
    GEN_PARAM_DUTY,
    GEN_PARAM_AMP,
    GEN_PARAM_COUNT,
};

enum {
    SCOPE_PARAM_VIEW,
    SCOPE_PARAM_ENABLE,
    SCOPE_PARAM_PROBE,
    SCOPE_PARAM_GAIN,
    SCOPE_PARAM_COUPLING,
    SCOPE_PARAM_ZERO,
    SCOPE_PARAM_POSITION,
    SCOPE_PARAM_TIME,
    SCOPE_PARAM_TRIGGER,
    SCOPE_PARAM_CURSOR,
    SCOPE_PARAM_TRIG_SOURCE,
    SCOPE_PARAM_TRIG_LEVEL,
    SCOPE_PARAM_TRIG_TYPE,
    SCOPE_PARAM_TRIG_EDGE,
    SCOPE_PARAM_MEASURE,
    SCOPE_PARAM_COUNT,
};

enum {
    SCOPE_TRIGGER_AUTO,
    SCOPE_TRIGGER_NORMAL,
    SCOPE_TRIGGER_SINGLE,
    SCOPE_TRIGGER_FREE,
    SCOPE_TRIGGER_COUNT,
};
_Static_assert(SCOPE_TRIGGER_COUNT == (int)SETTINGS_SCOPE_TRIGGER_COUNT,
               "UI and saved trigger modes must match");

enum {
    SCOPE_MEASURE_VPP,
    SCOPE_MEASURE_VMAX,
    SCOPE_MEASURE_VMIN,
    SCOPE_MEASURE_VAVG,
    SCOPE_MEASURE_VRMS,
    SCOPE_MEASURE_FREQ,
    SCOPE_MEASURE_PERIOD,
    SCOPE_MEASURE_DUTY,
    SCOPE_MEASURE_HIGH,
    SCOPE_MEASURE_LOW,
    SCOPE_MEASURE_AC_RMS,
    SCOPE_MEASURE_RISE,
    SCOPE_MEASURE_FALL,
    SCOPE_MEASURE_COUNT,
};
_Static_assert((int)SCOPE_MEASURE_COUNT == (int)SETTINGS_SCOPE_MEASURE_COUNT, "measurement storage");

// Both render passes, damage tracking and trigger placement share the same rows.
typedef struct {
    char value[16];
    uint16_t width;
    uint8_t measure;
} scope_readout_t;

static struct {
    scope_readout_t row[2][SETTINGS_SCOPE_MAX_READOUTS];
    uint16_t changed[2], mask[2], widest[2];
    uint16_t delay_ms, frame;
    uint8_t count[2], layout_changed, gate, probes, pending;
} scope_readouts;

// Screen labels, with the SI prefixes spelled properly: "US" is not a unit
// and "MS" could be read as megaseconds. Display only -- the USB protocol
// uses scope_timebases_short[] below, which keeps its own spelling.
static const char *const scope_timebases[] = {
    "50ns", "100ns", "200ns", "500ns", "1us", "2us", "5us",
    "10us", "20us", "50us", "100us", "200us", "500us",
    "1ms", "2ms", "5ms", "10ms", "20ms", "50ms",
    "100ms", "200ms", "500ms", "1s", "2s", "5s", "10s",
};
static const char *const scope_timebases_short[] = {
    "50N", "100N", "200N", "500N", "1U", "2U", "5U",
    "10U", "20U", "50U", "100U", "200U", "500U",
    "1M", "2M", "5M", "10M", "20M", "50M",
    "100M", "200M", "500M", "1S", "2S", "5S", "10S",
};
_Static_assert(sizeof(scope_timebases_short) / sizeof(scope_timebases_short[0]) == SCOPE_TIMEBASE_COUNT, "USB timebases");
_Static_assert(sizeof(scope_timebases) / sizeof(scope_timebases[0]) == SCOPE_TIMEBASE_COUNT, "UI timebases");
// Sent over USB, where the host has parsed this spelling since before we
// touched it. The screen uses the tables below instead.
static const char *const scope_vdivs_short[] = {
    "20M", "50M", "100M", "200M", "500M", "1V", "2V", "5V", "10V",
};
static const char *const scope_vdivs_x10_short[] = {
    "200M", "500M", "1V", "2V", "5V", "10V", "20V", "50V", "100V",
};
// Shown on screen, kept in two pieces so the bar can shrink the unit on
// its own when the pair will not fit. See draw_scope_channel_range().
static const char *const scope_vdiv_value[] = {
    "20", "50", "100", "200", "500", "1", "2", "5", "10",
};
static const char *const scope_vdiv_unit[] = {
    "mV", "mV", "mV", "mV", "mV", "V", "V", "V", "V",
};
static const char *const scope_vdiv_x10_value[] = {
    "200", "500", "1", "2", "5", "10", "20", "50", "100",
};
static const char *const scope_vdiv_x10_unit[] = {
    "mV", "mV", "V", "V", "V", "V", "V", "V", "V",
};
static const uint32_t scope_vdiv_base_mv[] = {20u, 50u, 100u, 200u, 500u, 1000u, 2000u, 5000u, 10000u};
static const uint16_t scope_vdiv_range_code[] = {1000u, 400u, 200u, 100u, 40u, 20u, 10u, 4u, 2u};
enum {
    SCOPE_VDIV_COUNT = sizeof(scope_vdiv_base_mv) / sizeof(scope_vdiv_base_mv[0]),
    SCOPE_ADC_MV_NUMERATOR = 754,
    SCOPE_TRIGGER_RAW_MIN = 12,
    SCOPE_TRIGGER_RAW_MAX = 243,
};
static const char *const scope_display_labels[] = {"Y-T", "ROLL", "X-Y"};
static const char *const scope_display_short[] = {"YT", "ROLL", "XY"};
static const char *const scope_cursor_labels[] = {"CUR OFF", "T CUR", "Y CUR", "B CUR"};
static const char *const scope_cursor_short[] = {"OFF", "T", "Y", "B"};
static const char *const scope_trigger_short[] = {"AUTO", "NORM", "SNGL", "FREE"};
static const char *const scope_param_labels[] = {
    "VIEW", "ON", "PROBE", "V/DIV", "COUP", "ZERO", "POS", "TIME", "TRIG", "CUR",
    "SRC", "LEVEL", "MODE", "EDGE", "MEAS",
};
static const uint8_t scope_global_param_order[] = {
    SCOPE_PARAM_POSITION,
    SCOPE_PARAM_CURSOR,
    SCOPE_PARAM_TRIGGER,
    SCOPE_PARAM_MEASURE,
};
static const uint8_t scope_channel_param_order[] = {
    SCOPE_PARAM_ENABLE,
    SCOPE_PARAM_PROBE,
    SCOPE_PARAM_COUPLING,
    SCOPE_PARAM_GAIN,
};
static const uint8_t scope_trigger_param_order[] = {
    SCOPE_PARAM_TRIG_SOURCE,
    SCOPE_PARAM_TRIG_EDGE,
    SCOPE_PARAM_TRIG_TYPE,
    SCOPE_PARAM_TRIG_LEVEL,
};
static const uint8_t gen_wave_order[] = {
    SIGGEN_WAVE_SINE,
    SIGGEN_WAVE_SQUARE,
    SIGGEN_WAVE_TRIANGLE,
    SIGGEN_WAVE_FULL,
    SIGGEN_WAVE_HALF,
    SIGGEN_WAVE_NOISE,
    SIGGEN_WAVE_DC,
    SIGGEN_WAVE_ARBITRARY,
    SIGGEN_WAVE_SAW,
    SIGGEN_WAVE_POS_STEP,
    SIGGEN_WAVE_REV_STEP,
    SIGGEN_WAVE_EXP_RISE,
    SIGGEN_WAVE_EXP_FALL,
    SIGGEN_WAVE_MULTI_AUDIO,
    SIGGEN_WAVE_SINKER_PULSE,
    SIGGEN_WAVE_LORENTZ,
};
static const char *const gen_param_labels[] = {"WAVE", "FREQ", "DUTY", "AMP"};
// One table for the frequency units. Five places used to declare their
// own copy, which is how "KHZ" survived in some of them long after the
// rest of the screen had learned to spell it.
static const char *const freq_unit_labels[] = {"Hz", "kHz", "MHz"};
static const char *const startup_labels[] = {"MENU", "DMM", "SCOPE", "GEN"};
static const char *const beep_level_labels[] = {"OFF", "LOW", "MEDIUM", "HIGH", "MAX"};
static const char *const brightness_level_labels[] = {"DIM", "LOW", "MEDIUM", "HIGH", "BRIGHT"};
static const char *const sleep_labels[] = {"OFF", "10 MIN", "20 MIN", "30 MIN"};
static const uint8_t beep_level_percent[SETTINGS_LEVEL_COUNT] = {0, 10, 50, 75, 100};
static const uint8_t brightness_level_percent[SETTINGS_LEVEL_COUNT] = {20, 40, 60, 80, 100};

static const int8_t scope_sine_lut[64] = {
    0, 6, 13, 19, 25, 31, 36, 41,
    45, 49, 53, 56, 59, 61, 63, 64,
    64, 64, 63, 61, 59, 56, 53, 49,
    45, 41, 36, 31, 25, 19, 13, 6,
    0, -6, -13, -19, -25, -31, -36, -41,
    -45, -49, -53, -56, -59, -61, -63, -64,
    -64, -64, -63, -61, -59, -56, -53, -49,
    -45, -41, -36, -31, -25, -19, -13, -6,
};

static void dmm_pause_for_menu_overlay(void);
static void dmm_apply_selected_mode(uint8_t mode);
static uint8_t dmm_text_decimals(const char *text);
static int32_t dmm_pow10(uint8_t n);
static void dmm_format_fixed(int32_t value, uint8_t stored, uint8_t shown, uint8_t trim, char out[12]);
static void gen_prepare_state(void);
static uint32_t gen_get_current_sweep_freq(void);
static void gen_apply(void);
static void gen_stop(void);
static void gen_normalize_param(void);
static void draw_gen_param_row(uint16_t x, uint16_t y);
static void draw_scope_param_row(uint16_t x, uint16_t y);
static void draw_scope_channel_param_row(uint16_t x, uint16_t y);
static void draw_scope_trigger_param_row(uint16_t x, uint16_t y);
static uint16_t scope_channel_color(uint8_t ch);
static uint32_t scope_vdiv_mv_for_channel(uint8_t idx);
static uint16_t scope_range_code_for_channel(uint8_t idx);
static uint32_t scope_vdiv_mv(void);
static int32_t scope_raw_delta_mv(uint8_t idx, uint8_t raw);
static int32_t scope_signed_round_div(int32_t value, int32_t divisor);
static void scope_format_signed_mv(char out[11], int32_t mv);
static uint16_t scope_visible_sample_count(void);
static int32_t scope_h_pos_sample_offset(void);
static uint16_t scope_capture_window_start(void);
static uint16_t scope_trigger_screen_sample_pos(void);
static void scope_format_delta_time(char out[14]);
static void scope_format_delta_level(char out[14]);
static void scope_step_measure_param(int8_t dir);
static void scope_toggle_measure_for_channel(uint8_t idx);
static uint32_t scope_timebase_unit_ns_value(void);
static uint32_t scope_sample_period_ns(void);
static float scope_sample_interval_ns(void);
static int8_t scope_clamp_channel_pos(uint8_t idx, int16_t pos);
static float scope_estimate_freq_hz_window(uint8_t idx, uint16_t start, uint16_t end, uint8_t min_raw, uint8_t max_raw);
static void scope_auto_zero_begin(uint8_t mask);
static uint8_t scope_auto_zero_tick(uint32_t elapsed_ms);
static void scope_auto_cancel(void);
static void scope_auto_timeout_service(void);
static void scope_auto_setup_request(uint8_t mask);
static uint8_t scope_auto_time_service(void);
static void scope_auto_channel_request(uint8_t mask);
static void scope_auto_channel_service(void);
static uint8_t scope_auto_channel_tune_vdiv(uint8_t idx);
static void ui_apply_saved_runtime_settings(void);
static uint8_t scope_any_menu_open(void);
static uint8_t scope_softkey_menu_open(void);
static void scope_clear_menus(void);
static void scope_trace_invalidate(void);
static void scope_clear_hold_zoom(void);
static void scope_apply_settings_keep_frame(uint8_t keep_frame);
static void scope_apply_settings(void);
static void ui_render_scope_frame(void);
static uint32_t bode_step_freq_for(uint8_t step, uint8_t total_steps);
static uint8_t bode_auto_timebase(uint32_t freq_hz);
static void bode_begin_sweep(void);
static void bode_shutdown(uint8_t restore_scope_hw);
static void bode_apply_step_freq(void);
static uint8_t bode_measure_step(uint8_t step);
static void bode_sweep_service(void);
static uint16_t bode_extract_channel(uint8_t target_ch, float *dst);
static void scope_fft_src_apply_from(uint8_t old_src, uint8_t new_src);
static void ui_draw_bode(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh);

static uint16_t mode_accent(void) {
    if (ui.mode == UI_MODE_SCOPE) {
        return C_SCOPE;
    }
    if (ui.mode == UI_MODE_GEN) {
        return C_GEN;
    }
    return C_DMM;
}

static uint32_t gen_freq_unit_multiplier(uint8_t unit) {
    if (unit == 2u) {
        return 1000000u;
    }
    if (unit == 1u) {
        return 1000u;
    }
    return 1u;
}

static uint32_t freq_clamp_display(uint32_t hz, uint8_t unit) {
    uint32_t mult = gen_freq_unit_multiplier(unit);
    if (!mult) return 1u;
    uint32_t value = hz / mult;
    uint32_t max_val = GEN_MAX_FREQ_HZ / mult;
    if (max_val > 9999u) max_val = 9999u;
    if (value < 1u) return 1u;
    if (value > max_val) return max_val;
    return value;
}

static uint16_t gen_freq_unit_max_value(uint8_t unit) {
    uint32_t max_value = GEN_MAX_FREQ_HZ / gen_freq_unit_multiplier(unit);

    if (max_value < 1u) {
        return 1u;
    }
    if (max_value > 9999u) {
        return 9999u;
    }
    return (uint16_t)max_value;
}

static void freq_sync_display_unit(uint8_t *unit, uint32_t hz) {
    if (*unit >= GEN_FREQ_UNIT_COUNT) {
        *unit = 0;
    }
    while (*unit + 1u < GEN_FREQ_UNIT_COUNT &&
           hz > (uint32_t)gen_freq_unit_max_value(*unit) * gen_freq_unit_multiplier(*unit)) {
        ++*unit;
    }
}

static void format_gen_freq_digits(char out[GEN_FREQ_EDIT_DIGITS + 1u]) {
    uint32_t hz = ui.gen_freq_hz;
    out[GEN_FREQ_EDIT_DIGITS] = 0;
    for (uint8_t i = GEN_FREQ_EDIT_DIGITS; i > 0; --i) {
        out[i - 1u] = (char)('0' + hz % 10u);
        hz /= 10u;
    }
}

static uint8_t battery_display_full(void) {
    return battery_percent() >= 100u;
}

static uint8_t battery_charge_indicator_visible(void) {
    return battery_is_charging();
}

static void battery_snapshot_store(void) {
    battery_snapshot.valid = 1;
    battery_snapshot.pct = battery_percent();
    battery_snapshot.charging = battery_is_charging();
    battery_snapshot.full = battery_display_full();
    battery_snapshot.usb_configured = usb_cdc_is_configured();
    battery_snapshot.generator = gen_running || gen_output_applied;
}

static uint8_t battery_snapshot_changed(void) {
    uint8_t pct = battery_percent();
    uint8_t charging = battery_is_charging();
    uint8_t full = battery_display_full();
    uint8_t usb_configured = usb_cdc_is_configured();
    uint8_t generator = gen_running || gen_output_applied;

    if (!battery_snapshot.valid ||
        pct != battery_snapshot.pct ||
        charging != battery_snapshot.charging ||
        full != battery_snapshot.full ||
        usb_configured != battery_snapshot.usb_configured || generator != battery_snapshot.generator) {
        battery_snapshot.valid = 1;
        battery_snapshot.pct = pct;
        battery_snapshot.charging = charging;
        battery_snapshot.full = full;
        battery_snapshot.usb_configured = usb_configured;
        battery_snapshot.generator = generator;
        return 1;
    }
    return 0;
}

static const char *fw_update_status_text(const fw_update_status_t *status) {
    if (status->state == FW_UPDATE_STATE_STAGING) {
        return "RECEIVING";
    }
    if (status->state == FW_UPDATE_STATE_READY) {
        return "READY TO FLASH";
    }
    if (status->state == FW_UPDATE_STATE_APPLYING) {
        return "FLASHING";
    }
    if (status->state == FW_UPDATE_STATE_ERROR) {
        if (status->error == FW_UPDATE_ERR_VECTOR) {
            return "NOT A FIRMWARE FILE";
        }
        if (status->error == FW_UPDATE_ERR_RANGE) {
            return "FILE TOO LARGE";
        }
        if (status->error == FW_UPDATE_ERR_FLASH) {
            return "FLASH WRITE FAILED";
        }
        if (status->error == FW_UPDATE_ERR_ORDER) {
            return "TRANSFER INCOMPLETE";
        }
        if (status->error == FW_UPDATE_ERR_BATTERY) {
            return "BATTERY TOO LOW";
        }
        if (status->error == FW_UPDATE_ERR_LOGO_BACKUP) {
            return "LOGO BACKUP FAILED";
        }
        return "UPDATE ERROR";
    }
    return "";
}

static uint8_t ui_fw_update_overlay_tick(const fw_update_status_t *status, uint32_t elapsed_ms) {
    if (status->sequence != ui_fw_update_sequence) {
        ui_fw_update_sequence = status->sequence;
        ui_fw_update_error_ms = status->state == FW_UPDATE_STATE_ERROR ? FW_UPDATE_ERROR_OVERLAY_MS : 0;
        return 1;
    }
    if (!ui_fw_update_error_ms) {
        return 0;
    }
    if (elapsed_ms >= ui_fw_update_error_ms) {
        ui_fw_update_error_ms = 0;
        return 1;
    }
    ui_fw_update_error_ms = (uint16_t)(ui_fw_update_error_ms - elapsed_ms);
    return 0;
}

// Redrawn as rounded dialogs further down, next to the other modern UI.
static void draw_fw_update_overlay(uint16_t bg);
static void draw_screenshot_overlay(uint16_t bg);

static uint8_t dmm_mode_group(uint8_t mode, uint8_t *choice) {
    if (mode == DMM_MODE_CONT) mode = DMM_MODE_DIODE;
    for (uint8_t group = 0; group < DMM_GROUP_COUNT; ++group) {
        for (uint8_t i = 0; i < dmm_groups[group].count; ++i) {
            if (dmm_groups[group].modes[i] == mode) {
                if (choice) *choice = i;
                return group;
            }
        }
    }
    return DMM_GROUP_COUNT;
}

static uint8_t dmm_is_temperature(uint8_t mode) {
    return mode == DMM_MODE_TEMP || mode == DMM_MODE_TEMP_F;
}

static uint8_t dmm_wire_mode_for_ui(uint8_t mode) {
    return mode == DMM_MODE_TEMP_F ? DMM_MODE_TEMP : mode;
}

static uint8_t scope_safe_display(void) {
    return ui.scope_display < SCOPE_DISPLAY_COUNT ? ui.scope_display : SCOPE_DISPLAY_YT;
}

static uint8_t scope_safe_cursor(void) {
    return ui.scope_cursor_mode < SCOPE_CURSOR_COUNT ? ui.scope_cursor_mode : SCOPE_CURSOR_OFF;
}

static uint8_t scope_safe_timebase(void) {
    return ui.scope_timebase < SCOPE_TIMEBASE_COUNT ? ui.scope_timebase : SCOPE_TIMEBASE_DEFAULT;
}

static uint8_t scope_view_timebase(void) {
    return scope_hold_view.count ? scope_hold_view.timebase : scope_safe_timebase();
}

static uint8_t scope_frame_held(void) {
    return !ui.running && scope_frame_valid;
}

static uint8_t scope_slow_roll_active(void) {
    return ui.scope_display == SCOPE_DISPLAY_YT &&
           scope_safe_timebase() >= SCOPE_SLOW_ROLL_TIMEBASE_START;
}

#if LEGACY_RING_TRIGGER
static uint8_t scope_peak_available(void) {
    // At 50 us/div even the densest record gives the FPGA more than
    // 16 fabric clocks per byte for snapshot, selection and RAM write.
    return ui.scope_display == SCOPE_DISPLAY_YT && !scope_slow_roll_active() &&
           scope_timebase_unit_ns[scope_safe_timebase()] >= 5000u &&
           !scope_fft_src && !scope_math_mode && !scope_auto_time_active &&
           !scope_auto_channel_mask && !scope_auto_zero_active && !bode_is_sweeping;
}

static uint8_t scope_peak_active(void) {
    return scope_peak_requested && scope_peak_available();
}

static uint8_t scope_desired_channel(void) {
    if (scope_ch_enabled[0] == scope_ch_enabled[1] ||
        ui.scope_display != SCOPE_DISPLAY_YT || scope_slow_roll_active() ||
        scope_peak_active() || scope_fft_src >= 3u || scope_math_mode ||
        scope_auto_time_active || scope_auto_channel_mask || scope_auto_zero_active ||
        bode_is_sweeping) return 0;
    return scope_ch_enabled[0] ? 1u : 2u;
}
#endif

static const char *scope_title(void) {
#if LEGACY_RING_TRIGGER
    if (scope_frame_held() ? scope_frame_peak : scope_peak_active()) return "Scope: PEAK";
#endif
    return "Oscilloscope";
}

// Only the legacy Y-T ring owns a DMA back bank and a hardware trigger.
// Timer ROLL, autoset, calibration and Bode own their respective arm sequences.
static uint8_t scope_live_ring(void) {
    return LEGACY_RING_TRIGGER && !SCOPE_UI_SAFE_STUB && ui.mode == UI_MODE_SCOPE &&
           ui.running && ui.overlay == UI_OVERLAY_NONE && ui.scope_display == SCOPE_DISPLAY_YT &&
           !scope_slow_roll_active() && !scope_auto_time_active && !scope_auto_channel_mask &&
           !scope_auto_zero_active && !bode_is_sweeping;
}

static void scope_slow_roll_reset(void) {
    roll_front.count = roll_front.first = 0;
    roll_pending.count = roll_pending.first = 0;
    scope_slow_roll_timebase = scope_safe_timebase();
    scope_slow_roll_seq = 0xFFFFu;
    scope_roll_trigger_pending = 0;
    scope_roll_post_left = 0;
    scope_roll_display_offset = 0;
    for (uint16_t i = 0; i < SCOPE_SLOW_ROLL_MAX_POINTS; ++i) {
        scope_slow_roll_raw[0][i] = 128;
        scope_slow_roll_raw[1][i] = 128;
        roll_front.ranges[i] = 0;
    }
}

static uint16_t roll_index(const scope_roll_record_t *record, uint16_t i) {
    i += record->first;
    return i < SCOPE_SLOW_ROLL_MAX_POINTS ? i : i - SCOPE_SLOW_ROLL_MAX_POINTS;
}

static uint8_t roll_gap(uint16_t i) {
    return roll_front.ranges[roll_index(&roll_front, i)] == SCOPE_ROLL_GAP;
}

static void scope_roll_trigger_reset(void) {
    scope_roll_trigger_pending = 0;
    scope_roll_post_left = 0;
    roll_pending.count = roll_pending.first = 0;
}

static void scope_trigger_reset(void) {
    scope_paint_pending = 0;
    scope_auto_sweep = SWEEP_IDLE;
    scope_trigger_locked = 0;
    // A trigger configuration change must not mix the previous series into
    // the next readout, but its last complete record remains displayable.
    scope_measure_hist_pos = 0;
    for (unsigned ch = 0; ch < 2; ++ch) {
        scope_smooth_mean[ch] = scope_levels[ch].mean;
        scope_smooth_square[ch] = scope_levels[ch].mean_square;
        for (unsigned i = 0; i < SCOPE_MEASURE_WINDOW; ++i)
            scope_measure_freq_hist[ch][i] = 0;
    }
    scope_freq_window.known = 0;
    scope_roll_trigger_reset();
}

static uint8_t scope_safe_vdiv(void) {
    uint8_t idx = ui.active_ch == 2u ? 1u : 0u;

    return scope_vdiv_ch[idx] < SCOPE_VDIV_COUNT ? scope_vdiv_ch[idx] : 0u;
}

static uint8_t scope_enabled_channel(void) {
    uint8_t ch = ui.active_ch == 2u;
    if (scope_ch_enabled[ch]) return ch;
    ch ^= 1u;
    return scope_ch_enabled[ch] ? ch : SETTINGS_SCOPE_CHANNEL_COUNT;
}

static uint8_t scope_direct_vdiv_channel(void) {
    if (!ui.running || ui.scope_display == SCOPE_DISPLAY_XY || scope_fft_src ||
        ui_math_menu_visible || scope_any_menu_open()) return SETTINGS_SCOPE_CHANNEL_COUNT;
    return scope_enabled_channel();
}

static uint8_t scope_channel_range_index(uint8_t idx) {
    if (idx >= SETTINGS_SCOPE_CHANNEL_COUNT) {
        idx = 0;
    }
    return scope_vdiv_ch[idx] < SETTINGS_SCOPE_RANGE_COUNT ? scope_vdiv_ch[idx] : 0u;
}

#if !SCOPE_UI_SAFE_STUB
static uint16_t scope_bias_dac_for_channel(uint8_t idx) {
    uint8_t range = scope_channel_range_index(idx);
    int32_t dac = (int32_t)ui_settings.scope_bias[idx][range] +
                  ((int32_t)ui_settings.scope_bias_rate[idx][range] * scope_zero_offset[idx]) / 100;

    if (dac < 0) {
        return 0;
    }
    if (dac > 4095) {
        return 4095;
    }
    return (uint16_t)dac;
}
#endif

static uint8_t scope_param_in_order(const uint8_t *order, uint8_t count, uint8_t param) {
    for (uint8_t i = 0; i < count; ++i) {
        if (order[i] == param) {
            return 1;
        }
    }
    return 0;
}

static uint8_t scope_param_is_channel(uint8_t param) {
    return scope_param_in_order(scope_channel_param_order,
                                (uint8_t)sizeof(scope_channel_param_order),
                                param);
}

static uint8_t scope_param_is_trigger(uint8_t param) {
    return scope_param_in_order(scope_trigger_param_order,
                                (uint8_t)sizeof(scope_trigger_param_order),
                                param);
}

static uint8_t scope_trigger_param_enabled(uint8_t param) {
    return ui.scope_trigger_mode != SCOPE_TRIGGER_FREE || param == SCOPE_PARAM_TRIG_TYPE;
}

static uint8_t scope_param_is_global(uint8_t param) {
    return scope_param_in_order(scope_global_param_order,
                                (uint8_t)sizeof(scope_global_param_order),
                                param);
}

static uint16_t scope_measure_bit(uint8_t measure) {
    if (measure >= SCOPE_MEASURE_COUNT) {
        measure = SCOPE_MEASURE_VPP;
    }
    return (uint16_t)(1u << measure);
}

static uint16_t scope_measure_valid_mask(void) {
    return (uint16_t)((1u << SCOPE_MEASURE_COUNT) - 1u);
}

static uint8_t scope_measure_enabled_count(uint8_t ch) {
    if (ch >= 2u) return 0;
    return (uint8_t)__builtin_popcount(scope_measure_mask[ch] & scope_measure_valid_mask());
}

static uint8_t scope_measure_enabled_for(uint8_t idx, uint8_t measure) {
    if (idx >= 2u) {
        idx = 0;
    }
    return (scope_measure_mask[idx] & scope_measure_bit(measure)) ? 1u : 0u;
}

static uint8_t scope_trigger_source_index(void) {
    return ui.scope_trigger_source == 2u ? 1u : 0u;
}

static void scope_sanitize_state(void) {
    ui.scope_display = scope_safe_display();
    ui.scope_cursor_mode = scope_safe_cursor();
    ui.scope_timebase = scope_safe_timebase();
    if (ui.scope_cursor_sel > 1u) {
        ui.scope_cursor_sel = 0;
    }
    if (ui.scope_param >= SCOPE_PARAM_COUNT) {
        ui.scope_param = SCOPE_PARAM_POSITION;
    }
    ui.scope_channel_menu = ui.scope_channel_menu ? 1u : 0u;
    ui.scope_trigger_menu = ui.scope_trigger_menu ? 1u : 0u;
    ui.scope_measure_menu = ui.scope_measure_menu ? 1u : 0u;
    ui.scope_cursor_menu = ui.scope_cursor_menu ? 1u : 0u;
    if (ui.scope_cursor_menu_sel < SCOPE_CURSOR_MENU_MODE ||
        ui.scope_cursor_menu_sel > SCOPE_CURSOR_MENU_SECOND) {
        ui.scope_cursor_menu_sel = SCOPE_CURSOR_MENU_MODE;
    }
    ui.scope_move_mode = ui.scope_move_mode ? 1u : 0u;
    if (ui.scope_move_sel > SCOPE_MOVE_SEL_ZERO) {
        ui.scope_move_sel = SCOPE_MOVE_SEL_CHANNEL;
    }
    if (ui.scope_channel_menu) {
        ui.scope_trigger_menu = 0;
        ui.scope_measure_menu = 0;
        ui.scope_cursor_menu = 0;
        ui.scope_move_mode = 0;
        if (!scope_param_is_channel(ui.scope_param)) {
            ui.scope_param = SCOPE_PARAM_ENABLE;
        }
    } else if (ui.scope_trigger_menu) {
        ui.scope_measure_menu = 0;
        ui.scope_cursor_menu = 0;
        ui.scope_move_mode = 0;
        if (!scope_param_is_trigger(ui.scope_param) || !scope_trigger_param_enabled(ui.scope_param)) {
            ui.scope_param = SCOPE_PARAM_TRIG_TYPE;
        }
    } else if (ui.scope_measure_menu) {
        ui.scope_cursor_menu = 0;
        ui.scope_move_mode = 0;
        ui.scope_param = SCOPE_PARAM_MEASURE;
        if (ui.scope_measure_menu_sel >= SCOPE_MEASURE_MENU_COUNT) {
            ui.scope_measure_menu_sel = SCOPE_MEASURE_MENU_VALUE;
        }
    } else if (ui.scope_cursor_menu) {
        ui.scope_move_mode = 0;
        ui.scope_param = SCOPE_PARAM_CURSOR;
    } else if (!scope_param_is_global(ui.scope_param)) {
        ui.scope_param = SCOPE_PARAM_POSITION;
    }
    if (!scope_any_menu_open()) {
        ui.scope_move_menu_ms = 0;
    }
    if (ui.scope_trigger_source < 1u || ui.scope_trigger_source > 2u) {
        ui.scope_trigger_source = 1;
    }
    if (ui.scope_trigger_mode >= SCOPE_TRIGGER_COUNT) {
        ui.scope_trigger_mode = SCOPE_TRIGGER_AUTO;
    }
    if (scope_measure_param >= SCOPE_MEASURE_COUNT) {
        scope_measure_param = SCOPE_MEASURE_VPP;
    }
    if (scope_measure_gate == MEAS_CURSORS && (ui.scope_cursor_mode != SCOPE_CURSOR_TIME ||
        ui.scope_display != SCOPE_DISPLAY_YT || scope_fft_src)) scope_measure_gate = MEAS_SCREEN;
    if (scope_hide_traces >= 4u ||
        (scope_hide_traces == 3u && !scope_math_mode && !scope_fft_src)) {
        scope_hide_traces = 0u;
    }
    scope_measure_mask[0] &= scope_measure_valid_mask();
    scope_measure_mask[1] &= scope_measure_valid_mask();
    if (ui.scope_trigger_level < SCOPE_TRIGGER_RAW_MIN) {
        ui.scope_trigger_level = SCOPE_TRIGGER_RAW_MIN;
    } else if (ui.scope_trigger_level > SCOPE_TRIGGER_RAW_MAX) {
        ui.scope_trigger_level = SCOPE_TRIGGER_RAW_MAX;
    }
    ui.scope_trigger_edge = ui.scope_trigger_edge ? 1u : 0u;
    if (ui.active_ch < 1u || ui.active_ch > 2u) {
        ui.active_ch = 1;
    }
    for (uint8_t i = 0; i < 2u; ++i) {
        scope_ch_enabled[i] = scope_ch_enabled[i] ? 1u : 0u;
        scope_probe_x10[i] = scope_probe_x10[i] ? 1u : 0u;
        if (scope_vdiv_ch[i] >= SCOPE_VDIV_COUNT) {
            scope_vdiv_ch[i] = 0;
        }
        if (scope_cursor_time_value[i] < -128) {
            scope_cursor_time_value[i] = -128;
        } else if (scope_cursor_time_value[i] > 127) {
            scope_cursor_time_value[i] = 127;
        }
        if (scope_cursor_timebase[i] >= SCOPE_TIMEBASE_COUNT) {
            scope_cursor_timebase[i] = scope_safe_timebase();
        }
        scope_coupling_dc[i] = scope_coupling_dc[i] ? 1u : 0u;
        if (scope_zero_offset[i] < -100) {
            scope_zero_offset[i] = -100;
        } else if (scope_zero_offset[i] > 100) {
            scope_zero_offset[i] = 100;
        }
    }
    ui.scope_vdiv = scope_safe_vdiv();
    for (uint8_t i = 0; i < 2u; ++i) {
        scope_ch_pos[i] = scope_clamp_channel_pos(i, scope_ch_pos[i]);
    }
    if (scope_h_pos < -SCOPE_H_POS_LIMIT) {
        scope_h_pos = -SCOPE_H_POS_LIMIT;
    } else if (scope_h_pos > SCOPE_H_POS_LIMIT) {
        scope_h_pos = SCOPE_H_POS_LIMIT;
    }
    if (scope_h_value_pos < -SCOPE_H_POS_LIMIT) {
        scope_h_value_pos = -SCOPE_H_POS_LIMIT;
    } else if (scope_h_value_pos > SCOPE_H_POS_LIMIT) {
        scope_h_value_pos = SCOPE_H_POS_LIMIT;
    }
    if (scope_h_value_timebase >= SCOPE_TIMEBASE_COUNT) {
        scope_h_value_timebase = scope_safe_timebase();
    }
}

static const char *scope_display_label(void) {
    return scope_display_labels[scope_safe_display()];
}

static const char *scope_cursor_label(void) {
    uint8_t mode = scope_safe_cursor();

    if (scope_fft_src == 4u && mode == SCOPE_CURSOR_BODE) {
        if (bode_cursor_sub == 0u) return "F CUR";
        if (bode_cursor_sub == 1u) return "DB CUR";
        return "PH CUR";
    }
    if ((scope_fft_src == 1u || scope_fft_src == 2u) && mode == SCOPE_CURSOR_TIME) {
        return "F CUR";
    }
    return scope_cursor_labels[mode];
}

static const char *scope_cursor_chip_label(void) {
    uint8_t mode = scope_safe_cursor();

    if (scope_fft_src == 4u && mode == SCOPE_CURSOR_BODE) {
        if (bode_cursor_sub == 1u) return "DB";
        if (bode_cursor_sub == 2u) return "DEG";
        return "F";
    }
    if ((scope_fft_src == 1u || scope_fft_src == 2u) && mode == SCOPE_CURSOR_TIME) {
        return "F";
    }
    return scope_cursor_short[mode];
}

static const char *scope_timebase_label(void) {
    return scope_timebases[scope_view_timebase()];
}

static const char *scope_timebase_chip_label(void) {
    return scope_timebases_short[scope_view_timebase()];
}

// The same range for the eye rather than for the host: "500mV", not the
// "500M" that reads as five hundred megavolts.
static void scope_vdiv_display(uint8_t idx, const char **value, const char **unit) {
    uint8_t vdiv;

    if (idx >= 2u) {
        idx = 0;
    }
    vdiv = scope_vdiv_ch[idx] < SCOPE_VDIV_COUNT ? scope_vdiv_ch[idx] : 0u;
    if (scope_probe_x10[idx]) {
        *value = scope_vdiv_x10_value[vdiv];
        *unit = scope_vdiv_x10_unit[vdiv];
    } else {
        *value = scope_vdiv_value[vdiv];
        *unit = scope_vdiv_unit[vdiv];
    }
}

enum {
    // What the bottom bar has for one channel before the next field
    // starts. Eight characters at scale 2, and no wrapping: a range that
    // overflows writes over the timebase beside it.
    SCOPE_RANGE_FIELD_W = 96,
};

static const char *scope_vdiv_menu_label(void) {
    static char label[8];
    const char *value;
    const char *unit;

    scope_vdiv_display(ui.active_ch == 2u ? 1u : 0u, &value, &unit);
    ui_text_copy(label, value, sizeof(label));
    ui_text_append(label, unit, sizeof(label));
    return label;
}

static const char *scope_vdiv_chip_label_for_channel(uint8_t idx) {
    uint8_t vdiv;

    if (idx >= 2u) {
        idx = 0;
    }
    vdiv = scope_vdiv_ch[idx] < SCOPE_VDIV_COUNT ? scope_vdiv_ch[idx] : 0u;
    return scope_probe_x10[idx] ? scope_vdivs_x10_short[vdiv] : scope_vdivs_short[vdiv];
}

static void draw_scope_scale_status(uint16_t y, uint16_t bg);
static void draw_scope_status_scale(void);
static int16_t ui_draw_keycap(int16_t x, int16_t y, const char *icon, const char *word, uint16_t under);

static const char *scope_channel_enable_label(void) {
    return scope_ch_enabled[ui.active_ch == 2u ? 1u : 0u] ? "ON" : "OFF";
}

static const char *scope_param_label(uint8_t param) {
    if (param == SCOPE_PARAM_ENABLE && ui.scope_channel_menu) {
        return ui.active_ch == 2u ? "CH2" : "CH1";
    }
    if (param == SCOPE_PARAM_POSITION && !ui.scope_channel_menu) {
        return "MOVE";
    }
    return scope_param_labels[param];
}

static const char *scope_probe_label(void) {
    return scope_probe_x10[ui.active_ch == 2u ? 1u : 0u] ? "X10" : "X1";
}

static const char *scope_coupling_label(void) {
    return scope_coupling_dc[ui.active_ch == 2u ? 1u : 0u] ? "DC" : "AC";
}

static const char *scope_zero_label(void) {
    static char label[5];
    uint8_t idx = ui.active_ch == 2u ? 1u : 0u;
    int16_t units = scope_zero_offset[idx];
    uint8_t mag = (uint8_t)(units < 0 ? -units : units);
    uint8_t pos = 0;

    if (scope_auto_zero_active) {
        return "CAL";
    }
    label[pos++] = units < 0 ? '-' : '+';
    if (mag >= 100u) {
        label[pos++] = (char)('0' + mag / 100u);
        mag %= 100u;
        label[pos++] = (char)('0' + mag / 10u);
    } else if (mag >= 10u) {
        label[pos++] = (char)('0' + mag / 10u);
    }
    label[pos++] = (char)('0' + mag % 10u);
    label[pos] = 0;
    return label;
}

static const char *scope_position_label(void) {
    static char label[5];
    uint8_t idx = ui.active_ch == 2u ? 1u : 0u;
    int8_t pos = scope_ch_pos[idx];
    uint8_t mag = (uint8_t)(pos < 0 ? -pos : pos);
    uint8_t out = 0;

    label[out++] = pos < 0 ? '-' : '+';
    if (mag >= 10u) {
        label[out++] = (char)('0' + mag / 10u);
    }
    label[out++] = (char)('0' + mag % 10u);
    label[out] = 0;
    return label;
}

static const char *scope_trigger_chip_label(void) {
    uint8_t mode = ui.scope_trigger_mode < SCOPE_TRIGGER_COUNT ? ui.scope_trigger_mode : SCOPE_TRIGGER_AUTO;

    return scope_trigger_short[mode];
}

static const char *scope_trigger_source_label(void) {
    return ui.scope_trigger_source == 2u ? "CH2" : "CH1";
}

static int32_t scope_trigger_tenths(uint8_t ch) {
    return scope_signed_round_div(scope_raw_delta_mv(ch, ui.scope_trigger_level), 100);
}

static const char *scope_trigger_level_label(void) {
    static char label[11];
    int32_t tenths = scope_trigger_tenths(scope_trigger_source_index());
    uint32_t mag = (uint32_t)(tenths < 0 ? -tenths : tenths);
    label[0] = tenths < 0 ? '-' : '+';
    scope_format_u32(label + 1, mag / 10u);
    uint8_t n = scope_text_len(label);
    label[n++] = '.';
    label[n++] = (char)('0' + mag % 10u);
    label[n++] = 'V';
    label[n] = 0;
    return label;
}

static const char *scope_trigger_edge_label(void) {
    return ui.scope_trigger_edge ? "FALL" : "RISE";
}

static void math_menu_step_selected(int8_t dir) {
    uint8_t rows;
    
    if (scope_fft_src == 4u) {
        rows = sizeof(bode_menu_order) / sizeof(bode_menu_order[0]);
    } else {
        rows = sizeof(math_menu_order) / sizeof(math_menu_order[0]);
    }

    if (dir > 0) {
        scope_math_selected = (scope_math_selected + 1) % rows;
    } else {
        if (scope_math_selected == 0) {
            scope_math_selected = rows - 1;
        } else {
            scope_math_selected--;
        }
    }
}


// ---------------------------------------------------------------------------
// Shared helpers for the modern scope overlays and list menus.
// ---------------------------------------------------------------------------

static void scope_pretty_value(const char *in, char *out, uint8_t size);
static uint16_t scope_tint(uint16_t color, uint16_t under);
static uint16_t scope_pill_width(const char *label, const char *value);
static void scope_draw_pill(int16_t x, uint16_t y, uint16_t w, const char *label, const char *value,
                            uint16_t fill, uint16_t label_fg, uint16_t value_fg, uint16_t under);

// A label on the plot: small smooth type, units spaced and cased.
static void scope_plot_label(int16_t x, int16_t y, const char *text, uint16_t color) {
    char pretty[20];
    scope_pretty_value(text, pretty, sizeof(pretty));
    gfx_text(x, (int16_t)(y - 2), &font_small, pretty, color, D_PLOT);
}

static void scope_plot_label_right(int16_t right, int16_t y, const char *text, uint16_t color) {
    char pretty[20];
    scope_pretty_value(text, pretty, sizeof(pretty));
    gfx_text_right(right, (int16_t)(y - 2), &font_small, pretty, color, D_PLOT);
}

static void ui_draw_editor_digits(int16_t x, uint16_t y, const char *digits, uint8_t count,
                                  int8_t selected, uint8_t dim, uint16_t accent, uint16_t fg, uint16_t bg);

// Modern list panel: a rounded card with a title row and value rows. Used
// by the scope's Analytical/Math menu and the generator's Sweep/FM menu.
enum {
    UI_LIST_X = 28,
    UI_LIST_W = 264,
    UI_LIST_ROW_H = 19,
    UI_LIST_HEAD_H = 32,
};

static void ui_dim_behind_overlay(void);

static uint16_t ui_list_begin(const char *title, const char *icon, uint16_t accent, uint16_t tint, uint8_t rows) {
    uint16_t h = (uint16_t)(UI_LIST_HEAD_H + rows * UI_LIST_ROW_H + 8u);
    uint16_t y = (uint16_t)((LCD_HEIGHT - h) / 2u + 4u);
    ui_dim_behind_overlay();
    gfx_round_rect(UI_LIST_X - 4u, (uint16_t)(y - 4u), UI_LIST_W + 8u, (uint16_t)(h + 8u), 18, D_BG, D_BG);
    gfx_round_rect(UI_LIST_X, y, UI_LIST_W, h, 14, accent, D_BG);
    gfx_round_rect(UI_LIST_X + 2u, (uint16_t)(y + 2u), UI_LIST_W - 4u, (uint16_t)(h - 4u), 12, D_CARD, accent);
    gfx_round_rect(UI_LIST_X + 10u, (uint16_t)(y + 8u), 20, 20, 6, tint, D_CARD);
    gfx_text((int16_t)(UI_LIST_X + 14u), (int16_t)(y + 12u), &font_icons, icon, accent, tint);
    gfx_text(UI_LIST_X + 38, (int16_t)(y + 9u), &font_medium, title, D_TEXT, D_CARD);
    return (uint16_t)(y + UI_LIST_HEAD_H);
}

// One row; returns the row's fill so a caller can draw a custom value.
static uint16_t ui_list_row(uint16_t y, const char *label, const char *value,
                            uint8_t selected, uint8_t enabled, uint16_t accent) {
    uint16_t fill = selected ? gfx_blend(accent, D_CARD, 4) : D_CARD;
    uint16_t label_fg = !enabled ? D_DISABLED : (selected ? D_TEXT : D_MUTED);
    uint16_t value_fg = !enabled ? D_DISABLED : (selected ? accent : D_SUB);
    if (selected) {
        gfx_round_rect(UI_LIST_X + 8u, y, UI_LIST_W - 16u, UI_LIST_ROW_H - 2u, 6, fill, D_CARD);
    }
    gfx_text(UI_LIST_X + 16, (int16_t)(y + 1u), &font_medium, label, label_fg, fill);
    if (value) {
        gfx_text_right(UI_LIST_X + UI_LIST_W - 16, (int16_t)(y + 1u), &font_medium, value, value_fg, fill);
    }
    return fill;
}

// A four-digit number and unit, right-aligned in a row, editable digit by
// digit (edit_index 4 is the unit).
static void ui_list_digits(uint16_t y, uint32_t value, uint8_t editing, uint8_t edit_index,
                           const char *unit, uint8_t selected, uint8_t enabled, uint16_t accent, uint16_t fill) {
    char digits[5];
    uint16_t adv = gfx_text_width(&font_medium, "0");
    uint16_t unit_w = unit ? (uint16_t)(gfx_text_width(&font_medium, unit) + 4u) : 0u;
    int16_t x = (int16_t)(UI_LIST_X + UI_LIST_W - 16 - (int16_t)(adv * 4u + unit_w));
    uint16_t fg = !enabled ? D_DISABLED : (selected ? accent : D_SUB);

    digits[0] = (char)('0' + ((value / 1000u) % 10u));
    digits[1] = (char)('0' + ((value / 100u) % 10u));
    digits[2] = (char)('0' + ((value / 10u) % 10u));
    digits[3] = (char)('0' + (value % 10u));
    digits[4] = 0;
    ui_draw_editor_digits(x, (uint16_t)(y + 1u), digits, 4, editing && edit_index < 4u ? (int8_t)edit_index : -1,
                          editor_dim_digits(digits, 4), accent, fg, fill);
    if (unit) {
        int16_t ux = (int16_t)(x + (int16_t)(adv * 4u) + 4);
        if (editing && edit_index == 4u) {
            gfx_round_rect((uint16_t)(ux - 2), (uint16_t)(y + 1u), (uint16_t)(unit_w), 16, 4, accent, fill);
            gfx_text(ux, (int16_t)(y + 1u), &font_medium, unit, D_BG, accent);
        } else {
            gfx_text(ux, (int16_t)(y + 1u), &font_medium, unit, fg, fill);
        }
    }
}

static void ui_draw_math_menu(void) {
    static const char *const math_status_text[] = {"Off", "On"};
    static const char *const math_op_text[] = {"CH1 + CH2", "CH1 - CH2", "CH2 - CH1"};
    static const char *const fft_status_text[] = {"Normal", "FFT CH1", "FFT CH2", "X-Y", "Bode plot"};
    static const char *const fft_window_text[] = {"Hann", "Hamming", "Blackman", "Rectangle"};
    static const char *const fft_display_text[] = {"Normal", "Averaging", "Max hold"};
    static const char *const hide_traces_text[] = {"None", "CH1", "CH2", "All"};
    const uint8_t *menu;
    uint8_t rows;
    uint8_t fft_on = (uint8_t)(scope_fft_src == 1u || scope_fft_src == 2u);
    uint16_t y;

    if (!ui_math_menu_visible) {
        return;
    }
    if (scope_fft_src == 4u) {
        menu = bode_menu_order;
        rows = sizeof(bode_menu_order) / sizeof(bode_menu_order[0]);
    } else {
        menu = math_menu_order;
        rows = sizeof(math_menu_order) / sizeof(math_menu_order[0]);
    }

    y = ui_list_begin(scope_fft_src == 4u ? "Bode plot" : "Analytical / Math", ICON_SCOPE_SM, D_SCOPE,
                      gfx_blend(D_SCOPE, D_CARD, 4), rows);
    for (uint8_t row = 0; row < rows; ++row, y = (uint16_t)(y + UI_LIST_ROW_H)) {
        uint8_t sel = scope_math_selected == row;
        uint8_t editing = (uint8_t)(ui_edit_digit_active && sel);
        uint16_t fill;
        switch (menu[row]) {
        case MENU_ITEM_PLOT:
            ui_list_row(y, "Plot", fft_status_text[scope_fft_src], sel, !(scope_frame_peak && scope_frame_held()), D_SCOPE);
            break;
        case MENU_ITEM_FFT_WINDOW:
            ui_list_row(y, "FFT window", fft_window_text[scope_fft_window], sel, fft_on, D_SCOPE);
            break;
        case MENU_ITEM_FFT_DISPLAY:
            ui_list_row(y, "FFT display", fft_display_text[scope_fft_display], sel, fft_on, D_SCOPE);
            break;
        case MENU_ITEM_MATH_MODE:
            ui_list_row(y, "Math", math_status_text[scope_math_mode ? 1 : 0], sel, !((scope_frame_peak || scope_record_channel) && scope_frame_held()), D_SCOPE);
            break;
        case MENU_ITEM_MATH_OP:
            ui_list_row(y, "Operation", math_op_text[scope_math_op], sel, scope_math_mode, D_SCOPE);
            break;
        case MENU_ITEM_HIDE_TRACES:
            ui_list_row(y, "Hide traces", hide_traces_text[scope_hide_traces], sel, 1, D_SCOPE);
            break;
#if LEGACY_RING_TRIGGER
        case MENU_ITEM_ACQUISITION:
            ui_list_row(y, "Acquisition", !scope_peak_requested ? "Sample" :
                        scope_peak_available() ? "Peak Detect" : "Peak (idle)",
                        sel, !scope_frame_held(), D_SCOPE);
            break;
#endif
        case MENU_ITEM_BODE_START:
            fill = ui_list_row(y, "Start freq", 0, sel, 1, D_SCOPE);
            ui_list_digits(y, freq_clamp_display(bode_start_hz, bode_start_unit), editing, ui_edit_digit_index,
                           freq_unit_labels[bode_start_unit < 3u ? bode_start_unit : 0u], sel, 1, D_SCOPE, fill);
            break;
        case MENU_ITEM_BODE_STOP:
            fill = ui_list_row(y, "Stop freq", 0, sel, 1, D_SCOPE);
            ui_list_digits(y, freq_clamp_display(bode_stop_hz, bode_stop_unit), editing, ui_edit_digit_index,
                           freq_unit_labels[bode_stop_unit < 3u ? bode_stop_unit : 0u], sel, 1, D_SCOPE, fill);
            break;
        case MENU_ITEM_BODE_STEPS:
            fill = ui_list_row(y, "Steps", 0, sel, 1, D_SCOPE);
            ui_list_digits(y, bode_steps, editing, ui_edit_digit_index, 0, sel, 1, D_SCOPE, fill);
            break;
        case MENU_ITEM_BODE_SWEEP:
            ui_list_row(y, "Sweep", bode_is_sweeping ? "Running" : "Start again", sel, 1, D_SCOPE);
            break;
        }
    }
}

static void scope_fft_peak_label(void) {
    if (ui.running && fft_result.label_ms) return;
    fft_result.peak_label_hz = (uint32_t)(fft_result.peak_bin * fft_result.hz_per_bin + 0.5f);
    fft_result.label_ms = SCOPE_READOUT_INTERVAL_MS;
}

static void scope_prepare_fft(void) {
    if (scope_fft_src < 1u || scope_fft_src > 2u ||
        ui.scope_display != SCOPE_DISPLAY_YT || scope_slow_roll_active() || !scope_frame_valid ||
        !scope_ch_enabled[scope_fft_src - 1u]) {
        fft_result.src = 0;
        return;
    }

    uint8_t target_ch = (uint8_t)(scope_fft_src - 1u);
    uint16_t visible_samples = scope_visible_sample_count();
    uint16_t base = scope_capture_window_start();
    uint8_t range = scope_channel_range_index(target_ch);
    uint8_t probe = scope_probe_x10[target_ch];
    uint8_t same_settings = fft_result.src == scope_fft_src && fft_result.window == scope_fft_window &&
        fft_result.display == scope_fft_display && fft_result.range == range && fft_result.probe == probe &&
        fft_result.timebase == ui.scope_timebase && fft_result.count == visible_samples;
    uint8_t same_frame = fft_result.frame == scope_frame_id;
    if (same_settings && same_frame && fft_result.base == base) {
        scope_fft_peak_label();
        return;
    }
    uint8_t reset = !same_settings || (same_frame && fft_result.base != base);
    if (reset) {
        for (unsigned i = 0; i < FFT_COLUMNS; ++i) fft_history[i] = 0;
        fft_result.amplitude = 0;
        fft_result.label_ms = 0;
    }
    fft_result.src = scope_fft_src;
    fft_result.window = scope_fft_window;
    fft_result.display = scope_fft_display;
    fft_result.range = range;
    fft_result.probe = probe;
    fft_result.timebase = ui.scope_timebase;
    fft_result.count = visible_samples;
    fft_result.frame = scope_frame_id;
    fft_result.base = base;

    // Use consecutive ADC samples, never the resampled screen or the USB trace.
    fft_result.size = compute_adc_spectrum(scope_samples + scope_raw_index(base, target_ch),
                                           visible_samples, scope_stride(), scope_fft_window,
                                           spectrum.columns, FFT_COLUMNS);
    if (!fft_result.size) {
        fft_result.src = 0;
        return;
    }
    float max_amplitude = 0;
    uint16_t peak = 0;
    for (uint16_t i = 0; i < FFT_COLUMNS; ++i) {
        float v = spectrum.columns[i].magnitude;
        if (scope_fft_display == 1u) v = 0.25f * v + 0.75f * fft_history[i];
        if (scope_fft_display == 2u && v < fft_history[i]) v = fft_history[i];
        fft_history[i] = v;
        if (v > max_amplitude) {
            max_amplitude = v;
            peak = i;
        }
    }
    // MAX HOLD must retain the bin, not just the pixel, of the strongest signal.
    if (scope_fft_display != 2u || max_amplitude > fft_result.amplitude) {
        fft_result.peak = peak;
        fft_result.peak_bin = spectrum.columns[peak].bin;
    }
    fft_result.hz_per_bin = (1000000000.0f / scope_sample_interval_ns()) / fft_result.size;
    fft_result.amplitude = max_amplitude;
    scope_fft_peak_label();
}

static void ui_draw_fft_spectrum(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh) {
    if (!fft_result.src || fft_result.amplitude <= 0.0f) return;
    float f_max_hz = 500000000.0f / scope_sample_interval_ns();
    float height_scale = (float)(gh - 8u) / fft_result.amplitude;
    uint16_t bar_color = fft_result.src == 2u ? C_CH2 : C_CH1;
    uint16_t axis_color = D_PLOT_AXIS;
    uint16_t y_bottom = (uint16_t)(gy + gh - 2u);
    uint16_t y_axis_top = (uint16_t)(gy + 2u);
    char freq_label[12];

    lcd_line(gx, y_axis_top, (uint16_t)(gx + gw), y_axis_top, axis_color);
    scope_plot_label((int16_t)(gx + 6u), (int16_t)(y_axis_top + 4u), "0 Hz", D_MUTED);

    scope_format_frequency_reading(freq_label, (uint32_t)(f_max_hz + 0.5f));
    scope_plot_label_right((int16_t)(gx + gw - 6u), (int16_t)(y_axis_top + 4u), freq_label, D_MUTED);

    for (uint16_t i = 0; i < FFT_COLUMNS; ++i) {
        uint16_t x_pos = gx + 1u + i;
        int16_t bar_height = (int16_t)(fft_history[i] * height_scale);
        if (bar_height > (int16_t)(gh - 6u)) {
            bar_height = (int16_t)(gh - 6u);
        }
        if (bar_height > 1) {
            lcd_line(x_pos, y_bottom, x_pos, (uint16_t)(y_bottom - bar_height), bar_color);
        }
    }

    scope_format_frequency_reading(freq_label, fft_result.peak_label_hz);
    {
        char pretty[20];
        uint16_t w;
        scope_pretty_value(freq_label, pretty, sizeof(pretty));
        w = scope_pill_width("Peak", pretty);
        scope_draw_pill((int16_t)(gx + (gw - w) / 2u), (uint16_t)(y_axis_top + 3u), w, "Peak", pretty,
                        scope_tint(D_AMBER, D_PLOT), D_AMBER, D_TEXT, D_PLOT);
    }
}

static float fast_ln(float x) {
    int8_t exp = 0;

    if (x <= 0.0f) {
        return -20.0f;
    }
    while (x >= 2.0f) {
        x *= 0.5f;
        ++exp;
    }
    while (x < 1.0f) {
        x *= 2.0f;
        --exp;
    }
    float y = (x - 1.0f) / (x + 1.0f);
    float y2 = y * y;
    float term = y;
    float sum = term;
    term *= y2;
    sum += term * 0.33333333f;
    term *= y2;
    sum += term * 0.2f;
    term *= y2;
    sum += term * 0.14285714f;
    term *= y2;
    sum += term * 0.11111111f;
    return 2.0f * sum + (float)exp * 0.69314718f;
}

static float fast_exp(float x) {
    int8_t power = 0;

    while (x > 0.34657359f) {
        x -= 0.69314718f;
        ++power;
    }
    while (x < -0.34657359f) {
        x += 0.69314718f;
        --power;
    }

    float x2 = x * x;
    float result = 1.0f + x + x2 * 0.5f + x2 * x * 0.16666667f +
                   x2 * x2 * 0.04166667f + x2 * x2 * x * 0.00833333f;
    while (power > 0) {
        result *= 2.0f;
        --power;
    }
    while (power < 0) {
        result *= 0.5f;
        ++power;
    }
    return result;
}

static uint32_t log_interpolate_u32(uint32_t start, uint32_t stop, float progress) {
    if (start < 1u) start = 1u;
    if (stop < 1u) stop = 1u;
    if (progress <= 0.0f) return start;
    if (progress >= 1.0f) return stop;

    float ratio = (float)stop / (float)start;
    float value = (float)start * fast_exp(fast_ln(ratio) * progress);
    uint32_t rounded = (uint32_t)(value + 0.5f);
    if (stop >= start) {
        if (rounded < start) rounded = start;
        if (rounded > stop) rounded = stop;
    } else {
        if (rounded > start) rounded = start;
        if (rounded < stop) rounded = stop;
    }
    return rounded;
}

static float bode_gain_db_from_ratio(float mag_out, float mag_in) {
    if (mag_in <= 0.0f || mag_out <= 0.0f) {
        return -120.0f;
    }
    return 8.6858896f * fast_ln(mag_out / mag_in);
}

static float bode_wrap_deg(float deg) {
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg < -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

static uint32_t bode_step_freq_for(uint8_t step, uint8_t total_steps) {
    uint32_t start = bode_start_hz;
    uint32_t stop = bode_stop_hz;
    if (total_steps <= 1u) {
        return start ? start : 1u;
    }
    if (start == 0u) {
        start = 1u;
    }
    if (stop == 0u) {
        stop = 1u;
    }
    if (step >= total_steps) {
        step = (uint8_t)(total_steps - 1u);
    }

    return log_interpolate_u32(start, stop,
                               (float)step / (float)(total_steps - 1u));
}

static uint8_t bode_auto_timebase(uint32_t freq_hz) {
    uint64_t min_screen_ns;

    if (freq_hz < 1u) {
        freq_hz = 1u;
    }
    min_screen_ns = 3000000000ull / freq_hz;
    // Roll timebases never refresh scope_samples, so stay on captured frames.
    for (uint8_t i = 0; i < SCOPE_SLOW_ROLL_TIMEBASE_START; ++i) {
        uint64_t screen_ns = (uint64_t)scope_timebase_unit_ns[i] * SCOPE_X_DIVS * 10u;
        if (screen_ns >= min_screen_ns) {
            return i;
        }
    }
    return (uint8_t)(SCOPE_SLOW_ROLL_TIMEBASE_START - 1u);
}

static void bode_restore_generator(void) {
    if (!bode_siggen_active) {
        return;
    }
    bode_siggen_active = 0;
    if (gen_running) {
        gen_apply();
    } else {
        siggen_shutdown();
        gen_output_applied = 0;
    }
}

static void bode_shutdown(uint8_t restore_scope_hw) {
    bode_restore_generator();
    bode_is_sweeping = 0;
    if (!bode_saved.valid) {
        return;
    }

    ui.scope_timebase = bode_saved.scope_timebase;
    ui.scope_trigger_source = bode_saved.trigger_source;
    ui.scope_trigger_mode = bode_saved.trigger_mode;
    scope_ch_enabled[0] = bode_saved.ch_enabled[0];
    scope_ch_enabled[1] = bode_saved.ch_enabled[1];
    scope_hide_traces = bode_saved.hide_traces;
    bode_saved.valid = 0;

    if (restore_scope_hw && ui.mode == UI_MODE_SCOPE) {
        scope_apply_settings_keep_frame(0);
    }
}

static void bode_apply_step_freq(void) {
    uint32_t freq = bode_step_freq_for(bode_current_step, bode_steps);

    bode_step_freq_hz = freq;
    bode_dwell_frames = 0;
    ui.scope_timebase = bode_auto_timebase(freq);
    ui.scope_trigger_mode = SCOPE_TRIGGER_AUTO;
    ui.scope_trigger_source = 1;
    scope_ch_enabled[0] = 1;
    scope_ch_enabled[1] = 1;
    scope_apply_settings_keep_frame(0);
    if (bode_siggen_active) {
        siggen_set_frequency(freq);
    } else {
        siggen_configure(1u, SIGGEN_WAVE_SINE, freq, 50u, ui_settings.siggen_amp_tenths_v);
    }
    bode_siggen_active = 1;
}

static void bode_begin_sweep(void) {
    uint16_t i;

    bode_steps = bode_clamp_steps(bode_steps);
    if (!bode_saved.valid) {
        bode_saved.valid = 1;
        bode_saved.scope_timebase = ui.scope_timebase;
        bode_saved.trigger_source = ui.scope_trigger_source;
        bode_saved.trigger_mode = ui.scope_trigger_mode;
        bode_saved.ch_enabled[0] = scope_ch_enabled[0];
        bode_saved.ch_enabled[1] = scope_ch_enabled[1];
        bode_saved.hide_traces = scope_hide_traces;
    }
    bode_restore_generator();
    bode_current_step = 0;
    bode_is_sweeping = 1;
    bode_dwell_frames = 0;
    scope_hide_traces = 3;
    for (i = 0; i < BODE_MAX_STEPS; ++i) {
        bode_gain_db[i] = 0.0f;
        bode_phase_deg[i] = 0.0f;
    }
    bode_apply_step_freq();
}

static void scope_fft_src_apply_from(uint8_t old_src, uint8_t new_src) {
    if (new_src == old_src) {
        return;
    }
    if (old_src == 4u) {
        bode_shutdown(1);
    }
    scope_fft_src = new_src;
    if (new_src == 4u) {
        if (scope_math_selected == 0u) {
            scope_math_selected = 1u;
        }
        bode_begin_sweep();
        bode_cursor_sub = 0;
        ui.scope_display = SCOPE_DISPLAY_YT;
    } else if (new_src == 3u) {
        ui.scope_display = SCOPE_DISPLAY_XY;
    } else {
        ui.scope_display = SCOPE_DISPLAY_YT;
    }
    scope_trace_invalidate();
}

static uint16_t bode_extract_channel(uint8_t target_ch, float *dst) {
    uint16_t visible_samples = scope_visible_sample_count();
    uint16_t source_count;
    uint16_t base;
    float sum = 0.0f;
    uint16_t i;

    if (scope_record_channel || visible_samples < 2u) {
        for (i = 0; i < FFT_SIZE; ++i) {
            dst[i] = 0.0f;
        }
        return 0;
    }
    if (visible_samples > SCOPE_SAMPLE_COUNT) {
        visible_samples = SCOPE_SAMPLE_COUNT;
    }

    source_count = visible_samples < FFT_SIZE ? visible_samples : FFT_SIZE;
    base = scope_capture_window_start();

    for (i = source_count; i < FFT_SIZE; ++i) {
        dst[i] = 0.0f;
    }

    for (i = 0; i < source_count; ++i) {
        float sample_pos;
        uint16_t idx_low;
        uint16_t idx_high;
        float weight;
        float value;

        if (visible_samples <= FFT_SIZE) {
            sample_pos = (float)i;
        } else {
            sample_pos = ((float)i * (float)(visible_samples - 1u)) / (float)(FFT_SIZE - 1u);
        }
        idx_low = (uint16_t)sample_pos;
        idx_high = (uint16_t)(idx_low + 1u);
        if (idx_high >= visible_samples) {
            idx_high = (uint16_t)(visible_samples - 1u);
        }
        weight = sample_pos - (float)idx_low;

        {
            uint16_t sample_idx0 = (uint16_t)(base + idx_low);
            uint16_t sample_idx1 = (uint16_t)(base + idx_high);
            float v0 = (float)scope_raw_delta_mv(target_ch,
                scope_samples[(uint16_t)(sample_idx0 * 2u + target_ch)]);
            float v1 = (float)scope_raw_delta_mv(target_ch,
                scope_samples[(uint16_t)(sample_idx1 * 2u + target_ch)]);
            value = v0 + (v1 - v0) * weight;
        }
        dst[i] = value;
        sum += value;
    }

    {
        float mean = sum / (float)source_count;
        for (i = 0; i < source_count; ++i) {
            dst[i] -= mean;
        }
    }
    return source_count;
}

static uint8_t bode_measure_step(uint8_t step) {
    float mag_ch1;
    float mag_ch2;
    float phase_ch1;
    float phase_ch2;
    float effective_sample_ns;
    float sample_rate_hz;
    float hz_per_bin;
    uint16_t bin;
    uint16_t source_count;
    uint16_t visible_samples = scope_visible_sample_count();

    if (scope_slow_roll_active() || !scope_ch_enabled[0] || !scope_ch_enabled[1]) {
        return 0;
    }

    source_count = bode_extract_channel(0, spectrum.bode);
    if (!source_count) {
        return 0;
    }
    effective_sample_ns = scope_sample_interval_ns();
    if (visible_samples > FFT_SIZE) {
        effective_sample_ns *= (float)(visible_samples - 1u) / (float)(FFT_SIZE - 1u);
    }
    sample_rate_hz = 1000000000.0f / effective_sample_ns;
    hz_per_bin = sample_rate_hz / (float)FFT_SIZE;
    bin = (uint16_t)((float)bode_step_freq_hz / hz_per_bin + 0.5f);
    if (bin < 1u) {
        bin = 1u;
    }
    if (bin >= (uint16_t)(FFT_SIZE / 2u)) {
        bin = (uint16_t)((FFT_SIZE / 2u) - 1u);
    }

    compute_fft_bin(spectrum.bode, source_count, scope_fft_window, bin, &mag_ch1, &phase_ch1);
    bode_extract_channel(1, spectrum.bode);
    compute_fft_bin(spectrum.bode, source_count, scope_fft_window, bin, &mag_ch2, &phase_ch2);

    if (mag_ch1 <= 0.0f || mag_ch2 <= 0.0f) {
        return 0;
    }

    if (step < BODE_MAX_STEPS) {
        bode_gain_db[step] = bode_gain_db_from_ratio(mag_ch2, mag_ch1);
        bode_phase_deg[step] = bode_wrap_deg((phase_ch2 - phase_ch1) * 57.2957795f);
    }
    return 1;
}

static void bode_sweep_service(void) {
    if (scope_fft_src != 4u || !bode_is_sweeping) {
        return;
    }
    if (bode_current_step >= bode_steps) {
        bode_is_sweeping = 0;
        bode_restore_generator();
        return;
    }
    if (!scope_frame_valid) {
        return;
    }
    if (bode_dwell_frames < BODE_DWELL_FRAMES) {
        ++bode_dwell_frames;
        return;
    }
    if (!bode_measure_step(bode_current_step)) {
        return;
    }

    ++bode_current_step;
    if (bode_current_step >= bode_steps) {
        bode_is_sweeping = 0;
        bode_restore_generator();
        ui_render_scope_frame();
        return;
    }

    bode_apply_step_freq();
    ui_render_scope_frame();
}

static int16_t bode_map_y(uint16_t y_top, uint16_t panel_h, float value, float min_v, float max_v) {
    float span = max_v - min_v;
    float norm;

    if (span <= 0.0f) {
        return (int16_t)(y_top + panel_h / 2u);
    }
    if (value < min_v) {
        value = min_v;
    } else if (value > max_v) {
        value = max_v;
    }
    norm = (value - min_v) / span;
    return (int16_t)(y_top + panel_h - 1u - (uint16_t)(norm * (float)(panel_h - 1u)));
}

static void ui_draw_bode(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh) {
    uint16_t mag_h;
    uint16_t phase_y;
    uint16_t phase_h;
    uint16_t axis_color = D_PLOT_AXIS;
    uint16_t mag_color = D_ACCENT;
    uint16_t phase_color = D_AMBER;
    uint8_t completed;
    uint8_t steps = bode_clamp_steps(bode_steps);
    char label[16];
    uint16_t x_start;
    uint16_t x_end;
    uint8_t i;

    if (scope_fft_src != 4u || ui.scope_display != SCOPE_DISPLAY_YT) {
        return;
    }

    mag_h = (uint16_t)((gh - 10u) / 2u);
    phase_y = (uint16_t)(gy + mag_h + 6u);
    phase_h = (uint16_t)(gh - mag_h - 6u);
    completed = bode_is_sweeping ? (bode_current_step + 1u) : steps;
    if (completed > steps) {
        completed = steps;
    }

    x_start = gx;
    x_end = (uint16_t)(gx + gw);


    uint16_t mag_0db_y = (uint16_t)(gy + (mag_h / 4u));
    lcd_line(x_start, mag_0db_y, x_end, mag_0db_y, axis_color);
    lcd_line(x_start, (uint16_t)(gy + mag_h), x_end, (uint16_t)(gy + mag_h), axis_color);
    uint16_t phase_center_y = (uint16_t)(phase_y + (phase_h / 2u));
    lcd_line(x_start, phase_center_y, x_end, phase_center_y, axis_color);
    lcd_line(x_start, (uint16_t)(phase_y + phase_h), x_end, (uint16_t)(phase_y + phase_h), axis_color);
    scope_plot_label((int16_t)(gx + 6u), (int16_t)(gy + 4u), "GAIN", mag_color);
    scope_plot_label_right((int16_t)(gx + gw - 6u), (int16_t)(gy + 4u), "+20DB", D_MUTED);
    scope_plot_label_right((int16_t)(gx + gw - 6u), (int16_t)(mag_0db_y + 4u), "0DB", D_MUTED);
    scope_plot_label((int16_t)(gx + 6u), (int16_t)(gy + mag_h - 12u), "-60 dB", D_MUTED);
    scope_plot_label((int16_t)(gx + 6u), (int16_t)(phase_y + 3u), "PHASE", phase_color);
    scope_plot_label_right((int16_t)(gx + gw - 6u), (int16_t)(phase_y + 3u), "+180", D_MUTED);
    scope_plot_label((int16_t)(gx + 6u), (int16_t)(phase_center_y - 12u), "0", D_MUTED);
    scope_plot_label((int16_t)(gx + 6u), (int16_t)(phase_y + phase_h - 12u), "-180", D_MUTED);

    scope_format_frequency_reading(label, bode_start_hz);
    scope_plot_label((int16_t)(gx + 52u), (int16_t)(gy + mag_h - 12u), label, D_SUB);
    scope_format_frequency_reading(label, bode_stop_hz);
    scope_plot_label_right((int16_t)(gx + gw - 6u), (int16_t)(gy + mag_h - 12u), label, D_SUB);

    for (i = 1; i < completed; ++i) {
        uint16_t x0 = (uint16_t)(gx + ((uint32_t)(i - 1u) * gw) / (uint32_t)(steps - 1u));
        uint16_t x1 = (uint16_t)(gx + ((uint32_t)i * gw) / (uint32_t)(steps - 1u));
        int16_t y0 = bode_map_y(gy, mag_h, bode_gain_db[i - 1u], -60.0f, 20.0f);
        int16_t y1 = bode_map_y(gy, mag_h, bode_gain_db[i], -60.0f, 20.0f);
        int16_t p0 = bode_map_y(phase_y, phase_h, bode_phase_deg[i - 1u], -180.0f, 180.0f);
        int16_t p1 = bode_map_y(phase_y, phase_h, bode_phase_deg[i], -180.0f, 180.0f);
        lcd_line(x0, (uint16_t)y0, x1, (uint16_t)y1, mag_color);
        lcd_line(x0, (uint16_t)p0, x1, (uint16_t)p1, phase_color);
    }

    if (bode_is_sweeping) {
        char progress[20];
        char total[8];
        ui_text_copy(progress, "Sweeping ", sizeof(progress));
        scope_format_u32(total, (uint32_t)(bode_current_step + 1u));
        ui_text_append(progress, total, sizeof(progress));
        ui_text_append(progress, " / ", sizeof(progress));
        scope_format_u32(total, (uint32_t)steps);
        ui_text_append(progress, total, sizeof(progress));
        gfx_text((int16_t)(gx + 6u), (int16_t)(gy + gh - 14u), &font_small, progress, D_AMBER, D_PLOT);
        scope_format_frequency_reading(label, bode_step_freq_hz);
        scope_plot_label_right((int16_t)(gx + gw - 6u), (int16_t)(gy + gh - 12u), label, D_AMBER);
    } else if (completed > 0u) {
        gfx_text((int16_t)(gx + 6u), (int16_t)(gy + gh - 14u), &font_small, "Sweep done", D_GREEN, D_PLOT);
    }
}

static void draw_softkey(uint8_t slot, const char *label, uint16_t accent) {
    uint16_t x = (uint16_t)(slot * 80u);
    lcd_rect(x, Y_SOFT, 79, H_SOFT, C_TOP);
    lcd_rect(x, Y_SOFT, 79, 2, accent);
    lcd_text_center(x, (uint16_t)(Y_SOFT + 16), 79, label, C_TEXT, C_TOP, 1);
}

static void draw_dmm_softkeys(void);

static const char *scope_measure_pretty_label(uint8_t measure);

static const char *scope_measure_chip_label(void) {
    scope_sanitize_state();
    if (!scope_measure_visible) {
        return "OFF";
    }
    return scope_measure_pretty_label(scope_measure_param);
}

static const char *scope_param_value(uint8_t param) {
    if (param == SCOPE_PARAM_ENABLE) {
        return scope_channel_enable_label();
    }
    if (param == SCOPE_PARAM_PROBE) {
        return scope_probe_label();
    }
    if (param == SCOPE_PARAM_GAIN) {
        return scope_vdiv_menu_label();
    }
    if (param == SCOPE_PARAM_COUPLING) {
        return scope_coupling_label();
    }
    if (param == SCOPE_PARAM_ZERO) {
        return scope_zero_label();
    }
    if (param == SCOPE_PARAM_POSITION) {
        return scope_position_label();
    }
    if (param == SCOPE_PARAM_TIME) {
        return scope_timebase_chip_label();
    }
    if (param == SCOPE_PARAM_TRIGGER) {
        return scope_trigger_chip_label();
    }
    if (param == SCOPE_PARAM_CURSOR) {
        return scope_cursor_chip_label();
    }
    if (param == SCOPE_PARAM_TRIG_SOURCE) {
        return scope_trigger_source_label();
    }
    if (param == SCOPE_PARAM_TRIG_LEVEL) {
        return scope_trigger_level_label();
    }
    if (param == SCOPE_PARAM_TRIG_TYPE) {
        return scope_trigger_chip_label();
    }
    if (param == SCOPE_PARAM_TRIG_EDGE) {
        return scope_trigger_edge_label();
    }
    if (param == SCOPE_PARAM_MEASURE) {
        return scope_measure_chip_label();
    }
    return scope_display_short[scope_safe_display()];
}

// ---------------------------------------------------------------------------
// Parameter chips (scope and generator rows) in the modern style.
// ---------------------------------------------------------------------------

// Values as the chips show them: units spaced and cased ("20 mV", "1 µs"),
// words in sentence case ("Auto", "Normal"), short codes kept (CH1, DC, X10).
static void ui_chip_value(const char *in, char out[16]) {
    uint8_t digits = 0;
    uint8_t len = 0;
    for (const char *p = in; *p; ++p, ++len) {
        if (*p >= '0' && *p <= '9') {
            digits = 1;
        }
    }
    if (digits) {
        scope_pretty_value(in, out, 16);
        return;
    }
    ui_text_copy(out, in, 16);
    if (len >= 4u || ui_text_equal(in, "ON") || ui_text_equal(in, "OFF")) {
        for (uint8_t i = 1; out[i]; ++i) {
            if (out[i] >= 'A' && out[i] <= 'Z' && out[i - 1u] != ' ') {
                out[i] = (char)(out[i] + 32);
            }
        }
    }
}

// Card behind a chip; returns its fill so the text can blend into it.
static uint16_t ui_chip_frame(uint16_t x, uint16_t y, uint16_t w, uint16_t accent, uint8_t active) {
    uint16_t bg = active ? gfx_blend(accent, D_BG, 3) : D_CARD;
    if (active) {
        gfx_round_rect(x, y, w, 32, 10, accent, D_BG);
        gfx_round_rect((uint16_t)(x + 2u), (uint16_t)(y + 2u), (uint16_t)(w - 4u), 28, 8, bg, accent);
    } else {
        gfx_round_rect(x, y, w, 32, 10, bg, D_BG);
    }
    return bg;
}

static void ui_draw_chip(uint16_t x, uint16_t y, uint16_t w, const char *label, const char *value,
                         uint16_t accent, uint8_t active, uint8_t enabled) {
    char shown[16];
    uint16_t bg = ui_chip_frame(x, y, w, accent, active);
    uint16_t label_fg = !enabled ? D_DISABLED : (active ? accent : D_MUTED);
    uint16_t value_fg = !enabled ? D_DISABLED : (active ? D_TEXT : D_SUB);
    const lcd_font_t *font = &font_medium;

    ui_chip_value(enabled ? value : "--", shown);
    gfx_text((int16_t)(x + 8u), (int16_t)(y + 3u), &font_small, label, label_fg, bg);
    if (gfx_text_width(font, shown) > (uint16_t)(w - 10u)) {
        font = &font_small;
    }
    gfx_text_center((int16_t)x, (int16_t)(y + (font == &font_medium ? 14u : 17u)), w, font, shown, value_fg, bg);
}

static uint16_t scope_menu_accent(void) {
    if (ui.scope_channel_menu) {
        return scope_channel_color(ui.active_ch);
    }
    if (ui.scope_trigger_menu) {
        return scope_channel_color(ui.scope_trigger_source);
    }
    return C_SCOPE;
}

static void draw_scope_param_chip(uint16_t x, uint16_t y, uint16_t w, uint8_t param) {
    uint8_t enabled = !ui.scope_trigger_menu || scope_trigger_param_enabled(param);
    ui_draw_chip(x, y, w, scope_param_label(param), scope_param_value(param),
                 scope_menu_accent(), ui.scope_param == param, enabled);
}

static void draw_scope_param_row(uint16_t x, uint16_t y) {
    scope_sanitize_state();
    for (uint8_t i = 0; i < (uint8_t)sizeof(scope_global_param_order); ++i) {
        draw_scope_param_chip((uint16_t)(x + (UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP) * i),
                              y,
                              UI_PARAM_CHIP_W,
                              scope_global_param_order[i]);
    }
}

static void draw_scope_channel_param_row(uint16_t x, uint16_t y) {
    scope_sanitize_state();
    for (uint8_t i = 0; i < (uint8_t)sizeof(scope_channel_param_order); ++i) {
        draw_scope_param_chip((uint16_t)(x + (UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP) * i),
                              y,
                              UI_PARAM_CHIP_W,
                              scope_channel_param_order[i]);
    }
}

static void draw_scope_trigger_param_row(uint16_t x, uint16_t y) {
    scope_sanitize_state();
    for (uint8_t i = 0; i < (uint8_t)sizeof(scope_trigger_param_order); ++i) {
        draw_scope_param_chip((uint16_t)(x + (UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP) * i),
                              y,
                              UI_PARAM_CHIP_W,
                              scope_trigger_param_order[i]);
    }
}

static const char *scope_measure_pretty_label(uint8_t measure) {
    static const char *const labels[SCOPE_MEASURE_COUNT] = {
        "Vpp", "Vmax", "Vmin", "Vavg", "Vrms", "Freq", "Period", "Duty",
        "High", "Low", "AC RMS", "Rise", "Fall"
    };
    return labels[measure < SCOPE_MEASURE_COUNT ? measure : 0u];
}

static const char *scope_measure_channel_state_label(uint8_t idx) {
    if (scope_measure_enabled_for(idx, scope_measure_param)) return "ON";
    return scope_measure_enabled_count(idx) >= SETTINGS_SCOPE_MAX_READOUTS ? "FULL" : "OFF";
}

static const char *scope_measure_visible_label(void) {
    static const char *const windows[] = {"Record", "Screen", "T1-T2"};
    return scope_measure_visible ? windows[scope_measure_gate] : "OFF";
}

static void draw_scope_measure_chip(uint16_t x,
                                    uint16_t y,
                                    uint16_t w,
                                    const char *label,
                                    const char *value,
                                    uint16_t accent,
                                    uint8_t active,
                                    uint8_t selected) {
    (void)selected;
    ui_draw_chip(x, y, w, label, value, accent == C_GRID ? D_MUTED : accent, active, 1);
}

static void draw_scope_measure_param_row(uint16_t x, uint16_t y) {
    scope_sanitize_state();
    draw_scope_measure_chip(x,
                            y,
                            UI_PARAM_CHIP_W,
                            "CH1",
                            scope_measure_channel_state_label(0),
                            C_CH1,
                            ui.scope_measure_menu_sel == SCOPE_MEASURE_MENU_CH1,
                            ui.scope_measure_menu_sel == SCOPE_MEASURE_MENU_CH1);
    draw_scope_measure_chip((uint16_t)(x + UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP),
                            y,
                            UI_PARAM_CHIP_W,
                            "VALUE",
                            scope_measure_pretty_label(scope_measure_param),
                            C_SCOPE,
                            ui.scope_measure_menu_sel == SCOPE_MEASURE_MENU_VALUE,
                            ui.scope_measure_menu_sel == SCOPE_MEASURE_MENU_VALUE);
    draw_scope_measure_chip((uint16_t)(x + (UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP) * 2u),
                            y,
                            UI_PARAM_CHIP_W,
                            "CH2",
                            scope_measure_channel_state_label(1),
                            C_CH2,
                            ui.scope_measure_menu_sel == SCOPE_MEASURE_MENU_CH2,
                            ui.scope_measure_menu_sel == SCOPE_MEASURE_MENU_CH2);
    draw_scope_measure_chip((uint16_t)(x + (UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP) * 3u),
                            y,
                            UI_PARAM_CHIP_W,
                            "MEAS",
                            scope_measure_visible_label(),
                            C_SCOPE,
                            ui.scope_measure_menu_sel == SCOPE_MEASURE_MENU_VISIBLE,
                            ui.scope_measure_menu_sel == SCOPE_MEASURE_MENU_VISIBLE);
}

static scope_sampling_t scope_record_plan(void) {
    scope_sampling_t plan = {.timebase = scope_safe_timebase()};
#if LEGACY_RING_TRIGGER
    plan.mono = scope_record_channel != 0;
    plan.points = scope_record_target << plan.mono;
#endif
    return plan;
}

#if LEGACY_RING_TRIGGER
static uint16_t scope_ring_target(void) {
    // Leave room on both sides for the anchor search and phase rounding.
    // Step the density rather than restarting the FPGA on each MOVE tick.
    const uint32_t room = SCOPE_RING_SIDE * (2u * SCOPE_H_POS_LIMIT);
    uint32_t side = SCOPE_H_POS_LIMIT + (scope_h_pos < 0 ? -scope_h_pos : scope_h_pos);
    if (SCOPE_RING_TARGET * side <= room) return SCOPE_RING_TARGET;
    if (SCOPE_RING_WIDE * side <= room) return SCOPE_RING_WIDE;
    if (SCOPE_RING_MID * side <= room) return SCOPE_RING_MID;
    return SCOPE_RING_EDGE;
}
#endif

static uint32_t scope_intervals_across(uint32_t screen_ns) {
#if LEGACY_RING_TRIGGER
    // Screen duration is a whole number of ADC clocks. Do not round a
    // fractional interval (e.g. 62.5 ns at 16 MS/s) to ns before scaling.
    uint32_t clocks = screen_ns / FPGA_ADC_TICK_NS;
    uint64_t phase = (uint64_t)clocks * scope_effective_span(scope_record_plan());
    return (uint32_t)((phase + SCOPE_HW_SPAN_MAX / 2u) / SCOPE_HW_SPAN_MAX);
#else
    uint32_t sample_ns = scope_sample_period_ns();
    return (screen_ns + sample_ns / 2u) / sample_ns;
#endif
}

static uint16_t scope_visible_sample_count(void) {
    if (scope_hold_view.count) return scope_hold_view.count;
    uint8_t timebase = scope_safe_timebase();
    uint32_t screen_ns;
    uint32_t count;

    if (timebase >= SCOPE_SLOW_ROLL_TIMEBASE_START) {
        return SCOPE_VISIBLE_SAMPLE_COUNT;
    }
    // Capture timebases stay within 2.4 s per screen, so this fits in 32 bits.
    screen_ns = scope_timebase_unit_ns[timebase] * SCOPE_X_DIVS * 10u;
    count = scope_intervals_across(screen_ns);
    if (count < 2u) {
        count = 2u;
    }
    uint16_t limit = LEGACY_RING_TRIGGER || scope_dense_capture(scope_timebase_unit_ns[timebase]) ?
                     scope_record_count() - 1u : SCOPE_VISIBLE_SAMPLE_COUNT;
    if (count > limit) {
        count = limit;
    }
    return (uint16_t)(scope_frame_peak ? count & ~1u : count);
}

static int32_t scope_h_pos_sample_offset(void) {
    uint16_t visible_samples = scope_visible_sample_count();
    int32_t numerator = (int32_t)scope_h_pos * (int32_t)(visible_samples / 2u);

    if (numerator >= 0) {
        numerator += SCOPE_H_POS_LIMIT / 2;
    } else {
        numerator -= SCOPE_H_POS_LIMIT / 2;
    }
    return numerator / SCOPE_H_POS_LIMIT;
}

static uint8_t scope_yt_zoom(void) {
    if (scope_frame_peak || ui.scope_display != SCOPE_DISPLAY_YT) return 0;
    if (scope_hold_view.count) return scope_hold_view.count <= SCOPE_VISIBLE_SAMPLE_COUNT;
    return scope_safe_timebase() < 3u;
}

static uint16_t scope_yt_capture_guard(void) {
    return HW_TARGET_HW40 && ui.scope_display == SCOPE_DISPLAY_YT &&
           scope_safe_timebase() < SCOPE_SLOW_ROLL_TIMEBASE_START ? SCOPE_CAPTURE_GUARD : 0u;
}

typedef struct { uint16_t left, right; } scope_window_margins_t;

static scope_window_margins_t scope_window_margins(void) {
    uint16_t guard = scope_yt_capture_guard();
    // In zoom the width is counted in intervals; reserve the right endpoint as well.
    return (scope_window_margins_t){guard, guard + scope_yt_zoom()};
}

static uint16_t scope_capture_window_start(void) {
    uint16_t max_start = (uint16_t)(scope_record_count() - scope_visible_sample_count());
    int32_t start = scope_trigger_locked ? (int32_t)scope_trigger_offset :
        (int32_t)(max_start / 2u) + scope_h_pos_sample_offset();
    if (scope_trigger_locked && (LEGACY_RING_TRIGGER || scope_hold_view.count)) {
        uint16_t anchor = scope_hold_view.count ? scope_hold_view.anchor : scope_trigger_offset;
        start = (int32_t)anchor - scope_trigger_screen_sample_pos();
    }

    // Capture boundaries are not adjacent in time; never wrap a display window.
    scope_window_margins_t margins = scope_window_margins();
    max_start -= margins.right;
    if (start < margins.left) {
        return margins.left;
    }
    if (start > max_start) {
        return max_start;
    }
    return (uint16_t)(scope_frame_peak ? start & ~1 : start);
}

static uint16_t scope_trigger_screen_sample_pos(void) {
    uint16_t visible_samples = scope_visible_sample_count();
    int32_t pos = (int32_t)(visible_samples / 2u) + scope_h_pos_sample_offset();

    if (pos < 0) {
        return 0;
    }
    visible_samples += scope_yt_zoom();
    if (pos >= (int32_t)visible_samples) {
        return (uint16_t)(visible_samples - 1u);
    }
    return (uint16_t)pos;
}

static uint8_t scope_append_text(char *out, uint8_t pos, uint8_t max_len, const char *text) {
    while (*text && pos < (uint8_t)(max_len - 1u)) {
        out[pos++] = *text++;
    }
    out[pos] = 0;
    return pos;
}

static const char *scope_h_pos_label(void) {
    static char label[12];
    char number[11];
    int8_t pos = scope_h_value_pos;
    uint32_t mag = (uint32_t)(pos < 0 ? -pos : pos);
    uint32_t unit_ns = scope_timebase_unit_ns[scope_h_value_timebase < SCOPE_TIMEBASE_COUNT ?
                                               scope_h_value_timebase :
                                               scope_safe_timebase()];
    uint8_t out = 0;

    label[out++] = pos < 0 ? '-' : '+';
    if (unit_ns < 100u) {
        uint32_t ns = (mag * 60u * unit_ns + SCOPE_H_POS_LIMIT / 2u) / SCOPE_H_POS_LIMIT;
        if (ns < 1000u) {
            scope_format_u32(number, ns);
            out = scope_append_text(label, out, sizeof(label), number);
            out = scope_append_text(label, out, sizeof(label), "ns");
        } else {
            uint32_t us_x10 = (ns + 50u) / 100u;
            scope_format_u32(number, us_x10 / 10u);
            out = scope_append_text(label, out, sizeof(label), number);
            out = scope_append_text(label, out, sizeof(label), ".");
            if (out < (uint8_t)(sizeof(label) - 1u)) {
                label[out++] = (char)('0' + us_x10 % 10u);
                label[out] = 0;
            }
            out = scope_append_text(label, out, sizeof(label), "us");
        }
    } else if (unit_ns < 100000u) {
        uint32_t us_x10 = (mag * 6u * unit_ns + SCOPE_H_POS_LIMIT * 5u) /
            (SCOPE_H_POS_LIMIT * 10u);
        scope_format_u32(number, us_x10 / 10u);
        out = scope_append_text(label, out, sizeof(label), number);
        out = scope_append_text(label, out, sizeof(label), ".");
        if (out < (uint8_t)(sizeof(label) - 1u)) {
            label[out++] = (char)('0' + us_x10 % 10u);
            label[out] = 0;
        }
        out = scope_append_text(label, out, sizeof(label), "us");
    } else if (unit_ns < 100000000u) {
        uint32_t ms_x10 = (mag * 6u * (unit_ns / 1000u) + SCOPE_H_POS_LIMIT * 5u) /
            (SCOPE_H_POS_LIMIT * 10u);
        scope_format_u32(number, ms_x10 / 10u);
        out = scope_append_text(label, out, sizeof(label), number);
        out = scope_append_text(label, out, sizeof(label), ".");
        if (out < (uint8_t)(sizeof(label) - 1u)) {
            label[out++] = (char)('0' + ms_x10 % 10u);
            label[out] = 0;
        }
        out = scope_append_text(label, out, sizeof(label), "ms");
    } else {
        uint32_t s_x10 = (mag * 6u * (unit_ns / 1000000u) + SCOPE_H_POS_LIMIT * 5u) /
            (SCOPE_H_POS_LIMIT * 10u);
        scope_format_u32(number, s_x10 / 10u);
        out = scope_append_text(label, out, sizeof(label), number);
        out = scope_append_text(label, out, sizeof(label), ".");
        if (out < (uint8_t)(sizeof(label) - 1u)) {
            label[out++] = (char)('0' + s_x10 % 10u);
            label[out] = 0;
        }
        out = scope_append_text(label, out, sizeof(label), "s");
    }
    (void)out;
    return label;
}

static uint16_t scope_visible_grid_height(void) {
    return ui.chrome_visible ? 124u : 190u;
}

static int16_t scope_visible_grid_top_y(void) {
    return ui.chrome_visible ? 55 : 28;
}

static int16_t scope_visible_grid_mid_y(void) {
    return (int16_t)(scope_visible_grid_top_y() + scope_visible_grid_height() / 2u);
}

static int16_t scope_channel_base_center_for(uint8_t idx) {
    if (ui.chrome_visible) {
#if SCOPE_UI_SAFE_STUB
        return idx ? 118 : 91;
#else
        return idx ? 111 : 91;
#endif
    }
#if SCOPE_UI_SAFE_STUB
    return idx ? (int16_t)(28 + 190 / 2 + 34) : (int16_t)(28 + 190 / 2 - 30);
#else
    return idx ? (int16_t)(28 + 190 / 2 + 28) : (int16_t)(28 + 190 / 2 - 28);
#endif
}

static int8_t scope_clamp_channel_pos(uint8_t idx, int16_t pos) {
    int16_t base = scope_channel_base_center_for(idx >= 2u ? 0u : idx);
    int16_t min_pos = (int16_t)(scope_visible_grid_top_y() - base);
    int16_t max_pos = (int16_t)(scope_visible_grid_top_y() +
                                (int16_t)scope_visible_grid_height() - 1 -
                                base);

    if (min_pos < -SCOPE_V_POS_LIMIT) {
        min_pos = -SCOPE_V_POS_LIMIT;
    }
    if (max_pos > SCOPE_V_POS_LIMIT) {
        max_pos = SCOPE_V_POS_LIMIT;
    }
    if (pos < min_pos) {
        pos = min_pos;
    } else if (pos > max_pos) {
        pos = max_pos;
    }
    return (int8_t)pos;
}

static void scope_center_channel_zero(uint8_t ch) {
    scope_ch_pos[ch] = scope_clamp_channel_pos(ch, scope_visible_grid_mid_y() - scope_channel_base_center_for(ch));
}

static int32_t scope_signed_round_div(int32_t value, int32_t divisor) {
    if (value >= 0) {
        return (value + divisor / 2) / divisor;
    }
    return (value - divisor / 2) / divisor;
}

static int16_t scope_rescale_cursor_value_for_timebase(int16_t value,
                                                       uint32_t old_unit_ns,
                                                       uint32_t new_unit_ns) {
    enum {
        LIMIT = 127,
    };
    uint8_t negative = 0;
    uint16_t mag;
    uint32_t whole;
    uint32_t rem_step;
    uint32_t rem = 0;

    if (!value || !old_unit_ns || !new_unit_ns) {
        return 0;
    }
    if (value < 0) {
        negative = 1;
        mag = (uint16_t)(-value);
    } else {
        mag = (uint16_t)value;
    }
    whole = old_unit_ns / new_unit_ns;
    rem_step = old_unit_ns % new_unit_ns;
    if (whole > (uint32_t)LIMIT / mag) {
        return negative ? (int16_t)-LIMIT : (int16_t)LIMIT;
    }
    whole *= mag;
    for (uint16_t i = 0; i < mag; ++i) {
        rem += rem_step;
        if (rem >= new_unit_ns) {
            rem -= new_unit_ns;
            ++whole;
            if (whole >= LIMIT) {
                return negative ? (int16_t)-LIMIT : (int16_t)LIMIT;
            }
        }
    }
    if (rem >= (new_unit_ns + 1u) / 2u) {
        ++whole;
    }
    if (whole > LIMIT) {
        whole = LIMIT;
    }
    return negative ? (int16_t)-(int16_t)whole : (int16_t)whole;
}

static uint8_t scope_cursor_x_from_value(uint8_t idx) {
    uint8_t timebase;
    int16_t pos;
    int16_t raw;

    idx = idx ? 1u : 0u;
    timebase = scope_cursor_timebase[idx] < SCOPE_TIMEBASE_COUNT ?
        scope_cursor_timebase[idx] :
        scope_safe_timebase();
    pos = scope_rescale_cursor_value_for_timebase(scope_cursor_time_value[idx],
                                                  scope_timebase_unit_ns[timebase],
                                                  scope_timebase_unit_ns[scope_view_timebase()]);
    raw = (int16_t)(128 + pos);
    if (raw < 0) {
        raw = 0;
    } else if (raw > 255) {
        raw = 255;
    }
    return (uint8_t)raw;
}

static void scope_cursor_time_sync_screen(void) {
    for (uint8_t i = 0; i < 2u; ++i) {
        scope_cursor_x[i] = scope_cursor_x_from_value(i);
    }
}

static void scope_cursor_store_time_from_raw(uint8_t idx) {
    idx = idx ? 1u : 0u;
    scope_cursor_time_value[idx] = (int16_t)scope_cursor_x[idx] - 128;
    scope_cursor_timebase[idx] = scope_view_timebase();
}

static int32_t scope_cursor_level_mv_from_raw(uint8_t raw) {
    return scope_signed_round_div(((int32_t)128 - (int32_t)raw) *
                                      (int32_t)scope_vdiv_mv() *
                                      (int32_t)SCOPE_Y_DIVS,
                                  255);
}

static uint8_t scope_cursor_y_from_level_mv(int32_t mv) {
    int32_t full_scale = (int32_t)scope_vdiv_mv() * (int32_t)SCOPE_Y_DIVS;
    int32_t raw_delta;
    int32_t raw;

    if (full_scale <= 0) {
        return 128;
    }
    raw_delta = scope_signed_round_div(mv * 255, full_scale);
    if (raw_delta < -127) {
        raw_delta = -127;
    } else if (raw_delta > 128) {
        raw_delta = 128;
    }
    raw = 128 - raw_delta;
    if (raw < 0) {
        raw = 0;
    } else if (raw > 255) {
        raw = 255;
    }
    return (uint8_t)raw;
}

static void scope_cursor_level_sync_screen(void) {
    for (uint8_t i = 0; i < 2u; ++i) {
        scope_cursor_y[i] = scope_cursor_y_from_level_mv(scope_cursor_level_mv[i]);
    }
}

static void scope_cursor_store_level_from_raw(uint8_t idx) {
    idx = idx ? 1u : 0u;
    scope_cursor_level_mv[idx] = scope_cursor_level_mv_from_raw(scope_cursor_y[idx]);
}

static const char *scope_y_pos_label(void) {
    static char label[11];
    uint8_t idx = ui.active_ch == 2u ? 1u : 0u;
    int16_t pixels = (int16_t)(scope_visible_grid_mid_y() -
                               scope_channel_base_center_for(idx) -
                               (int16_t)scope_ch_pos[idx]);
    int32_t mv = scope_signed_round_div((int32_t)pixels *
                                             (int32_t)scope_vdiv_mv_for_channel(idx) *
                                             (int32_t)SCOPE_Y_DIVS,
                                         (int32_t)scope_visible_grid_height());

    scope_format_signed_mv(label, mv);
    return label;
}

static void scope_format_cursor_time_pos(char out[12], int16_t value, uint8_t timebase) {
    uint32_t unit_ns = scope_timebase_unit_ns[timebase < SCOPE_TIMEBASE_COUNT ?
                                              timebase :
                                              scope_safe_timebase()];
    char number[11];
    uint8_t n = 0;
    uint8_t negative = value < 0 ? 1u : 0u;
    uint16_t mag = negative ? (uint16_t)(-value) : (uint16_t)value;

    out[n++] = mag ? (negative ? '-' : '+') : '0';
    out[n] = 0;
    if (!mag) {
        return;
    }
    if (unit_ns < 100u) {
        uint32_t ns = (uint32_t)mag * SCOPE_X_DIVS * 10u * unit_ns / 255u;
        if (ns < 1000u) {
            scope_format_u32(number, ns);
            n = scope_append_text(out, n, 12, number);
            n = scope_append_text(out, n, 12, "N");
        } else {
            uint32_t us_x10 = (ns + 50u) / 100u;
            if (us_x10 < 1000u) {
                scope_format_u32(number, us_x10 / 10u);
                n = scope_append_text(out, n, 12, number);
                n = scope_append_text(out, n, 12, ".");
                if (n < 11u) {
                    out[n++] = (char)('0' + us_x10 % 10u);
                    out[n] = 0;
                }
            } else {
                scope_format_u32(number, us_x10 / 10u);
                n = scope_append_text(out, n, 12, number);
            }
            n = scope_append_text(out, n, 12, "U");
        }
    } else if (unit_ns < 100000u) {
        uint32_t us_x10 = ((uint32_t)mag * SCOPE_X_DIVS * unit_ns + 1275u) / 2550u;
        if (us_x10 >= 1000u) {
            scope_format_u32(number, us_x10 / 10u);
            n = scope_append_text(out, n, 12, number);
            n = scope_append_text(out, n, 12, "U");
            (void)n;
            return;
        }
        scope_format_u32(number, us_x10 / 10u);
        n = scope_append_text(out, n, 12, number);
        n = scope_append_text(out, n, 12, ".");
        if (n < 11u) {
                out[n++] = (char)('0' + us_x10 % 10u);
                out[n] = 0;
        }
        n = scope_append_text(out, n, 12, "U");
    } else if (unit_ns < 10000000u) {
        uint32_t ms_x10 = ((uint32_t)mag * SCOPE_X_DIVS * (unit_ns / 1000u) + 1275u) / 2550u;
        if (ms_x10 >= 1000u) {
            scope_format_u32(number, ms_x10 / 10u);
            n = scope_append_text(out, n, 12, number);
            n = scope_append_text(out, n, 12, "M");
            (void)n;
            return;
        }
        scope_format_u32(number, ms_x10 / 10u);
        n = scope_append_text(out, n, 12, number);
        n = scope_append_text(out, n, 12, ".");
        if (n < 11u) {
                out[n++] = (char)('0' + ms_x10 % 10u);
                out[n] = 0;
        }
        n = scope_append_text(out, n, 12, "M");
    } else {
        uint32_t s_x10 = ((uint32_t)mag * SCOPE_X_DIVS * (unit_ns / 10000000u) + 127u) / 255u;
        if (s_x10 >= 1000u) {
            scope_format_u32(number, s_x10 / 10u);
            n = scope_append_text(out, n, 12, number);
            n = scope_append_text(out, n, 12, "S");
            (void)n;
            return;
        }
        scope_format_u32(number, s_x10 / 10u);
        n = scope_append_text(out, n, 12, number);
        n = scope_append_text(out, n, 12, ".");
        if (n < 11u) {
            out[n++] = (char)('0' + s_x10 % 10u);
            out[n] = 0;
        }
        n = scope_append_text(out, n, 12, "S");
    }
    (void)n;
}

static const char *scope_cursor_slot_label(uint8_t idx) {
    if (scope_fft_src == 4u && ui.scope_cursor_mode == SCOPE_CURSOR_BODE) {
        if (bode_cursor_sub == 0u) return idx ? "F2" : "F1";
        if (bode_cursor_sub == 1u) return idx ? "DB2" : "DB1";
        return idx ? "P2" : "P1";
    }
    if (scope_fft_src == 4u) {
        if (ui.scope_cursor_mode == SCOPE_CURSOR_TIME) {
            return idx ? "DB2" : "DB1";
        }
        if (ui.scope_cursor_mode == SCOPE_CURSOR_LEVEL) {
            return idx ? "P2" : "P1";
        }
    }
    if ((scope_fft_src == 1u || scope_fft_src == 2u) && ui.scope_cursor_mode == SCOPE_CURSOR_TIME) {
        return idx ? "F2" : "F1";
    }
    if (ui.scope_cursor_mode == SCOPE_CURSOR_TIME) {
        return idx ? "T2" : "T1";
    }
    if (ui.scope_cursor_mode == SCOPE_CURSOR_LEVEL) {
        return idx ? "Y2" : "Y1";
    }
    return idx ? "C2" : "C1";
}

static void scope_format_signed_float(char out[12], float value, const char *suffix) {
    uint8_t pos = 0;
    uint32_t scaled;
    char number[11];

    if (value < 0) {
        out[pos++] = '-';
        value = -value;
    } else {
        out[pos++] = '+';
    }
    scaled = (uint32_t)(value * 10.0f + 0.5f);
    scope_format_u32(number, scaled / 10u);
    pos = scope_append_text(out, pos, 12, number);
    if (pos < 11u) {
        out[pos++] = '.';
    }
    if (pos < 11u) {
        out[pos++] = (char)('0' + scaled % 10u);
    }
    while (*suffix && pos < 11u) {
        out[pos++] = *suffix++;
    }
    out[pos] = 0;
}

static const char *scope_cursor_pos_label(uint8_t idx) {
    static char label[2][12];
    uint8_t steps = bode_clamp_steps(bode_steps);

    idx = idx ? 1u : 0u;
    if (ui.scope_cursor_mode == SCOPE_CURSOR_OFF) {
        label[idx][0] = '-';
        label[idx][1] = '-';
        label[idx][2] = 0;
    } else if (scope_fft_src == 4u && ui.scope_cursor_mode == SCOPE_CURSOR_BODE) {
        if (bode_cursor_sub == 0u) {
            uint8_t step = (uint8_t)((uint32_t)scope_cursor_x[idx] * (uint32_t)(steps - 1u) / 255u);
            scope_format_frequency_reading(label[idx], bode_step_freq_for(step, steps));
        } else {
            float val;
            if (bode_cursor_sub == 1u) {
                val = 20.0f - (float)scope_cursor_y[idx] * 80.0f / 255.0f;
                scope_format_signed_float(label[idx], val, "DB");
            } else {
                val = 180.0f - (float)scope_cursor_y[idx] * 360.0f / 255.0f;
                scope_format_signed_float(label[idx], val, "~");
            }
        }
    } else if ((scope_fft_src == 1u || scope_fft_src == 2u) && ui.scope_cursor_mode == SCOPE_CURSOR_TIME) {
        float sample_rate_hz = 1000000000.0f / scope_sample_interval_ns();
        uint32_t freq = (uint32_t)(((float)scope_cursor_x[idx] / 255.0f) * (sample_rate_hz / 2.0f) + 0.5f);
        scope_format_frequency_reading(label[idx], freq);
    } else if (ui.scope_cursor_mode == SCOPE_CURSOR_TIME) {
        scope_format_cursor_time_pos(label[idx],
                                     scope_cursor_time_value[idx],
                                     scope_cursor_timebase[idx]);
    } else {
        int32_t mv = scope_cursor_level_mv[idx];
        int32_t abs_mv = mv < 0 ? -mv : mv;
        if (abs_mv >= 10000) {
            char number[11];
            uint8_t n = 0;
            label[idx][n++] = mv < 0 ? '-' : '+';
            scope_format_u32(number, (uint32_t)((abs_mv + 500) / 1000));
            n = scope_append_text(label[idx], n, sizeof(label[idx]), number);
            n = scope_append_text(label[idx], n, sizeof(label[idx]), "V");
            (void)n;
        } else {
            scope_format_signed_mv(label[idx], mv);
        }
    }
    return label[idx];
}

static const char *scope_cursor_delta_chip_label(void) {
    static char label[14];
    uint8_t steps = bode_clamp_steps(bode_steps);

    if (ui.scope_cursor_mode == SCOPE_CURSOR_OFF) {
        label[0] = '-';
        label[1] = '-';
        label[2] = 0;
    } else if (scope_fft_src == 4u && ui.scope_cursor_mode == SCOPE_CURSOR_BODE) {
        if (bode_cursor_sub == 0u) {
            uint8_t s0 = (uint8_t)((uint32_t)scope_cursor_x[0] * (uint32_t)(steps - 1u) / 255u);
            uint8_t s1 = (uint8_t)((uint32_t)scope_cursor_x[1] * (uint32_t)(steps - 1u) / 255u);
            uint32_t f0 = bode_step_freq_for(s0, steps);
            uint32_t f1 = bode_step_freq_for(s1, steps);
            uint32_t df = f0 > f1 ? f0 - f1 : f1 - f0;
            label[0] = 'D'; label[1] = 'F'; label[2] = ' ';
            scope_format_frequency_reading(&label[3], df);
        } else if (bode_cursor_sub == 1u) {
            float d0 = 20.0f - (float)scope_cursor_y[0] * 80.0f / 255.0f;
            float d1 = 20.0f - (float)scope_cursor_y[1] * 80.0f / 255.0f;
            float ddb = d0 > d1 ? d0 - d1 : d1 - d0;
            label[0] = 'D'; label[1] = 'D'; label[2] = ' ';
            scope_format_signed_float(&label[3], ddb, "DB");
        } else {
            float p0 = 180.0f - (float)scope_cursor_y[0] * 360.0f / 255.0f;
            float p1 = 180.0f - (float)scope_cursor_y[1] * 360.0f / 255.0f;
            float ddeg = p0 > p1 ? p0 - p1 : p1 - p0;
            label[0] = 'D'; label[1] = 'P'; label[2] = ' ';
            scope_format_signed_float(&label[3], ddeg, "~");
        }
    } else if ((scope_fft_src == 1u || scope_fft_src == 2u) && ui.scope_cursor_mode == SCOPE_CURSOR_TIME) {
        float sr_hz = 1000000000.0f / scope_sample_interval_ns();
        float f_max = sr_hz / 2.0f;
        uint32_t f0 = (uint32_t)((float)scope_cursor_x[0] / 255.0f * f_max + 0.5f);
        uint32_t f1 = (uint32_t)((float)scope_cursor_x[1] / 255.0f * f_max + 0.5f);
        uint32_t df = f0 > f1 ? f0 - f1 : f1 - f0;
        label[0] = 'D'; label[1] = 'F'; label[2] = ' ';
        scope_format_frequency_reading(&label[3], df);
    } else if (ui.scope_cursor_mode == SCOPE_CURSOR_TIME) {
        scope_format_delta_time(label);
    } else {
        scope_format_delta_level(label);
    }
    if ((label[0] == 'D') && (label[2] == ' ')) {
        return &label[3];
    }
    return label;
}

static void draw_scope_cursor_param_row(uint16_t x, uint16_t y) {
    scope_sanitize_state();
    draw_scope_measure_chip(x,
                            y,
                            UI_PARAM_CHIP_W,
                            "DELTA",
                            scope_cursor_delta_chip_label(),
                            C_GRID,
                            0,
                            0);
    draw_scope_measure_chip((uint16_t)(x + UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP),
                            y,
                            UI_PARAM_CHIP_W,
                            "CURSOR",
                            scope_cursor_chip_label(),
                            C_SCOPE,
                            ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_MODE,
                            ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_MODE);
    draw_scope_measure_chip((uint16_t)(x + (UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP) * 2u),
                            y,
                            UI_PARAM_CHIP_W,
                            scope_cursor_slot_label(0),
                            scope_cursor_pos_label(0),
                            C_SCOPE,
                            ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_FIRST,
                            ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_FIRST);
    draw_scope_measure_chip((uint16_t)(x + (UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP) * 3u),
                            y,
                            UI_PARAM_CHIP_W,
                            scope_cursor_slot_label(1),
                            scope_cursor_pos_label(1),
                            C_SCOPE,
                            ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_SECOND,
                            ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_SECOND);
}

static void draw_scope_move_chip(uint16_t x,
                                 uint16_t y,
                                 uint16_t w,
                                 const char *label,
                                 const char *value,
                                 uint8_t active) {
    ui_draw_chip(x, y, w, label, value, scope_channel_color(ui.active_ch), active, 1);
}

static void draw_scope_move_param_row(uint16_t x, uint16_t y) {
    draw_scope_move_chip(x,
                         y,
                         UI_PARAM_CHIP_W,
                         "MOVE",
                         ui.active_ch == 2u ? "CH2" : "CH1",
                         ui.scope_move_sel == SCOPE_MOVE_SEL_CHANNEL);
    draw_scope_move_chip((uint16_t)(x + UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP),
                         y,
                         UI_PARAM_CHIP_W,
                         "Y POS",
                         scope_y_pos_label(),
                         ui.scope_move_sel == SCOPE_MOVE_SEL_Y);
    draw_scope_move_chip((uint16_t)(x + (UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP) * 2u),
                         y,
                         UI_PARAM_CHIP_W,
                         "X POS",
                         scope_h_pos_label(),
                         ui.scope_move_sel == SCOPE_MOVE_SEL_X);
    draw_scope_move_chip((uint16_t)(x + (UI_PARAM_CHIP_W + UI_PARAM_CHIP_GAP) * 3u),
                         y,
                         UI_PARAM_CHIP_W,
                         "RESET",
                         "ZERO",
                         ui.scope_move_sel == SCOPE_MOVE_SEL_ZERO);
}

static uint8_t softkeys_visible(void) {
    return !ui.chrome_visible && (ui.softkeys_ms || scope_any_menu_open());
}

static void draw_softkeys(void) {
    uint16_t accent = mode_accent();
    if (ui.mode == UI_MODE_DMM) {
        draw_dmm_softkeys();
        return;
    }
    if (ui.mode == UI_MODE_GEN) {
        lcd_rect(0, Y_SOFT, LCD_WIDTH, H_SOFT, D_BG);
        draw_gen_param_row(GEN_PARAM_ROW_X, (uint16_t)(Y_SOFT + 4u));
        return;
    }
    if (ui.mode == UI_MODE_SCOPE) {
        lcd_rect(0, SCOPE_SOFTKEY_TOP, LCD_WIDTH, LCD_HEIGHT - SCOPE_SOFTKEY_TOP, D_BG);
        draw_scope_status_scale();
        if (ui.scope_move_mode) {
            draw_scope_move_param_row(UI_PARAM_ROW_X, (uint16_t)(Y_SOFT + 4u));
        } else if (ui.scope_cursor_menu) {
            draw_scope_cursor_param_row(UI_PARAM_ROW_X, (uint16_t)(Y_SOFT + 4u));
        } else if (ui.scope_channel_menu) {
            draw_scope_channel_param_row(UI_PARAM_ROW_X, (uint16_t)(Y_SOFT + 4u));
        } else if (ui.scope_trigger_menu) {
            draw_scope_trigger_param_row(UI_PARAM_ROW_X, (uint16_t)(Y_SOFT + 4u));
        } else if (ui.scope_measure_menu) {
            draw_scope_measure_param_row(UI_PARAM_ROW_X, (uint16_t)(Y_SOFT + 4u));
        } else {
            draw_scope_param_row(UI_PARAM_ROW_X, (uint16_t)(Y_SOFT + 4u));
        }
        return;
    }
    const char *f1 = ui.mode == UI_MODE_SCOPE ? scope_display_label() : "WAVE";
    const char *f2 = ui.mode == UI_MODE_SCOPE ? "VDIV" : "FREQ";
    const char *f3 = ui.running ? "RUN" : "HOLD";
    const char *f4 = ui.mode == UI_MODE_SCOPE ? scope_cursor_label() : "FREQ";
    if (ui.mode == UI_MODE_GEN) {
        f2 = "PARAM";
        f3 = ui.running ? "STOP" : "START";
        f4 = "VALUE";
    }
    lcd_rect(0, Y_SOFT, LCD_WIDTH, H_SOFT, C_BG);
    draw_softkey(0, f1, accent);
    draw_softkey(1, f2, accent);
    draw_softkey(2, f3, accent);
    draw_softkey(3, f4, accent);
}

static uint8_t dmm_sanitize_mode(uint8_t mode) {
    if (mode == DMM_MODE_CONT) {
        return DMM_MODE_DIODE;
    }
    return mode < DMM_MODE_COUNT ? mode : DMM_MODE_AUTO;
}

static void format_signed_fixed(int32_t value, char out[12]) {
    uint8_t pos = 0;
    uint32_t abs_value;
    uint32_t whole;
    uint16_t frac;

    if (value < 0) {
        out[pos++] = '-';
        abs_value = (uint32_t)(-value);
    } else {
        abs_value = (uint32_t)value;
    }

    whole = abs_value / DMM_VALUE_SCALE;
    frac = (uint16_t)(abs_value % DMM_VALUE_SCALE);
    if (whole > 9999u) {
        ui_text_copy(out, value < 0 ? "-OVER" : "OVER", 10);
        return;
    }

    if (whole >= 1000u) {
        out[pos++] = (char)('0' + whole / 1000u);
    }
    if (whole >= 100u) {
        out[pos++] = (char)('0' + (whole / 100u) % 10u);
    }
    if (whole >= 10u) {
        out[pos++] = (char)('0' + (whole / 10u) % 10u);
    }
    out[pos++] = (char)('0' + whole % 10u);
    out[pos++] = '.';
    out[pos++] = (char)('0' + frac / 1000u);
    out[pos++] = (char)('0' + (frac / 100u) % 10u);
    out[pos++] = (char)('0' + (frac / 10u) % 10u);
    out[pos++] = (char)('0' + frac % 10u);
    out[pos] = 0;
}

static uint8_t dmm_low_current_mode(void) {
    return ui.dmm_mode == DMM_MODE_AC_LO_CURR || ui.dmm_mode == DMM_MODE_DC_LO_CURR;
}

static void dmm_stats_reset(void) {
    dmm_stats.valid = 0;
    dmm_stats.run.count = 0;
    dmm_stats.zero_count = 0;
    dmm_stats.zero_idle = 0;
}

static uint8_t dmm_stat_decimals(void) {
    return dmm_low_current_mode() ? 4u : 3u;
}

static uint8_t dmm_stats_near_zero(int32_t value) {
    if (value < 0) {
        value = -value;
    }
    return value <= 5;
}

static const char *dmm_display_value(void);
static const char *dmm_display_unit(void);

static void dmm_stats_update(void) {
    const char *unit;
    int32_t sample;
    uint8_t decimals;
    uint8_t near_zero;

    if (ui.mode != UI_MODE_DMM || dmm_hold_active) {
        return;
    }
    // A mode-switch placeholder is not a measurement.
    if (!dmm_reading_is_real() || !dmm_value_is_numeric()) {
        dmm_stats_reset();
        return;
    }

    unit = dmm_display_unit();
    decimals = dmm_stat_decimals();
    if (!parse_fixed_decimal(dmm_display_value(), decimals, &sample)) {
        dmm_stats_reset();
        return;
    }
    near_zero = dmm_stats_near_zero(sample);

    uint8_t is_ac = dmm_reading_is_ac();
    if (dmm_stats.is_ac != is_ac) {
        dmm_stats_reset();
        dmm_stats.is_ac = is_ac;
    }
    if (near_zero) {
        if (dmm_stats.zero_count < DMM_STATS_ZERO_RESET_SAMPLES) {
            ++dmm_stats.zero_count;
        }
        if (dmm_stats.zero_count >= DMM_STATS_ZERO_RESET_SAMPLES) {
            dmm_stats.valid = 0;
            dmm_stats.run.count = 0;
            dmm_stats.zero_idle = 1;
            dmm_stats.zero_count = DMM_STATS_ZERO_RESET_SAMPLES;
        }
    } else if (dmm_stats.zero_idle) {
        dmm_stats.valid = 0;
        dmm_stats.run.count = 0;
        dmm_stats.zero_idle = 0;
        dmm_stats.zero_count = 0;
    } else {
        dmm_stats.zero_count = 0;
    }

    if (!dmm_stats.valid ||
        dmm_stats.mode != ui.dmm_mode ||
        dmm_stats.decimals != decimals ||
        !ui_text_equal(dmm_stats.unit, unit)) {
        dmm_stats.valid = 1;
        dmm_stats.mode = ui.dmm_mode;
        dmm_stats.decimals = decimals;
        dmm_running_start(&dmm_stats.run, sample);
        ui_text_copy(dmm_stats.unit, unit, sizeof(dmm_stats.unit));
        if (!near_zero) {
            dmm_stats.zero_idle = 0;
        }
        return;
    }

    dmm_running_add(&dmm_stats.run, sample);
}

static void dmm_reset_statistics(void) {
    dmm_stats_reset();
    dmm_stats_update();
}

static uint8_t dmm_live_open_display(void) {
    return dmm_has_reading() && ui_text_equal(dmm_value_text(), "OPEN");
}

static uint8_t dmm_live_wire_detected(void) {
    return ui.dmm_mode == DMM_MODE_LIVE && dmm_live_wire_alert;
}

static int32_t dmm_display_fixed_value(void) {
    int32_t value = dmm_value_fixed_units();
    // The four-digit input leaves ample room for the factors in 32 bits.
    if (ui.dmm_mode == DMM_MODE_TEMP_F && !dmm_unit_is_fahrenheit()) {
        return value * 9 / 5 + 32 * DMM_VALUE_SCALE;
    }
    if (ui.dmm_mode == DMM_MODE_TEMP && dmm_unit_is_fahrenheit()) {
        return (value - 32 * DMM_VALUE_SCALE) * 5 / 9;
    }
    return value;
}

static const char *dmm_live_display_value(void) {
    if (dmm_live_open_display()) {
        return "OPEN";
    }
    if (!dmm_has_reading()) {
        return "";
    }
    if (ui.dmm_mode == DMM_MODE_LIVE) {
        return "LIVE";
    }
    if (dmm_is_temperature(ui.dmm_mode) && dmm_value_is_numeric() &&
        (ui.dmm_mode == DMM_MODE_TEMP_F) != dmm_unit_is_fahrenheit()) {
        static char converted[12];
        uint8_t decimals = dmm_text_decimals(dmm_value_text());
        if (decimals > 4u) decimals = 4u;
        int32_t step = dmm_pow10((uint8_t)(4u - decimals));
        int32_t value = dmm_display_fixed_value();
        int32_t rounded = (value + (value < 0 ? -step / 2 : step / 2)) / step;
        dmm_format_fixed(rounded, decimals, decimals, 0, converted);
        return converted;
    }
    return dmm_value_text();
}

// Units are spelled in upper case internally and over USB ("MV", "MOHM",
// "UF"), but case is exactly what tells milli from mega: "MOHM" read the same
// whether it meant milliohm or megohm, and "MV" looked like megavolt. Spell
// them properly for the screen; the USB protocol keeps its own spelling so
// existing PC software is unaffected.
static const char *dmm_unit_si_text(const char *raw) {
    if (!raw) {
        return "";
    }
    if (ui_text_equal(raw, "MV")) return "mV";
    if (ui_text_equal(raw, "MA")) return "mA";
    if (ui_text_equal(raw, "UA")) return "uA";
    if (ui_text_equal(raw, "OHM")) return "Ohm";
    if (ui_text_equal(raw, "KOHM")) return "kOhm";
    if (ui_text_equal(raw, "MOHM")) return "MOhm";
    if (ui_text_equal(raw, "NF")) return "nF";
    if (ui_text_equal(raw, "UF")) return "uF";
    if (ui_text_equal(raw, "MF")) return "mF";
    // Temperature. The font carries the degree sign on '~' (see font.c), so
    // the screen can show 23.8 degC instead of the bare word DEG -- and which
    // of the two scales it is, which "DEG" on its own cannot say.
    if (ui_text_equal(raw, "DEG")) return dmm_unit_is_fahrenheit() ? "~F" : "~C";
    return raw;   // V, A and F are unambiguous as they stand
}

static const char *dmm_live_display_unit(void) {
    if (ui.dmm_mode == DMM_MODE_AUTO) {
        return dmm_has_reading() && !ui_text_equal(dmm_value_text(), "AUTO") ? dmm_unit_si_text(dmm_unit_text()) : "";
    }
    if (dmm_live_open_display()) {
        return "";
    }
    if (!dmm_has_reading()) {
        return "";
    }
    if (ui.dmm_mode == DMM_MODE_LIVE) {
        return "";
    }
    if (dmm_is_temperature(ui.dmm_mode)) {
        return ui.dmm_mode == DMM_MODE_TEMP_F ? "~F" : "~C";
    }
    return dmm_unit_si_text(dmm_unit_text());
}

static const char *dmm_rel_display_value(void) {
    const char *unit = dmm_live_display_unit();

    if (!dmm_has_reading() || !dmm_value_is_numeric()) {
        return "-----";
    }
    if (!ui_text_equal(unit, dmm_rel_unit)) {
        return "RANGE";
    }

    format_signed_fixed(dmm_display_fixed_value() - dmm_rel_ref_fixed, dmm_rel_value);
    return dmm_rel_value;
}

static const char *dmm_display_value(void) {
    if (dmm_hold_active) {
        return dmm_hold_value;
    }
    return dmm_rel_active ? dmm_rel_display_value() : dmm_live_display_value();
}

static const char *dmm_display_unit(void) {
    if (dmm_hold_active) {
        return dmm_hold_unit;
    }
    return dmm_rel_active ? dmm_rel_unit : dmm_live_display_unit();
}

static uint8_t dmm_current_mode(void) {
    return ui.dmm_mode == DMM_MODE_AC_HI_CURR ||
           ui.dmm_mode == DMM_MODE_DC_HI_CURR ||
           ui.dmm_mode == DMM_MODE_AC_LO_CURR ||
           ui.dmm_mode == DMM_MODE_DC_LO_CURR;
}

static uint8_t dmm_high_current_mode(void) {
    return ui.dmm_mode == DMM_MODE_AC_HI_CURR || ui.dmm_mode == DMM_MODE_DC_HI_CURR;
}

static uint8_t dmm_voltage_warning_level(void) {
    uint32_t mv;
    uint32_t danger_mv;

    if (!dmm_has_reading() || !dmm_value_is_numeric() || !ui_text_equal(dmm_unit_text(), "V")) {
        return 0;
    }
    if (ui.dmm_mode != DMM_MODE_AUTO && ui.dmm_mode != DMM_MODE_DCV && ui.dmm_mode != DMM_MODE_ACV) {
        return 0;
    }

    mv = dmm_value_milli_units() < 0 ? (uint32_t)(-dmm_value_milli_units()) : (uint32_t)dmm_value_milli_units();
    danger_mv = ui.dmm_mode == DMM_MODE_DCV ? 60000u : 30000u;
    if (mv >= danger_mv) {
        return 2;
    }
    if (mv >= 30000u) {
        return 1;
    }
    return 0;
}

// ---------------------------------------------------------------------------
// Multimeter screen: flat dark theme, rounded cards, anti-aliased type.
// Layout (320x240): status bar 0-22, reading card 26-162, stats 168-204,
// group pills 210-236. Continuity and live-wire states use one tall card
// (26-204) instead of the reading card plus stats.
// ---------------------------------------------------------------------------

enum {
    DMM_X = 8,
    DMM_W = 304,
    DMM_IN_X = 20,
    DMM_IN_W = 280,
    DMM_STATUS_H = 22,
    DMM_CARD_Y = 26,
    DMM_CARD_H = 136,
    DMM_VALUE_Y = DMM_CARD_Y + 27,
    DMM_BAR_Y = DMM_CARD_Y + 113,
    DMM_TALL_H = 178,
    DMM_STATS_Y = 168,
    DMM_STATS_H = 36,
    DMM_STAT_WIDTH = 98,
    DMM_STAT_STEP = 103,
    DMM_KEYS_Y = 210,
    DMM_KEYS_H = 26,
};

static const char *const dmm_mode_names[] = {
    "Auto Detect", "DC Voltage", "AC Voltage", "Resistance",
    "Diode / Continuity", "Capacitance", "Live Wire", "Continuity",
    "Temperature", "AC Current (High)", "DC Current (High)",
    "AC Current (Low)", "DC Current (Low)", "Temperature",
};

// The SI spellings from dmm_unit_si_text(), with the real symbols the
// anti-aliased fonts carry.
static const char *dmm_unit_pretty(const char *unit) {
    if (ui_text_equal(unit, "Ohm")) return "\xCE\xA9";
    if (ui_text_equal(unit, "kOhm")) return "k\xCE\xA9";
    if (ui_text_equal(unit, "MOhm")) return "M\xCE\xA9";
    if (ui_text_equal(unit, "uA")) return "\xC2\xB5" "A";
    if (ui_text_equal(unit, "uF")) return "\xC2\xB5" "F";
    if (ui_text_equal(unit, "~C")) return "\xC2\xB0" "C";
    if (ui_text_equal(unit, "~F")) return "\xC2\xB0" "F";
    return unit;
}

static uint8_t dmm_text_is_number(const char *text) {
    uint8_t digits = 0;
    for (; *text; ++text) {
        if (*text >= '0' && *text <= '9') {
            ++digits;
        } else if (*text != '.' && *text != '-' && *text != '+') {
            return 0;
        }
    }
    return digits != 0;
}

static uint8_t dmm_text_decimals(const char *text) {
    while (*text && *text != '.') {
        ++text;
    }
    if (!*text) {
        return 0;
    }
    uint8_t n = 0;
    while (*++text) {
        ++n;
    }
    return n;
}

static int32_t dmm_pow10(uint8_t n) {
    int32_t v = 1;
    while (n--) {
        v *= 10;
    }
    return v;
}

// Fixed-point (`stored` decimals) to text with `shown` decimals; `trim` drops
// trailing zeros for axis labels.
static void dmm_format_fixed(int32_t value, uint8_t stored, uint8_t shown, uint8_t trim, char out[12]) {
    uint8_t pos = 0;
    char digits[12];
    uint8_t n = 0;
    uint32_t v;

    if (shown > stored) {
        shown = stored;
    }
    if (value < 0) {
        out[pos++] = '-';
        v = (uint32_t)(-value);
    } else {
        v = (uint32_t)value;
    }
    v /= (uint32_t)dmm_pow10((uint8_t)(stored - shown));
    do {
        digits[n++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v || n <= shown);
    while (n > 0 && pos < 10u) {
        if (n == shown && shown) {
            out[pos++] = '.';
        }
        out[pos++] = digits[--n];
    }
    out[pos] = 0;
    if (trim && shown) {
        while (pos > 0 && out[pos - 1u] == '0') {
            out[--pos] = 0;
        }
        if (pos > 0 && out[pos - 1u] == '.') {
            out[--pos] = 0;
        }
    }
}

// The meter IC shows four digits, so the position of its decimal point is
// its current range: "12.35" V is on the 0-100 V range, "1.204" kOhm on the
// 0-10 kOhm range. The bar graph shows the reading against that range, like
// the bar graph of a bench meter, and only rescales when the meter does.
enum { DMM_DISPLAY_DIGITS = 4 };

static int8_t dmm_range_decimals(void) {
    if (dmm_hold_active) {
        return (int8_t)dmm_hold_range_decimals;
    }
    if (!dmm_has_reading() || !dmm_value_is_numeric()) {
        return -1;
    }
    return (int8_t)dmm_text_decimals(dmm_value_text());
}

// Full scale of the current range in fixed-point units with `decimals`
// places; 0 when there is no numeric reading to take a range from.
static int32_t dmm_range_full_scale(uint8_t decimals) {
    int8_t n = dmm_range_decimals();
    if (n < 0) {
        return 0;
    }
    if (n > DMM_DISPLAY_DIGITS) {
        n = DMM_DISPLAY_DIGITS;
    }
    return dmm_pow10((uint8_t)(DMM_DISPLAY_DIGITS - n + decimals));
}

// Draws an icon from font_icons with the top of its box at y.
static int16_t dmm_icon(int16_t x, int16_t y, const char *icon, uint16_t fg, uint16_t bg) {
    return gfx_text(x, y, &font_icons, icon, fg, bg);
}

static void dmm_draw_pill_icon(int16_t right, uint16_t y, const char *icon, const char *label,
                               uint16_t fill, uint16_t fg, uint16_t under, int16_t *left_out) {
    uint16_t icon_w = icon ? (uint16_t)(gfx_text_width(&font_icons, icon) + 3u) : 0u;
    uint16_t w = (uint16_t)(gfx_text_width(&font_small, label) + icon_w + 12u);
    int16_t x = (int16_t)(right - (int16_t)w);
    gfx_round_rect((uint16_t)x, y, w, 15, 7, fill, under);
    if (icon) {
        // Small icons are 9-12 px square; centre them in the 15 px pill.
        int16_t size = (int16_t)(icon_w - 3u);
        dmm_icon((int16_t)(x + 6), (int16_t)(y + (15 - size) / 2), icon, fg, fill);
    }
    gfx_text((int16_t)(x + 6 + (int16_t)icon_w), (int16_t)(y + 1), &font_small, label, fg, fill);
    *left_out = (int16_t)(x - 4);
}

static void dmm_draw_pill(int16_t right, uint16_t y, const char *label, uint16_t fill, uint16_t fg, uint16_t under, int16_t *left_out) {
    dmm_draw_pill_icon(right, y, 0, label, fill, fg, under, left_out);
}

// Battery: a filled body with the percentage inside, split in two colours
// exactly at the fill edge; a small tip, straight left and rounded right.
// Returns 1 when the cell is critically low (alert icon beside it).
static uint8_t ui_draw_status_battery(uint8_t pct_value, uint8_t charging) {
    enum { BX = STATUS_BATTERY_X, BY = 5, BW = 30, BH = 13, BR = 3, TIP_W = 2, TIP_H = 6, TIP_R = 2 };
    uint8_t full = battery_display_full();
    uint8_t low = !charging && !full && pct_value <= BATTERY_WARN_PCT;
    uint8_t critical = low && pct_value <= BATTERY_LOW_PCT;
    uint16_t level = (charging || full) ? D_GREEN : (critical ? D_RED : (low ? D_AMBER : D_TEXT));
    // A low cell has hardly any fill to colour, so the empty body and the
    // number carry the warning (contrast 7.2:1 amber, 5.8:1 red).
    uint16_t empty = critical ? D_RED_TINT : (low ? D_SETTINGS_TINT : D_TRACK);
    uint16_t empty_text = critical ? D_RED_TEXT : (low ? D_AMBER : D_TEXT);
    uint16_t fill = full ? BW : (uint16_t)((uint32_t)(pct_value > 100u ? 100u : pct_value) * BW / 100u);
    uint16_t tx = BX + BW + 1u;
    uint16_t ty = BY + (BH - TIP_H) / 2u;
    char num[4];
    uint16_t tw;
    int16_t nx;

    // Tip first, as the right half of a wider rounded shape; the body
    // then covers its left half and one background column keeps the gap.
    gfx_round_rect((uint16_t)(tx + TIP_W - 2u * TIP_R), ty, 2u * TIP_R, TIP_H, TIP_R, D_TRACK, D_BG);
    lcd_rect((uint16_t)(tx - 1u), BY, 1, BH, D_BG);
    // Body, then the level: the same rounded body in the level colour,
    // cut off where the fill ends. The number is drawn twice, cut at the
    // same edge: dark on the fill, light on the empty part.
    gfx_round_rect(BX, BY, BW, BH, BR, empty, D_BG);
    if (fill) {
        gfx_clip(-32768, (int16_t)(BX + fill - 1u));
        gfx_round_rect(BX, BY, BW, BH, BR, level, D_BG);
        gfx_clip_reset();
    }
    scope_format_u32(num, full ? 100u : pct_value);
    tw = gfx_text_width(&font_small, num);
    nx = (int16_t)(BX + (BW - (int16_t)tw) / 2);
    gfx_clip((int16_t)(BX + fill), 32767);
    gfx_text(nx, BY, &font_small, num, empty_text, empty);
    gfx_clip(-32768, (int16_t)(BX + fill - 1u));
    gfx_text(nx, BY, &font_small, num, D_BG, level);
    gfx_clip_reset();
    return critical;
}

// Free span of the status bar between the title and the icons, kept by
// ui_draw_status_bar for strips drawn into it afterwards.
static int16_t status_free_left, status_free_right;

static void ui_draw_status_bar(const char *title, uint16_t dot) {
    uint8_t pct_value = battery_percent();
    int16_t x;

    lcd_rect(0, 0, LCD_WIDTH, DMM_STATUS_H, D_BG);
    gfx_round_rect(8, 8, 6, 6, 3, dot, D_BG);
    status_free_left = gfx_text(19, 5, &font_small, title, D_TEXT, D_BG);

    {
        uint8_t charging = battery_charge_indicator_visible();
        uint8_t critical = ui_draw_status_battery(pct_value, charging);
        x = (int16_t)(STATUS_BATTERY_X - 4);
        if (charging || critical) {
            dmm_icon((int16_t)(x - 11), 6, charging ? ICON_CHARGE_SM : ICON_ALERT_SM, charging ? D_GREEN : D_RED, D_BG);
            x = (int16_t)(x - 15);
        }
    }
    if (usb_cdc_is_configured()) {
        dmm_icon((int16_t)(x - 12), 5, ICON_USB_SM, D_MUTED, D_BG);
        x = (int16_t)(x - 16);
    }
    if (gen_running || gen_output_applied) {
        dmm_draw_pill(x, 4, "GEN", D_GEN, D_BG, D_BG, &x);
    }
    status_free_right = x;
}

static void dmm_draw_status_bar(void) {
    ui_draw_status_bar("Multimeter", D_ACCENT);
}

static uint16_t dmm_value_color(uint8_t warning) {
    if (warning >= 2u) {
        return D_RED_TEXT;
    }
    if (warning) {
        return D_AMBER;
    }
    return dmm_hold_active ? D_SUB : D_TEXT; // a held reading reads as frozen
}

// A solid tag placed left-aligned at x; returns the x after it.
static int16_t dmm_draw_tag_left(int16_t x, uint16_t y, const char *icon, const char *label,
                                 uint16_t fill, uint16_t fg, uint16_t under) {
    int16_t left;
    uint16_t icon_w = icon ? (uint16_t)(gfx_text_width(&font_icons, icon) + 3u) : 0u;
    uint16_t w = (uint16_t)(gfx_text_width(&font_small, label) + icon_w + 12u);
    dmm_draw_pill_icon((int16_t)(x + (int16_t)w), y, icon, label, fill, fg, under, &left);
    return (int16_t)(x + (int16_t)w);
}

// In AUTO the title names what the meter detected, once it reports a reading.
static const char *dmm_card_title(void) {
    if (dmm_hold_active && dmm_hold_title) return dmm_hold_title;
    if (ui.dmm_mode != DMM_MODE_AUTO || !dmm_has_reading()) return dmm_mode_names[ui.dmm_mode];
    return dmm_auto_title(dmm_unit_text(), dmm_value_text(), dmm_reading_is_ac());
}

static void dmm_draw_card_header(const char *title, uint16_t card_color, uint8_t warning, uint8_t closed) {
    int16_t right = (int16_t)(DMM_X + DMM_W - 12);
    int16_t title_end;

    title_end = gfx_text(DMM_IN_X, DMM_CARD_Y + 7, &font_medium, title, D_SUB, card_color);

    if (dmm_hold_active) {
        dmm_draw_pill_icon(right, DMM_CARD_Y + 8, ICON_PAUSE_SM, "HOLD", D_TEXT, D_BG, card_color, &right); // amber means CAUTION
    }
    if (dmm_rel_active) {
        dmm_draw_pill(right, DMM_CARD_Y + 8, "REL \xCE\x94", D_ACCENT, D_BG, card_color, &right);
    }
    if (warning) {
        // A solid tag, not a frame: frames are what dialogs look like.
        const char *label = warning >= 2u ? "HIGH VOLTAGE" : "CAUTION";
        uint16_t fill = warning >= 2u ? D_RED : D_AMBER;
        int16_t x = (int16_t)(title_end + 8);
        if (x + 27 + (int16_t)gfx_text_width(&font_small, label) <= right) {
            dmm_draw_tag_left(x, DMM_CARD_Y + 8, ICON_ALERT_SM, label, fill, D_BG, card_color);
        }
    } else if (dmm_current_mode()) {
        const char *label = dmm_high_current_mode() ? "USE HI JACK" : "USE LO JACK";
        int16_t x = (int16_t)(title_end + 8);
        if (x + 15 + (int16_t)gfx_text_width(&font_small, label) <= right) {
            dmm_icon(x, DMM_CARD_Y + 8, ICON_PLUG_SM, D_AMBER, card_color);
            gfx_text((int16_t)(x + 15), DMM_CARD_Y + 9, &font_small, label, D_AMBER, card_color);
        }
    } else if (closed) {
        // An open circuit already reads OL.
        int16_t x = (int16_t)(title_end + 8);
        dmm_draw_tag_left(x, DMM_CARD_Y + 8, 0, "CLOSED", D_GREEN, D_BG, card_color);
    }
}

static void dmm_bar_label(char *out, uint8_t size, const char *sign, int32_t fs, uint8_t decimals, const char *unit) {
    char num[12];
    dmm_format_fixed(fs, decimals, decimals, 1, num);
    out[0] = 0;
    ui_text_append(out, sign, size);
    ui_text_append(out, num, size);
    if (unit[0]) {
        ui_text_append(out, " ", size);
        ui_text_append(out, unit, size);
    }
}

static uint16_t dmm_bar_length(uint32_t magnitude, uint32_t full_scale, uint16_t width) {
    if (!full_scale) {
        return 0;
    }
    if (magnitude >= full_scale) {
        return width;
    }
    // Reduce the 140/280-pixel span against the power-of-ten range first.
    // Even at four decimals the remaining product then fits in 32 bits.
    uint32_t divisor = full_scale;
    uint32_t factor = width;
    while (factor) {
        uint32_t remainder = divisor % factor;
        divisor = factor;
        factor = remainder;
    }
    return (uint16_t)(magnitude * (width / divisor) / (full_scale / divisor));
}

// Bar graph of the reading against the meter's current range. Positive
// readings fill from the left on a 0..range axis, negative ones from the
// right on a -range..0 axis. In REL the bar is centred on zero.
typedef struct {
    int32_t scale;
    uint16_t length;
    uint8_t negative;
} dmm_bar_readout_t;

static dmm_bar_readout_t dmm_bar_readout(const char *value) {
    dmm_bar_readout_t bar = {0};
    uint8_t decimals = dmm_stat_decimals();
    int32_t fs = dmm_range_full_scale(decimals);
    int32_t v = 0;

    if (!fs || !dmm_text_is_number(value) || !parse_fixed_decimal(value[0] == '+' ? value + 1 : value, decimals, &v)) {
        return bar;
    }
    bar.scale = fs;
    bar.negative = v < 0;
    bar.length = dmm_bar_length((uint32_t)(v < 0 ? -v : v), fs, dmm_rel_active ? DMM_IN_W / 2u : DMM_IN_W);
    return bar;
}

static void dmm_draw_bar(dmm_bar_readout_t bar, const char *unit, uint16_t card_color, uint16_t fill_color) {
    enum { BAR_Y = DMM_BAR_Y, LABEL_Y = DMM_BAR_Y + 7 };
    uint8_t decimals = dmm_stat_decimals();
    int32_t fs = bar.scale;
    uint16_t len = bar.length;
    char label[24];

    gfx_round_rect(DMM_IN_X, BAR_Y, DMM_IN_W, 6, 3, D_TRACK, card_color);
    if (!fs) return;

    if (dmm_rel_active) {
        uint16_t half = DMM_IN_W / 2u;
        if (len) {
            gfx_round_rect(bar.negative ? (uint16_t)(DMM_IN_X + half - len) : (uint16_t)(DMM_IN_X + half),
                           BAR_Y, len, 6, len < 6u ? 0u : 3u, fill_color, D_TRACK);
        }
        lcd_rect(DMM_IN_X + half - 1u, BAR_Y - 3u, 2, 12, D_TEXT);
        dmm_bar_label(label, sizeof(label), "-", fs, decimals, unit);
        gfx_text(DMM_IN_X, LABEL_Y, &font_small, label, D_MUTED, card_color);
        dmm_bar_label(label, sizeof(label), "+", fs, decimals, unit);
        gfx_text_right(DMM_IN_X + DMM_IN_W, LABEL_Y, &font_small, label, D_MUTED, card_color);
        ui_text_copy(label, "Ref ", sizeof(label));
        ui_text_append(label, dmm_rel_ref_value, sizeof(label));
        gfx_text_center(DMM_IN_X, LABEL_Y, DMM_IN_W, &font_small, label, D_MUTED, card_color);
        return;
    }

    {
        if (len) {
            gfx_round_rect(bar.negative ? (uint16_t)(DMM_IN_X + DMM_IN_W - len) : DMM_IN_X, BAR_Y, len, 6,
                           len < 6u ? 0u : 3u, fill_color, D_TRACK);
        }
        for (uint8_t i = 1; i < 4u; ++i) {
            lcd_rect((uint16_t)(DMM_IN_X + DMM_IN_W * i / 4u), BAR_Y + 8u, 1, 3, D_TRACK);
        }
        if (bar.negative) {
            dmm_bar_label(label, sizeof(label), "-", fs, decimals, unit);
            gfx_text(DMM_IN_X, LABEL_Y, &font_small, label, D_MUTED, card_color);
            gfx_text_right(DMM_IN_X + DMM_IN_W, LABEL_Y, &font_small, "0", D_MUTED, card_color);
        } else {
            gfx_text(DMM_IN_X, LABEL_Y, &font_small, "0", D_MUTED, card_color);
            dmm_bar_label(label, sizeof(label), "", fs, decimals, unit);
            gfx_text_right(DMM_IN_X + DMM_IN_W, LABEL_Y, &font_small, label, D_MUTED, card_color);
        }
    }
}

static void dmm_draw_reading_value(const char *value, const char *unit, uint8_t warning, uint8_t closed) {
    enum { VALUE_Y = DMM_VALUE_Y };
    uint16_t card = D_CARD;
    uint16_t value_color = closed ? D_GREEN : dmm_value_color(warning);
    uint16_t unit_color = (warning || closed) ? value_color : D_ACCENT;
    int16_t x;

    if (!value[0] || ui_text_equal(value, "-----")) {
        // Waiting for the first reading.
        gfx_text(DMM_IN_X, VALUE_Y, &font_huge, "----", D_TRACK, card);
    } else if (ui_text_equal(value, "OPEN")) {
        // Over limit / open circuit, written the way meters write it.
        x = gfx_text(DMM_IN_X, VALUE_Y, &font_huge, "OL", D_SUB, card);
        if (unit[0]) {
            gfx_text((int16_t)(x + 6), (int16_t)(VALUE_Y + font_huge.ascent - font_large.ascent), &font_large, unit, D_MUTED, card);
        }
    } else if (ui_text_equal(value, "AUTO")) {
        // AUTO DETECT before the meter has settled on a quantity.
        gfx_text(DMM_IN_X, VALUE_Y + 26, &font_large, "Detecting", D_MUTED, card);
    } else if (dmm_text_is_number(value) &&
               gfx_text_width(&font_huge, value) + 6u + gfx_text_width(&font_large, unit) <= DMM_IN_W) {
        x = gfx_text(DMM_IN_X, VALUE_Y, &font_huge, value, value_color, card);
        // Units sit on the reading's baseline.
        gfx_text((int16_t)(x + 6), (int16_t)(VALUE_Y + font_huge.ascent - font_large.ascent), &font_large, unit, unit_color, card);
    } else {
        uint16_t color = dmm_text_is_number(value) ? value_color : D_SUB;
        x = gfx_text(DMM_IN_X, VALUE_Y + 26, &font_large, value, color, card);
        if (unit[0]) {
            gfx_text((int16_t)(x + 6), VALUE_Y + 26, &font_large, unit, unit_color, card);
        }
    }

}

typedef struct {
    const char *title;
    dmm_bar_readout_t bar;
    char value[12], unit[6], stats[3][12];
    uint8_t mode, flags, warning, closed, live;
} dmm_readout_t;

enum {
    DMM_DRAW_HEADER = 1u,
    DMM_DRAW_VALUE = 2u,
    DMM_DRAW_BAR = 4u,
    DMM_DRAW_CARD = 7u,
    DMM_DRAW_STAT = 8u,
};

static dmm_readout_t dmm_readouts[2];
static uint8_t dmm_painted_slot, dmm_painted_valid, dmm_damage;

static void dmm_make_readout(dmm_readout_t *out) {
    out->mode = ui.dmm_mode;
    if (out->mode == DMM_MODE_LIVE) {
        out->live = dmm_live_wire_detected();
        return;
    }
    const char *value = dmm_display_value();
    const char *unit = dmm_display_unit();
    uint8_t valid = dmm_stats.valid && dmm_stats.mode == ui.dmm_mode &&
                    ui_text_equal(dmm_stats.unit, unit) && dmm_text_is_number(value);
    uint8_t shown = dmm_text_decimals(value);

    out->title = dmm_card_title();
    out->flags = dmm_hold_active | (dmm_rel_active << 1);
    out->warning = dmm_voltage_warning_level();
    out->closed = (uint8_t)(ui.dmm_mode == DMM_MODE_DIODE && !dmm_hold_active && dmm_diode_continuity_active());
    ui_text_copy(out->unit, dmm_unit_pretty(unit), sizeof(out->unit));

    // REL shows the sign of the difference and the precision of its reference.
    uint8_t relative_number = dmm_rel_active && dmm_text_is_number(value);
    uint8_t sign = relative_number && value[0] != '-';
    if (sign) out->value[0] = '+';
    ui_text_copy(out->value + sign, value, sizeof(out->value) - sign);
    if (relative_number) {
        uint8_t keep = dmm_text_decimals(dmm_rel_ref_value);
        uint8_t has = dmm_text_decimals(out->value);
        if (has > keep) {
            out->value[scope_text_len(out->value) - (has - keep) - (keep == 0u)] = 0;
        }
    }
    out->bar = dmm_is_temperature(ui.dmm_mode) ? (dmm_bar_readout_t){0} : dmm_bar_readout(out->value);

    for (uint8_t i = 0; i < 3u; ++i) {
        if (valid) {
            int32_t v = i == 0u ? dmm_stats.run.min : (i == 1u ? dmm_running_mean(&dmm_stats.run) : dmm_stats.run.max);
            dmm_format_fixed(v, dmm_stats.decimals, shown, 0, out->stats[i]);
        } else {
            ui_text_copy(out->stats[i], "--", sizeof(out->stats[i]));
        }
    }
}

static void dmm_draw_reading_card(const dmm_readout_t *readout, uint8_t parts) {
    gfx_round_rect(DMM_X, DMM_CARD_Y, DMM_W, DMM_CARD_H, 14, D_CARD, D_BG);
    if (parts & DMM_DRAW_HEADER) dmm_draw_card_header(readout->title, D_CARD, readout->warning, readout->closed);
    if (parts & DMM_DRAW_VALUE) {
        dmm_draw_reading_value(readout->value, readout->unit, readout->warning, readout->closed);
    }
    if ((parts & DMM_DRAW_BAR) && !dmm_is_temperature(readout->mode)) {
        uint16_t bar_color = readout->warning >= 2u ? D_RED : (readout->warning ? D_AMBER : D_ACCENT);
        dmm_draw_bar(readout->bar, readout->unit, D_CARD, bar_color);
    }
}

static void dmm_draw_stat(uint8_t i, const char *value) {
    static const char *const labels[3] = {"MIN", "AVG", "MAX"};
    uint16_t x = (uint16_t)(DMM_X + i * DMM_STAT_STEP);
    gfx_round_rect(x, DMM_STATS_Y, DMM_STAT_WIDTH, DMM_STATS_H, 10, D_CARD, D_BG);
    gfx_text((int16_t)(x + 9u), DMM_STATS_Y + 4, &font_small, labels[i], D_MUTED, D_CARD);
    gfx_text((int16_t)(x + 9u), DMM_STATS_Y + 16, &font_medium, value,
             ui_text_equal(value, "--") ? D_MUTED : D_TEXT, D_CARD);
}

// Live wire: one tall card. Detected turns it red; the idle card says how
// to use the mode, which is the one thing people get wrong with it.
static void dmm_draw_live_card(uint8_t detected) {
    enum { CX = DMM_X + 44, CY = DMM_CARD_Y + 86 };
    uint16_t card = detected ? D_RED_CARD : D_CARD;
    uint16_t icon_bg = detected ? D_RED : D_TRACK;

    gfx_round_rect(DMM_X, DMM_CARD_Y, DMM_W, DMM_TALL_H, 14, card, D_BG);
    gfx_text(DMM_IN_X, DMM_CARD_Y + 7, &font_medium, dmm_mode_names[ui.dmm_mode], detected ? D_RED_SUB : D_SUB, card);
    gfx_round_rect(CX - 28, CY - 28, 56, 56, 28, icon_bg, card);
    dmm_icon(CX - 16, CY - 16, ICON_ZAP_XL, detected ? D_BG : D_MUTED, icon_bg);
    if (detected) {
        gfx_text(DMM_X + 88, CY - 28, &font_large, "Detected", D_TEXT, card);
        gfx_text(DMM_X + 89, CY + 6, &font_medium, "Confirm with a voltage reading", D_RED_SUB, card);
    } else {
        gfx_text(DMM_X + 88, CY - 28, &font_large, "No live wire", D_SUB, card);
        gfx_text(DMM_X + 89, CY + 6, &font_medium, "Touch the red probe to the wire", D_MUTED, card);
    }
}

static void draw_dmm_immersive_panel(const dmm_readout_t *readout) {
    lcd_rect(0, DMM_STATUS_H, LCD_WIDTH, DMM_KEYS_Y - DMM_STATUS_H - 2u, D_BG);

    if (ui.dmm_mode == DMM_MODE_LIVE) {
        dmm_draw_live_card(readout->live);
        return;
    }

    dmm_draw_reading_card(readout, DMM_DRAW_CARD);
    for (uint8_t i = 0; i < 3u; ++i) dmm_draw_stat(i, readout->stats[i]);
}

static void dmm_draw_softkey_label(uint8_t mode, int16_t x, uint16_t fg, uint16_t fill) {
    // Smooth versions of the symbols printed on the device's keys, from
    // font_icons. Unit marks sit centred on the capital letters beside them.
    enum {
        W = 71,
        // Capitals (2 px below the text top, 11 px tall) centred in the
        // 26 px pill: rows 7..17 of 0..25.
        TEXT_Y = DMM_KEYS_Y + 5,
        CAP_MID_X2 = 2 * (TEXT_Y + 2) + 11, // twice the capitals' centre (top 2 px, 11 px tall)
        CENTER_Y = DMM_KEYS_Y + 13,
        MARK_H = 11,
        MARK_GAP = 5,
        TEST_H = 20,
        CAP_H = 19,
    };
    const char *text;
    const char *mark;
    switch (mode) {
    case DMM_MODE_DCV:
    case DMM_MODE_ACV:
        text = "V";
        mark = mode == DMM_MODE_ACV ? ICON_KEY_AC : ICON_KEY_DC;
        break;
    case DMM_MODE_AC_HI_CURR:
    case DMM_MODE_DC_HI_CURR:
    case DMM_MODE_AC_LO_CURR:
    case DMM_MODE_DC_LO_CURR:
        text = (mode == DMM_MODE_AC_LO_CURR || mode == DMM_MODE_DC_LO_CURR) ? "mA" : "A";
        mark = (mode == DMM_MODE_AC_HI_CURR || mode == DMM_MODE_AC_LO_CURR) ? ICON_KEY_AC : ICON_KEY_DC;
        break;
    case DMM_MODE_DIODE:
    case DMM_MODE_CONT:
        gfx_text((int16_t)(x + (W - (int16_t)gfx_text_width(&font_icons, ICON_KEY_DIODE_CONT)) / 2),
                 (int16_t)(CENTER_Y - TEST_H / 2), &font_icons, ICON_KEY_DIODE_CONT, fg, fill);
        return;
    case DMM_MODE_CAP:
        gfx_text((int16_t)(x + (W - (int16_t)gfx_text_width(&font_icons, ICON_KEY_CAP)) / 2),
                 (int16_t)(CENTER_Y - CAP_H / 2), &font_icons, ICON_KEY_CAP, fg, fill);
        return;
    default:
        if (mode == DMM_MODE_RES) text = "\xCE\xA9";
        else if (mode == DMM_MODE_TEMP) text = "\xC2\xB0" "C";
        else if (mode == DMM_MODE_TEMP_F) text = "\xC2\xB0" "F";
        else if (mode == DMM_MODE_LIVE) text = "LIVE";
        else text = "AUTO";
        gfx_text_center(x, TEXT_Y, W, &font_medium, text, fg, fill);
        return;
    }
    int16_t total = (int16_t)(gfx_text_width(&font_medium, text) + MARK_GAP + gfx_text_width(&font_icons, mark));
    int16_t end = gfx_text((int16_t)(x + (W - total) / 2), TEXT_Y, &font_medium, text, fg, fill);
    gfx_text((int16_t)(end + MARK_GAP), (int16_t)((CAP_MID_X2 - MARK_H + 1) / 2), &font_icons, mark, fg, fill);
}

// One dot per mode behind a softkey, the current one brighter: shows that
// pressing the key again steps on, and how many modes the group holds.
static void dmm_draw_group_dots(uint8_t group, uint16_t center_x, uint8_t active) {
    enum { DOT = 2, STEP = 5, DOT_Y_OFFSET = 23 };
    uint8_t count = dmm_groups[group].count;
    uint8_t current = dmm_group_choice[group];
    uint16_t x = (uint16_t)(center_x - (count * STEP - (STEP - DOT)) / 2u);

    if (active && dmm_mode_group(ui.dmm_mode, &current) != group) {
        current = 0xFFu; // AUTO is not part of the group
    }
    for (uint8_t i = 0; i < count; ++i) {
        uint16_t on = active ? D_BG : D_SUB;
        uint16_t off = active ? D_MUTED : D_DISABLED;
        lcd_rect((uint16_t)(x + i * STEP), (uint16_t)(DMM_KEYS_Y + DOT_Y_OFFSET), DOT, DOT, i == current ? on : off);
    }
}

static void draw_dmm_softkeys(void) {
    uint8_t selected = ui.dmm_mode == DMM_MODE_AUTO ? DMM_GROUP_VOLTAGE : dmm_mode_group(ui.dmm_mode, 0);
    lcd_rect(0, DMM_KEYS_Y - 2u, LCD_WIDTH, LCD_HEIGHT - DMM_KEYS_Y + 2u, D_BG);
    for (uint8_t i = 0; i < DMM_GROUP_COUNT; ++i) {
        uint16_t x = (uint16_t)(9u + i * 77u);
        uint8_t active = i == selected;
        uint8_t mode = active ? ui.dmm_mode : dmm_groups[i].modes[dmm_group_choice[i]];
        uint16_t fill = active ? D_ACCENT : D_CARD;
        gfx_round_rect(x, DMM_KEYS_Y, 71, DMM_KEYS_H, 13, fill, D_BG);
        dmm_draw_softkey_label(mode, (int16_t)x, active ? D_BG : D_SUB, fill);
        dmm_draw_group_dots(i, (uint16_t)(x + 71u / 2u), active);
    }
}

static void draw_dmm(const dmm_readout_t *readout) {
    lcd_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, D_BG);
    dmm_draw_status_bar();
    draw_dmm_immersive_panel(readout);
    draw_dmm_softkeys();
}

static int16_t scope_sine(uint16_t phase) {
    return scope_sine_lut[(phase >> 2) & 63u];
}

static int16_t scope_sine_interp(uint16_t phase) {
    uint8_t index = (uint8_t)((phase >> 2) & 63u);
    uint8_t next = (uint8_t)((index + 1u) & 63u);
    uint8_t frac = (uint8_t)(phase & 3u);
    int16_t a = scope_sine_lut[index];
    int16_t b = scope_sine_lut[next];

    return (int16_t)(a + ((int16_t)(b - a) * frac + 2) / 4);
}

static int16_t scope_sim_y(uint16_t x, uint8_t ch2, int16_t center, int16_t amp) {
    uint16_t timebase = scope_safe_timebase();
    uint16_t step = (uint16_t)(2u + (timebase < 10u ? timebase : 10u));
    uint16_t phase = (uint16_t)(ui.scope_phase + x * step);

    if (ch2) {
        uint16_t p = (uint16_t)(phase + 80u);
        int16_t level = (p & 0x80u) ? (int16_t)-amp : amp;
        uint8_t edge = (uint8_t)(p & 0x1Fu);
        if (edge < 4u) {
            level = (int16_t)(level * edge / 4);
        }
        return (int16_t)(center + level);
    }

    int16_t fundamental = scope_sine(phase);
    int16_t harmonic = (int16_t)(scope_sine((uint16_t)(phase * 3u + 24u)) / 5);
    int16_t sample = (int16_t)(fundamental + harmonic);
    return (int16_t)(center - sample * amp / 64);
}

static void scope_trace_invalidate(void) {
    if (ui.scope_afterglow) {
        for (uint8_t ch = 0; ch < 2u; ++ch) {
            if (scope_ch_enabled[ch] && scope_trace_cache[ch].valid) {
                scope_after_count[ch] = scope_trace_cache[ch].count;
                for (uint16_t i = 0; i < scope_trace_cache[ch].count; ++i) {
                    scope_after_columns[ch][i] = scope_trace_cache[ch].columns[i];
                }
                scope_after_valid[ch] = 1;
            } else if (!scope_ch_enabled[ch]) {
                scope_after_valid[ch] = 0;
            }
        }
    } else {
        scope_after_valid[0] = 0;
        scope_after_valid[1] = 0;
    }

    scope_trace_cache[0].valid = 0;
    scope_trace_cache[1].valid = 0;
}

static float scope_sqrt(float x) {
    if (x <= 0) return 0;
#if defined(__arm__)
    float v;
    __asm__("vsqrt.f32 %0, %1" : "=t"(v) : "t"(x));
    return v;
#else
    return __builtin_sqrtf(x);
#endif
}

static uint8_t scope_measure_current_slot(void) {
    return scope_measure_hist_pos == 0u ? (uint8_t)(SCOPE_MEASURE_WINDOW - 1u) : (uint8_t)(scope_measure_hist_pos - 1u);
}

#if HW_TARGET_HW40
static float scope_cal_mv_per_code[2][SCOPE_VDIV_COUNT];

static void scope_load_gain_scale(void) {
    for (unsigned ch = 0; ch < 2; ++ch) {
        for (unsigned r = 0; r < SCOPE_VDIV_COUNT; ++r) {
            union { uint32_t bits; float value; } gain = { .bits = ui_settings.scope_gain_bits[ch][r >= 4] };
            // Stock 2.1.0 sample conversion, excluding the probe multiplier.
            scope_cal_mv_per_code[ch][r] = gain.bits ?
                (1000000.0f / (255.0f * scope_vdiv_range_code[r])) / gain.value : 0.0f;
        }
    }
}

static float scope_cal_probe_mv_per_code(uint8_t ch) {
    return scope_cal_mv_per_code[ch][scope_channel_range_index(ch)] * (scope_probe_x10[ch] ? 10 : 1);
}

#endif

static int32_t scope_round_mv(float v) {
    return (int32_t)(v + (v < 0.0f ? -0.5f : 0.5f));
}

static float scope_scale_mv(uint8_t ch, uint8_t range) {
    float probe = scope_probe_x10[ch] ? 10.0f : 1.0f;
#if HW_TARGET_HW40
    if (scope_cal_mv_per_code[ch][range]) return probe * scope_cal_mv_per_code[ch][range];
#endif
    return probe * SCOPE_ADC_MV_NUMERATOR / scope_vdiv_range_code[range];
}

static float scope_current_scale(uint8_t ch) {
    return scope_scale_mv(ch, scope_channel_range_index(ch));
}

static float roll_code(uint8_t ch, uint16_t pos) {
    uint8_t tag = roll_front.ranges[pos];
    if (tag == SCOPE_ROLL_GAP) return SCOPE_NO_SAMPLE;
    uint8_t r = (tag >> (4u * ch)) & 15u;
    float code = (int)roll_front.raw[ch][pos] - 128;
    if (r && r <= SCOPE_VDIV_COUNT && r - 1u != scope_channel_range_index(ch))
        code *= scope_scale_mv(ch, r - 1u) / scope_current_scale(ch);
    return code;
}

static uint8_t scope_adc_byte(float code) {
    if (code == SCOPE_NO_SAMPLE) return 128;
    if (code >= 127) return 255;
    if (code <= -128) return 0;
    return (uint8_t)(128 + scope_round_mv(code));
}

static uint8_t scope_slow_roll_raw_at(uint8_t ch, uint16_t i) {
    return scope_adc_byte(roll_code(ch, roll_index(&roll_front, i)));
}

static int32_t roll_mv(uint8_t ch, uint16_t i) {
    float code = roll_code(ch, roll_index(&roll_front, i));
    return code == SCOPE_NO_SAMPLE ? 0 : scope_round_mv(code * scope_current_scale(ch));
}

static int32_t scope_counts_mv(uint8_t idx, int32_t delta_sum, uint16_t count) {
    if (idx >= 2u) idx = 0;
#if HW_TARGET_HW40
    float scale = scope_cal_probe_mv_per_code(idx);
    if (scale) {
        float codes = (float)delta_sum;
        if (count != 1u) codes /= count;
        return scope_round_mv(codes * scale);
    }
#endif
    int32_t numerator = delta_sum * SCOPE_ADC_MV_NUMERATOR;
    int32_t divisor = (int32_t)count * scope_range_code_for_channel(idx);
    int32_t mv = (numerator + (numerator >= 0 ? divisor / 2 : -divisor / 2)) / divisor;
    return scope_probe_x10[idx] ? mv * 10 : mv;
}

static int32_t scope_sample_mean_mv(uint8_t idx, uint32_t sum, uint16_t count) {
    return count ? scope_counts_mv(idx, (int32_t)sum - (int32_t)count * 128, count) : 0;
}

static uint8_t scope_live_filter(void) {
    return ui.running && ui.scope_trigger_mode != SCOPE_TRIGGER_SINGLE &&
           ui.scope_trigger_mode != SCOPE_TRIGGER_NORMAL && scope_safe_timebase() < 17u;
}

// Smooth the live readout, not the record. Bypass the filter on steps,
// saturated records, triggered shots and slow, already averaged traces.
static void scope_measure_history_store(const float freq[2]) {
    for (unsigned ch = 0; ch < 2; ++ch) {
        const scope_levels_t *s = &scope_levels[ch];
        float d = s->mean - scope_smooth_mean[ch];
        float power = s->mean_square - scope_smooth_square[ch];
        float limit = 2.0f + (s->max - s->min) * 0.05f;
        if (!scope_measure_hist_ready || !scope_live_filter() || s->high_clip || s->low_clip ||
            d*d > limit*limit || __builtin_fabsf(power) > 4.0f + 0.15f*s->mean_square) {
            scope_smooth_mean[ch] = s->mean;
            scope_smooth_square[ch] = s->mean_square;
        } else {
            scope_smooth_mean[ch] += d * 0.2f;
            scope_smooth_square[ch] += power * 0.2f;
        }
        if (!scope_measure_hist_ready)
            for (unsigned i = 0; i < SCOPE_MEASURE_WINDOW; ++i)
                scope_measure_freq_hist[ch][i] = freq[ch];
        scope_measure_freq_hist[ch][scope_measure_hist_pos] = freq[ch];
    }
    scope_measure_hist_pos = (scope_measure_hist_pos + 1u) % SCOPE_MEASURE_WINDOW;
    scope_measure_hist_ready = 1;
}

typedef struct {
    uint32_t sum, squares;
    uint8_t min, max;
} scope_raw_stats_t;

static inline void scope_accumulate_raw(scope_raw_stats_t *s, uint8_t raw) {
    if (raw < s->min) s->min = raw;
    if (raw > s->max) s->max = raw;
    int32_t delta = (int32_t)raw - 128;
    s->sum += raw;
    s->squares += (uint32_t)(delta * delta);
}

static scope_signal_t scope_signal(unsigned ch, uint16_t start, uint16_t count, uint8_t roll) {
    return (scope_signal_t){
        .raw = roll ? 0 : scope_samples + scope_raw_index(0, ch),
        .roll = roll ? scope_roll_codes[ch] : 0, .start = start, .count = count,
#if LEGACY_RING_TRIGGER
        .mono = scope_record_channel != 0,
#endif
    };
}

static float scope_period_hz(float samples) {
    return samples > 0 ? 1.0e9f / (samples * scope_sample_interval_ns()) : 0;
}

static uint8_t scope_need_transitions(uint8_t ch) {
    return scope_measure_visible && (scope_measure_enabled_for(ch, SCOPE_MEASURE_RISE) ||
                                      scope_measure_enabled_for(ch, SCOPE_MEASURE_FALL));
}

static float scope_measure_window_frequency(uint8_t ch) {
    uint8_t bit = 1u << ch;
    uint8_t transitions = scope_need_transitions(ch);
    if (!(scope_freq_window.known & bit) || (transitions && !(scope_freq_window.transitions & bit))) {
        scope_signal_t s = scope_signal(ch, scope_freq_window.start, scope_freq_window.count, scope_freq_window.roll);
        scope_record_edges[ch] = scope_edges(s, &scope_levels[ch], transitions);
        scope_freq_window.known |= bit;
        if (transitions) scope_freq_window.transitions |= bit;
    }
    return scope_period_hz(scope_record_edges[ch].period);
}

static scope_levels_t scope_raw_levels(const scope_raw_stats_t *s, uint16_t count) {
    if (!count) return (scope_levels_t){0};
    return (scope_levels_t){(int)s->min - 128, (int)s->max - 128,
        (float)((int32_t)s->sum - 128 * count) / count, (float)s->squares / count,
        count, s->min == 0, s->max == 255};
}

static scope_levels_t scope_roll_levels(uint8_t ch, uint16_t start, uint16_t count) {
    scope_levels_t m = {0};
    for (unsigned i = start; i < start + count; ++i) {
        float v = scope_roll_codes[ch][i];
        if (v == SCOPE_NO_SAMPLE) continue;
        uint8_t raw = roll_front.raw[ch][roll_index(&roll_front, i)];
        if (!m.count || v < m.min) m.min = v;
        if (!m.count || v > m.max) m.max = v;
        m.low_clip |= raw == 0;
        m.high_clip |= raw == 255;
        m.mean += v;
        m.mean_square += v*v;
        ++m.count;
    }
    if (m.count) {
        m.mean /= m.count;
        m.mean_square /= m.count;
    }
    return m;
}

static void scope_collect_stats(uint16_t start, uint16_t count, uint8_t roll) {
    scope_raw_stats_t stats[2] = {{.min = 255}, {.min = 255}};
    const uint8_t *ch0 = scope_samples + scope_raw_index(start, 0);
    const uint8_t *ch1 = scope_samples + scope_raw_index(start, 1);
    uint8_t channels = count ? (scope_ch_enabled[0] | (scope_ch_enabled[1] << 1)) : 0;
    if (scope_record_channel) channels &= scope_record_channel;
    if (roll) {
        for (uint8_t ch = 0; ch < 2u; ++ch) {
            if (!(channels & (1u << ch))) continue;
            for (uint16_t i = 0; i < count; ++i)
                scope_roll_codes[ch][i] = roll_code(ch, roll_index(&roll_front, i));
        }
    } else if (channels == 3u) {
        for (uint16_t i = 0; i < count; ++i) {
            scope_accumulate_raw(&stats[0], ch0[i * 2u]);
            scope_accumulate_raw(&stats[1], ch1[i * 2u]);
        }
    } else if (channels) {
        scope_raw_stats_t *s = &stats[channels == 2u];
        const uint8_t *raw = channels == 2u ? ch1 : ch0;
        for (uint16_t i = 0; i < count; ++i) scope_accumulate_raw(s, raw[i * scope_stride()]);
    }
    scope_freq_window.start = start;
    scope_freq_window.count = count;
    scope_freq_window.roll = roll;
    scope_gate_known = 0;
    scope_freq_window.known = scope_freq_window.transitions = 0;
    uint8_t stream = scope_stream_active && usb_cdc_is_configured();
    float freq[2] = {0};
    for (uint8_t ch = 0; ch < 2u; ++ch) {
        scope_levels_t *m = &scope_levels[ch];
        if (!(channels & (1u << ch))) {
            *m = (scope_levels_t){0};
            scope_min_raw[ch] = scope_max_raw[ch] = scope_avg_raw[ch] = 128;
            scope_mean_mv[ch] = 0;
            continue;
        }
        *m = roll ? scope_roll_levels(ch, 0, count) : scope_raw_levels(&stats[ch], count);
        scope_min_raw[ch] = scope_adc_byte(m->min);
        scope_max_raw[ch] = scope_adc_byte(m->max);
        scope_avg_raw[ch] = roll ? scope_adc_byte(m->mean) : stats[ch].sum / count;
        scope_mean_mv[ch] = roll ? scope_round_mv(m->mean * scope_current_scale(ch)) :
                            scope_sample_mean_mv(ch, stats[ch].sum, count);
        uint16_t timing = scope_measure_mask[ch] & ~(scope_measure_bit(SCOPE_MEASURE_AC_RMS) |
                          (scope_measure_bit(SCOPE_MEASURE_FREQ) - 1u));
        if (!scope_frame_peak && (stream || (scope_measure_visible && scope_measure_gate == MEAS_RECORD && timing)))
            freq[ch] = scope_measure_window_frequency(ch);
    }
    if (scope_frame_peak) scope_measure_hist_ready = 0;
    else scope_measure_history_store(freq);
}

static void scope_compute_stats(void) {
    uint8_t timebase = scope_safe_timebase();
    uint16_t start = timebase < 21u ? SCOPE_CAPTURE_GUARD : 0u;
    uint16_t end = timebase < 21u ? scope_record_count() - SCOPE_CAPTURE_GUARD : SCOPE_VISIBLE_SAMPLE_COUNT;
    scope_collect_stats(start, end - start, 0);
}

static uint16_t scope_slow_roll_interval_ms(void) {
    uint16_t sample_ms = scope_roll_sample_ms(scope_safe_timebase());
    return sample_ms < SCOPE_SLOW_ROLL_MIN_MS ? SCOPE_SLOW_ROLL_MIN_MS : sample_ms;
}

static uint16_t scope_normal_frame_interval_ms(void) {
    uint8_t timebase = scope_safe_timebase();

    if (timebase >= 15u && timebase <= 18u) {
        return 20u;
    }
    if (timebase >= 13u) {
        return 30u;
    }
    return SCOPE_FRAME_MS;
}

static uint16_t scope_frame_interval_ms(void) {
    if (scope_slow_roll_active()) return scope_slow_roll_interval_ms();
    if (ui.scope_trigger_mode == SCOPE_TRIGGER_AUTO && scope_auto_sweep == SWEEP_RETRY) return 20u;
    return scope_normal_frame_interval_ms();
}

static void scope_slow_roll_update_stats(void) {
    scope_collect_stats(0, scope_slow_roll_count, 1);
}

static uint8_t scope_trigger_crossed(uint8_t prev, uint8_t cur) {
    uint8_t level = ui.scope_trigger_level;

    if (ui.scope_trigger_edge) {
        return prev >= level && cur < level;
    }
    return prev <= level && cur > level;
}

static void roll_append(scope_roll_record_t *record, const scope_roll_point_t *point) {
    uint16_t at = roll_index(record, record->count);
    record->raw[0][at] = point->raw[0];
    record->raw[1][at] = point->raw[1];
    record->ranges[at] = point->ranges;
    if (record->count == SCOPE_SLOW_ROLL_MAX_POINTS) {
        record->first = roll_index(record, 1u);
    } else {
        ++record->count;
    }
}

// Test each adjacent pair exactly once, including across a timer batch.
// A range change or missed tick must never look like a signal edge.
static uint8_t roll_capture_triggered(const scope_roll_point_t *point) {
    uint8_t src = scope_trigger_source_index();
    if (scope_roll_trigger_pending) {
        --scope_roll_post_left;
    } else if (roll_pending.count && scope_ch_enabled[src] && point->ranges != SCOPE_ROLL_GAP) {
        uint16_t prev = roll_index(&roll_pending, roll_pending.count - 1u);
        if (roll_pending.ranges[prev] == point->ranges &&
            scope_trigger_crossed(roll_pending.raw[src][prev], point->raw[src])) {
            scope_roll_trigger_pending = 1;
            scope_roll_post_left = SCOPE_SLOW_ROLL_MAX_POINTS - 1u - scope_trigger_screen_sample_pos();
        }
    }
    roll_append(&roll_pending, point);
    if (!scope_roll_trigger_pending || scope_roll_post_left) return 0;
    scope_roll_trigger_pending = 0;
    // Publish only at the exact last post-trigger sample. Leave any later
    // points in the FIFO for the next record, including for a right-edge hit.
    roll_front.first = 0;
    roll_front.count = roll_pending.count;
    for (uint16_t i = 0; i < roll_front.count; ++i) {
        uint16_t p = roll_index(&roll_pending, i);
        roll_front.raw[0][i] = roll_pending.raw[0][p];
        roll_front.raw[1][i] = roll_pending.raw[1][p];
        roll_front.ranges[i] = roll_pending.ranges[p];
    }
    scope_roll_display_offset = SCOPE_SLOW_ROLL_MAX_POINTS - roll_front.count;
    if (ui.scope_trigger_mode == SCOPE_TRIGGER_SINGLE) {
        ui.running = 0;
        scope_hw_slow_stop();
    }
    return 1;
}

static uint8_t scope_roll_poll(void) {
    if (scope_slow_roll_timebase != scope_safe_timebase()) {
        scope_slow_roll_reset();
        scope_hw_slow_start(ui.scope_timebase);
    }
    uint8_t triggered = !scope_auto_channel_mask &&
        (ui.scope_trigger_mode == SCOPE_TRIGGER_NORMAL || ui.scope_trigger_mode == SCOPE_TRIGGER_SINGLE);
    if (!triggered) scope_roll_trigger_reset();
    scope_roll_point_t point;
    uint16_t added = 0;
    uint8_t published = 0;
    while (added < SCOPE_SLOW_ROLL_MAX_POINTS && scope_hw_slow_take(&point)) {
        ++added;
        if (triggered) {
            if (!roll_capture_triggered(&point)) continue;
            published = 1;
            break;
        }
        roll_append(&roll_front, &point);
        scope_roll_display_offset = 0;
    }
    if (!added || (triggered && !published)) return 0;
    scope_slow_roll_seq += triggered ? SCOPE_SLOW_ROLL_MAX_POINTS : added;
#if LEGACY_RING_TRIGGER
    scope_frame_peak = 0;
#endif
    scope_frame_valid = 1;
    ++scope_frame_id;
    scope_trigger_locked = 0;
    scope_trigger_offset = 0;
    scope_slow_roll_update_stats();
    scope_auto_channel_service();
    scope_trace_invalidate();
    return 1;
}

static uint8_t scope_find_trigger_offset(const uint8_t *samples, uint16_t *offset) {
    uint8_t src = scope_trigger_source_index();
    uint16_t visible_samples = scope_visible_sample_count();
    uint16_t trigger_screen_pos = scope_trigger_screen_sample_pos();
    scope_window_margins_t margins = scope_window_margins();
    // Both samples of a crossing and the entire resulting viewport must be valid.
    uint16_t first = margins.left + (trigger_screen_pos ? trigger_screen_pos : 1u);
    uint16_t last = (uint16_t)(scope_record_count() - visible_samples + trigger_screen_pos - margins.right);

    if (!samples || !offset ||
        ui.scope_display != SCOPE_DISPLAY_YT ||
        !scope_ch_enabled[src]) {
        return 0;
    }

    for (uint16_t i = first; i <= last; ++i) {
        uint8_t prev = samples[scope_raw_index(i - 1u, src)];
        uint8_t cur = samples[scope_raw_index(i, src)];
        if (scope_trigger_crossed(prev, cur)) {
            *offset = (uint16_t)(i - trigger_screen_pos);
            return 1;
        }
    }
    return 0;
}

static void scope_publish_capture(void) {
    scope_front ^= 1u;
}

static uint16_t scope_trigger_anchor(void) {
    // Software triggering returns the window start; the ring returns the edge.
    return scope_trigger_offset + (LEGACY_RING_TRIGGER ? 0u : scope_trigger_screen_sample_pos());
}

// Latch the crossing with the record. A hardware trigger alone does not
// guarantee that the decimated samples still straddle the threshold.
static int32_t scope_crossing_time(uint16_t anchor) {
    uint16_t guard = scope_yt_capture_guard();
    if (anchor <= guard || anchor >= scope_record_count() - guard) return -1;
    const uint8_t *p = scope_samples + scope_raw_index(anchor, scope_trigger_source_index());
    int span = p[0] - p[-(int)scope_stride()];
    int past = p[0] - ui.scope_trigger_level;
    if (ui.scope_trigger_edge) {
        span = -span;
        past = -past;
    }
    if (span <= 0 || past < 0 || past > span) return -1;
    return anchor * SCOPE_PHASE_ONE - (past * SCOPE_PHASE_ONE + span / 2) / span;
}

static void scope_auto_sweep_arm(uint32_t now) {
    scope_auto_sweep_start = now;
    scope_auto_sweep = SWEEP_ARMED;
}

#if LEGACY_RING_TRIGGER
static uint8_t scope_ring_use_edge(void) {
    return ui.scope_display == SCOPE_DISPLAY_YT && ui.scope_trigger_mode != SCOPE_TRIGGER_FREE &&
           scope_ch_enabled[scope_trigger_source_index()] && !scope_auto_zero_active &&
           !scope_auto_channel_mask && !scope_auto_time_active && !bode_is_sweeping;
}

static uint8_t scope_ring_select(uint8_t forced) {
    uint8_t source = scope_record_channel ? scope_record_channel - 1u : scope_trigger_source_index();
    return scope_hw_ring_select(source, ui.scope_trigger_level, ui.scope_trigger_edge,
                                forced, scope_peak_active(), scope_record_channel != 0);
}

static uint16_t scope_ring_anchor(const uint8_t *p, uint8_t peak) {
    const unsigned mid = scope_record_count() / 2u;
    const unsigned radius = SCOPE_RING_RADIUS * (scope_record_channel ? 2u : 1u);
    uint16_t best = mid, dist = radius + 1u;
    p += scope_raw_index(0, scope_trigger_source_index());
    // In Peak Detect, compare successive maxima for a rising edge, minima
    // for a falling one. Never treat the order within a bin as an edge.
    unsigned stride = peak ? 2u : 1u;
    if (peak && !ui.scope_trigger_edge) p += 2;
    for (unsigned i = mid-radius; i <= mid+radius; i += stride) {
        uint8_t a = p[scope_stride()*(i-stride)] >= ui.scope_trigger_level;
        uint8_t b = p[scope_stride()*i] >= ui.scope_trigger_level;
        unsigned d = i < mid ? mid-i : i-mid;
        if (a != b && a == ui.scope_trigger_edge && d < dist) { best = i; dist = d; }
    }
    return best; // A decimated record need not contain the physical edge.
}
#endif

static uint8_t scope_trigger_accepts_capture(uint8_t found, uint32_t now) {
    if (scope_auto_channel_mask || ui.scope_trigger_mode == SCOPE_TRIGGER_FREE) {
        return 1;
    }
    if (scope_slow_roll_active()) {
        return 1;
    }
    if (ui.scope_display != SCOPE_DISPLAY_YT ||
        !scope_ch_enabled[scope_trigger_source_index()]) {
        return 1;
    }
    if (ui.scope_trigger_mode == SCOPE_TRIGGER_AUTO) {
        if (scope_auto_time_active || bode_is_sweeping) return 1;
        if (found) {
            scope_auto_sweep_arm(now);
            return 1;
        }
        if (scope_auto_sweep == SWEEP_FREE) return 1;
        if (now - scope_auto_sweep_start < SCOPE_AUTO_SWEEP_CYCLES) {
            scope_auto_sweep = SWEEP_RETRY;
            return 0;
        }
        scope_auto_sweep = SWEEP_FREE;
        return 1;
    }
    return found;
}

static uint32_t scope_rearm_block(void) {
    scope_hw_arm();
#if HW_TARGET_HW40
    uint8_t pause_ms = scope_hw4_post_arm_ms(scope_timebase_unit_ns_value());
    if (pause_ms) return scope_hw4_wait_ms(pause_ms);
#endif
    return 0;
}

#if LEGACY_RING_TRIGGER && SCOPE_HW_CAPTURE
// Start the DMA between UI ticks, never into the bank that is being displayed.
uint8_t ui_scope_idle(void) {
    if (!SCOPE_UI_SAFE_STUB && ui.mode == UI_MODE_SCOPE && ui.running &&
        ui.overlay == UI_OVERLAY_NONE && !scope_slow_roll_active() &&
        !scope_auto_zero_active && !bode_is_sweeping) {
        return scope_hw_prefetch(scope_capture_samples) && scope_live_ring();
    } else {
        fpga_capture_discard();
    }
    return 0;
}
#endif

static uint8_t scope_poll_frame(uint8_t *arm_after_render) {
    *arm_after_render = 0;
    scope_auto_timeout_service();
    if (!scope_hw_enabled()) {
        scope_frame_valid = 0;
        ++scope_frame_id;
        if (ui.scope_display == SCOPE_DISPLAY_ROLL) {
            scope_roll_offset = (uint16_t)((scope_roll_offset + 19u) & (SCOPE_SAMPLE_COUNT - 1u));
        }
        scope_trace_invalidate();
        return 1;
    }

    uint16_t trigger_offset = 0;
    uint8_t trigger_found;
#if LEGACY_RING_TRIGGER
    if (scope_record_channel != scope_desired_channel()) {
        scope_apply_settings();
        return 0;
    }
#endif
    if (scope_slow_roll_active()) return scope_roll_poll();

    if (ui.scope_trigger_mode == SCOPE_TRIGGER_AUTO && scope_auto_sweep == SWEEP_IDLE) {
        scope_auto_sweep_arm(board_wall_cycles());
    }
#if LEGACY_RING_TRIGGER
    uint8_t edge = scope_ring_use_edge();
    uint8_t forced = !edge || (ui.scope_trigger_mode == SCOPE_TRIGGER_AUTO && scope_auto_sweep == SWEEP_FREE);
    if (scope_ring_select(forced)) {
        scope_hw_arm(); // Ignore a capture armed with the old source, level or mode.
        if (edge && !forced) scope_auto_sweep_arm(board_wall_cycles());
        return 0;
    }
#endif
    if (!scope_hw_read_capture(scope_capture_samples, SCOPE_SAMPLE_BYTES, scope_safe_timebase())) {
#if LEGACY_RING_TRIGGER
        // READY wins the race with the deadline. Only rearm once: the forced
        // acquisition must itself reach READY, including at slow sample rates.
        if (!forced && ui.scope_trigger_mode == SCOPE_TRIGGER_AUTO &&
            board_wall_cycles() - scope_auto_sweep_start >= SCOPE_AUTO_SWEEP_CYCLES) {
            scope_auto_sweep = SWEEP_FREE;
            scope_ring_select(1);
            scope_hw_arm();
        }
#endif
        return 0;
    }
    uint32_t paused_cycles = 0;
    // The completed block is in RAM; the FPGA has not been rearmed. Drain
    // LCD DMA synchronously here, even if this frame will fail the trigger.
    uint8_t live = scope_live_ring();
    if (!live && scope_lcd_between_captures(scope_timebase_unit_ns_value())) {
        uint32_t before_panel = board_wall_cycles();
        lcd_flush_pending();
        paused_cycles = board_wall_cycles() - before_panel;
    }
    // On legacy hardware LCD updates disturb CH2 during the next dense Y-T capture.
    // Autoset and Bode own their configuration changes and rearm sequence.
    uint8_t quiet = (live || scope_dense_capture(scope_timebase_unit_ns_value())) &&
                    ui.scope_display == SCOPE_DISPLAY_YT && !scope_auto_time_active &&
                    !scope_auto_channel_mask && !bode_is_sweeping;
#if LEGACY_RING_TRIGGER
    if (edge && forced) {
        scope_ring_select(0); // This record is free-running; the next one should look for an edge.
        scope_auto_sweep_arm(board_wall_cycles());
    }
#endif
    // Leave SINGLE stopped until we know whether another acquisition is
    // necessary. Continuous modes can overlap acquisition and processing.
    uint8_t single = ui.scope_trigger_mode == SCOPE_TRIGGER_SINGLE && !scope_auto_channel_mask &&
                     ui.scope_display == SCOPE_DISPLAY_YT && scope_ch_enabled[scope_trigger_source_index()];
    if (!single && !quiet) paused_cycles += scope_rearm_block();
#if LEGACY_RING_TRIGGER
    if (edge) {
        trigger_found = !forced;
        if (trigger_found) trigger_offset = scope_ring_anchor(scope_capture_samples, scope_peak_active());
    } else
#endif
    if (ui.scope_trigger_mode != SCOPE_TRIGGER_FREE && ui.scope_display == SCOPE_DISPLAY_YT &&
        scope_ch_enabled[scope_trigger_source_index()]) {
        trigger_found = scope_find_trigger_offset(scope_capture_samples, &trigger_offset);
#if LEGACY_RING_TRIGGER
        if (trigger_found) trigger_offset += scope_trigger_screen_sample_pos();
#endif
    } else {
        trigger_found = 0;
    }
    // A post-arm wait belongs to the next capture, not this capture's AUTO timeout.
    if (
#if LEGACY_RING_TRIGGER
        !forced &&
#endif
        !scope_trigger_accepts_capture(trigger_found, board_wall_cycles() - paused_cycles)) {
        if (quiet || single) scope_rearm_block();
        return 0;
    }
    *arm_after_render = quiet && !single;
    scope_publish_capture();
#if LEGACY_RING_TRIGGER
    scope_frame_peak = scope_peak_active();
#endif
    scope_frame_valid = 1;
    ++scope_frame_id;
    if (ui.scope_display == SCOPE_DISPLAY_ROLL) {
        scope_roll_offset = (uint16_t)((scope_roll_offset + 19u) & (SCOPE_SAMPLE_COUNT - 1u));
    }
    scope_compute_stats();
    scope_trigger_locked = trigger_found ? 1u : 0u;
    scope_trigger_offset = trigger_found ? trigger_offset : 0;
    scope_crossing_q12 = trigger_found && !scope_frame_peak ? scope_crossing_time(scope_trigger_anchor()) : -1;
    if (trigger_found && single) {
        ui.running = 0;
    }
    if (scope_auto_time_service()) {
        scope_trace_invalidate();
        return 1;
    }
    scope_auto_channel_service();
    scope_trace_invalidate();
    return 1;
}

typedef struct {
    uint8_t paint;
    uint8_t rearm;
    uint8_t tail;
} scope_frame_step_t;

// The back bank may be ready many times in one display period. Consume
// every record, but spend the display deadline only on a completed one.
static scope_frame_step_t scope_step_frames(uint32_t elapsed_ms) {
    scope_frame_step_t step = {0};
    uint16_t period = scope_frame_interval_ms();
    uint32_t next = ui.scope_ms + elapsed_ms;
    uint32_t age = scope_frame_age_ms + elapsed_ms;
    uint8_t live = scope_live_ring();
    uint8_t due = next >= period;
    scope_frame_age_ms = age > 60000u ? 60000u : (uint16_t)age;
    ui.scope_ms = (uint16_t)(due ? next % period : next);
    if (!live && !due) return step;

    uint8_t first = !scope_frame_valid;
    if (!scope_poll_frame(&step.rearm)) {
        // NORMAL can stop delivering frames before the readout deadline.
        // Reuse the normal tail window for the last accepted record only.
        uint8_t last_readout = due && age >= period && ui.scope_trigger_mode == SCOPE_TRIGGER_NORMAL &&
            scope_measure_visible && scope_frame_valid && !scope_readouts.delay_ms &&
            scope_readouts.pending && ui.overlay == UI_OVERLAY_NONE;
        if (live && due) {
            // Do not lose a refresh when the timer wakes us just before READY.
            ui.scope_ms = period;
            // A NORMAL burst can end with a newer record than the LCD. Give
            // the next trigger a full display period before showing that tail.
            if (last_readout || (scope_paint_pending && age >= period && ui.scope_trigger_mode == SCOPE_TRIGGER_NORMAL)) {
                step.paint = step.tail = 1;
                scope_paint_pending = 0;
                ui.scope_ms = 0;
            }
        } else if (last_readout) {
            step.paint = 1;
        }
        return step;
    }

    uint16_t interval = (uint16_t)((scope_frame_age_ms + 5u) / 10u);
    scope_frame_interval_x10ms = interval > 999u ? 999u : interval;
    scope_frame_age_ms = 0;
    step.paint = due || first || !ui.running;
    scope_paint_pending = !step.paint;
    return step;
}

static void scope_finish_frame(scope_frame_step_t step) {
#if LEGACY_RING_TRIGGER
    // For a trailing NORMAL frame draw into RAM first. Only the actual
    // bus transfer needs a gap. Leave a concurrent READY record intact.
    if (step.tail) step.rearm = scope_hw_ring_hold_unfinished();
    if (step.rearm || step.tail) lcd_flush_pending();
#endif
    if (step.rearm) scope_hw_arm();
}

static void scope_apply_settings_keep_frame(uint8_t keep_frame) {
    scope_paint_pending = 0;
    scope_readouts.delay_ms = 0;
    scope_readouts.pending = 0;
    scope_auto_sweep = SWEEP_IDLE;
    scope_auto_zero_active = 0;
    scope_auto_zero_mask = 0;
    if (!keep_frame) {
        scope_clear_hold_zoom();
#if LEGACY_RING_TRIGGER
        scope_frame_peak = 0;
#endif
        scope_frame_valid = 0;
        scope_trigger_offset = 0;
        scope_trigger_locked = 0;
        scope_slow_roll_reset();
        scope_frame_age_ms = 0;
        scope_frame_interval_x10ms = 0;
    }
    scope_measure_hist_ready = 0;
    scope_measure_hist_pos = 0;
#if SCOPE_UI_SAFE_STUB
    if (!keep_frame) {
        scope_trace_cache[0].valid = 0;
        scope_trace_cache[1].valid = 0;
        scope_after_valid[0] = 0;
        scope_after_valid[1] = 0;
    }
    return;
#else
    if (!keep_frame) {
        scope_trace_invalidate();
    }
    scope_sanitize_state();
    scope_hw_slow_stop();
#if LEGACY_RING_TRIGGER
    if (!keep_frame) {
        scope_record_target = scope_ring_target();
        scope_record_channel = scope_desired_channel();
        if (scope_record_channel && ui.scope_trigger_source != scope_record_channel) {
            ui.scope_trigger_source = scope_record_channel;
            scope_trigger_target_valid = 0;
        }
    }
    scope_ring_select(!scope_ring_use_edge() || scope_slow_roll_active());
#endif
    scope_hw_configure_channels(scope_record_plan(),
                                scope_vdiv_ch[0],
                                scope_vdiv_ch[1],
                                scope_coupling_dc[0],
                                scope_coupling_dc[1],
                                scope_bias_dac_for_channel(0),
                                scope_bias_dac_for_channel(1), scope_slow_roll_active());
    if (ui.running && scope_slow_roll_active()) {
        scope_hw_slow_start(ui.scope_timebase);
    }
#endif
}

static void scope_apply_settings(void) {
    scope_apply_settings_keep_frame(0);
}

static int32_t scope_mv_to_pixels(int32_t mv, int32_t vdiv, int16_t grid_height) {
    return scope_signed_round_div(mv * grid_height, vdiv * (int32_t)SCOPE_Y_DIVS);
}

static int16_t scope_roll_y(uint8_t ch, uint16_t i, int center, int16_t height) {
    if (roll_gap(i)) return INT16_MIN;
    int32_t y = center - scope_mv_to_pixels(roll_mv(ch, i), scope_vdiv_mv_for_channel(ch), height);
    return y > INT16_MAX ? INT16_MAX : y <= INT16_MIN ? INT16_MIN + 1 : (int16_t)y;
}

static int16_t scope_scaled_sample_y(uint8_t ch, uint8_t raw, int16_t center, int16_t grid_height, int16_t min_y, int16_t max_y) {
    int32_t y = center - scope_mv_to_pixels(scope_raw_delta_mv(ch, raw),
                                             (int32_t)scope_vdiv_mv_for_channel(ch), grid_height);
    if (y < min_y) {
        return min_y;
    }
    if (y > max_y) {
        return max_y;
    }
    return (int16_t)y;
}

typedef struct {
    uint16_t start;
    uint16_t count;
    uint8_t zoom;
    uint16_t phase;
} scope_plot_window_t;

static scope_plot_window_t scope_plot_window(void) {
    scope_plot_window_t w = {0};
    w.count = scope_visible_sample_count();
    w.zoom = scope_yt_zoom();
    if (ui.scope_display == SCOPE_DISPLAY_ROLL) {
        int32_t h_offset = scope_trigger_locked ? 0 : scope_h_pos_sample_offset();
        w.start = (uint16_t)((scope_roll_offset + h_offset) & (SCOPE_SAMPLE_COUNT - 1u));
    } else if (w.zoom && scope_trigger_locked && scope_crossing_q12 >= 0) {
        // Both traces share the same fractional origin. Keep MOVE's full
        // precision even when several X steps fit between ADC samples.
        int offset = ((scope_h_pos + SCOPE_H_POS_LIMIT) * w.count * SCOPE_PHASE_ONE +
                      SCOPE_H_POS_LIMIT) / (2 * SCOPE_H_POS_LIMIT);
        int origin = scope_crossing_q12 - offset;
        int guard = scope_yt_capture_guard();
        int end = (scope_record_count() - guard - 1 - w.count) * SCOPE_PHASE_ONE;
        if (origin < guard * SCOPE_PHASE_ONE) origin = guard * SCOPE_PHASE_ONE;
        if (origin > end) origin = end;
        w.start = (uint16_t)(origin / SCOPE_PHASE_ONE);
        w.phase = (uint16_t)(origin % SCOPE_PHASE_ONE);
    } else {
        w.start = scope_capture_window_start();
    }
    return w;
}

static uint8_t scope_plot_raw(scope_plot_window_t w, uint16_t x, uint8_t ch, uint16_t width,
                              uint8_t interpolate) {
    if (!width) return 128u;
    if (x > width) x = width;
    // In fast Y-T modes count is the number of sample *intervals* across 12 divisions.
    uint16_t intervals = w.zoom ? w.count : (uint16_t)(w.count - 1u);
    uint32_t pos = (uint32_t)x * intervals;
    if (w.phase) pos += (w.phase * width + SCOPE_PHASE_ONE / 2) / SCOPE_PHASE_ONE;
    uint16_t off = (uint16_t)(pos / width);
    uint16_t idx = (uint16_t)(w.start + off);
    const uint16_t last_zoom_sample = (HW_TARGET_HW40 ? SCOPE_CAPTURE_VALID_END : scope_record_count()) - 1u;
    if (w.zoom && idx > last_zoom_sample) idx = last_zoom_sample;
    idx &= scope_record_count() - 1u;
    uint8_t a = scope_samples[scope_raw_index(idx, ch)];
    if (!w.zoom || !interpolate || idx == last_zoom_sample) return a;
    uint8_t b = scope_samples[scope_raw_index(idx + 1u, ch)];
    uint32_t fraction = pos - (uint32_t)off * width;
    return (uint8_t)((a * (width - fraction) + b * fraction + width / 2u) / width);
}

static int16_t scope_sample_y(scope_plot_window_t w, uint16_t x,
                              uint8_t ch2,
                              int16_t center,
                              int16_t grid_height,
                              uint16_t width,
                              int16_t min_y,
                              int16_t max_y) {
    if (!scope_frame_valid || !width) {
        int16_t y = scope_sim_y(x, ch2, center, (int16_t)(grid_height / 3));
        if (y < min_y) {
            return min_y;
        }
        if (y > max_y) {
            return max_y;
        }
        return y;
    }

    return scope_scaled_sample_y(ch2 ? 1u : 0u,
                                 scope_plot_raw(w, x, ch2, width, 1),
                                 center,
                                 grid_height,
                                 min_y,
                                 max_y);
}

static uint8_t scope_sample_raw_at(uint16_t idx, uint8_t ch2) {
    idx &= (scope_record_count() - 1u);
    if (scope_frame_valid) {
        return scope_samples[scope_raw_index(idx, ch2 ? 1u : 0u)];
    }

    uint16_t phase = (uint16_t)(((idx >> 3) + ui.scope_phase + (ch2 ? 64u : 0u)) & 0xFFu);
    int16_t sample = scope_sine_interp(phase);
    if (ch2) {
        sample = (int16_t)(sample * 3 / 4);
    }
    return (uint8_t)(128 + sample);
}

static uint16_t scope_dim_color(uint16_t color) {
    if (color == C_CH1) {
        return RGB565(88, 65, 26);
    }
    return RGB565(18, 72, 82);
}

static uint32_t scope_timebase_unit_ns_value(void) {
    return scope_timebase_unit_ns[scope_safe_timebase()];
}

static uint32_t scope_sample_period_ns(void) {
    uint32_t unit_ns = scope_timebase_unit_ns_value();

    if (scope_safe_timebase() >= SCOPE_SLOW_ROLL_TIMEBASE_START) {
        return (unit_ns * 2u + 2u) / 5u;
    }
    return scope_hw_sample_period_ns(scope_record_plan());
}

static float scope_sample_interval_ns(void) {
#if LEGACY_RING_TRIGGER
    if (scope_safe_timebase() < SCOPE_SLOW_ROLL_TIMEBASE_START) {
        return (float)(FPGA_ADC_TICK_NS * SCOPE_HW_SPAN_MAX) / scope_effective_span(scope_record_plan());
    }
#endif
    return (float)scope_sample_period_ns();
}

static uint32_t scope_vdiv_mv_for_channel(uint8_t idx) {
    uint8_t vdiv;
    uint32_t mv;

    if (idx >= 2u) {
        idx = 0;
    }
    vdiv = scope_vdiv_ch[idx] < SCOPE_VDIV_COUNT ? scope_vdiv_ch[idx] : 0u;
    mv = scope_vdiv_base_mv[vdiv];
    return scope_probe_x10[idx] ? mv * 10u : mv;
}

static uint16_t scope_range_code_for_channel(uint8_t idx) {
    uint8_t vdiv;

    if (idx >= 2u) {
        idx = 0;
    }
    vdiv = scope_vdiv_ch[idx] < SCOPE_VDIV_COUNT ? scope_vdiv_ch[idx] : 0u;
    return scope_vdiv_range_code[vdiv] ? scope_vdiv_range_code[vdiv] : 1u;
}

static uint32_t scope_vdiv_mv(void) {
    return scope_vdiv_mv_for_channel(ui.active_ch == 2u ? 1u : 0u);
}

static void scope_format_delta_time(char out[14]) {
    uint8_t x0 = scope_cursor_x[0];
    uint8_t x1 = scope_cursor_x[1];
    uint8_t dx = x0 > x1 ? (uint8_t)(x0 - x1) : (uint8_t)(x1 - x0);
    uint32_t unit_ns = scope_timebase_unit_ns[scope_view_timebase()];
    char number[11];
    uint8_t n;

    out[0] = 'D';
    out[1] = 'T';
    out[2] = ' ';
    if (unit_ns < 100u) {
        uint32_t ns = (uint32_t)dx * SCOPE_X_DIVS * 10u * unit_ns / 255u;
        if (ns < 1000u) {
            scope_format_u32(number, ns);
            ui_text_copy(&out[3], number, 7);
            n = (uint8_t)(3u + scope_text_len(number));
            out[n++] = 'N';
            out[n++] = 'S';
            out[n] = 0;
            return;
        }
        uint32_t us_x10 = (ns + 50u) / 100u;
        scope_format_u32(number, us_x10 / 10u);
        ui_text_copy(&out[3], number, 7);
        n = (uint8_t)(3u + scope_text_len(number));
        out[n++] = '.';
        out[n++] = (char)('0' + us_x10 % 10u);
        out[n++] = 'U';
        out[n++] = 'S';
        out[n] = 0;
    } else if (unit_ns < 100000u) {
        uint32_t us_x10 = ((uint32_t)dx * SCOPE_X_DIVS * unit_ns + 1275u) / 2550u;
        scope_format_u32(number, us_x10 / 10u);
        ui_text_copy(&out[3], number, 7);
        n = (uint8_t)(3u + scope_text_len(number));
        out[n++] = '.';
        out[n++] = (char)('0' + us_x10 % 10u);
        out[n++] = 'U';
        out[n++] = 'S';
        out[n] = 0;
    } else if (unit_ns < 10000000u) {
        uint32_t ms_x10 = ((uint32_t)dx * SCOPE_X_DIVS * (unit_ns / 1000u) + 1275u) / 2550u;
        scope_format_u32(number, ms_x10 / 10u);
        ui_text_copy(&out[3], number, 7);
        n = (uint8_t)(3u + scope_text_len(number));
        out[n++] = '.';
        out[n++] = (char)('0' + ms_x10 % 10u);
        out[n++] = 'M';
        out[n++] = 'S';
        out[n] = 0;
    } else {
        uint32_t s_x10 = ((uint32_t)dx * SCOPE_X_DIVS * (unit_ns / 10000000u) + 127u) / 255u;
        scope_format_u32(number, s_x10 / 10u);
        ui_text_copy(&out[3], number, 7);
        n = (uint8_t)(3u + scope_text_len(number));
        out[n++] = '.';
        out[n++] = (char)('0' + s_x10 % 10u);
        out[n++] = 'S';
        out[n] = 0;
    }
}

static void scope_format_delta_level(char out[14]) {
    uint8_t y0 = scope_cursor_y[0];
    uint8_t y1 = scope_cursor_y[1];
    uint8_t dy = y0 > y1 ? (uint8_t)(y0 - y1) : (uint8_t)(y1 - y0);
    uint32_t mv = (uint32_t)dy * scope_vdiv_mv() * SCOPE_Y_DIVS / 255u;
    char number[11];
    uint8_t n;

    out[0] = 'D';
    out[1] = 'V';
    out[2] = ' ';
    if (mv < 1000u) {
        scope_format_u32(number, mv);
        ui_text_copy(&out[3], number, 7);
        n = (uint8_t)(3u + scope_text_len(number));
        out[n++] = 'M';
        out[n++] = 'V';
        out[n] = 0;
    } else {
        uint32_t v_x10 = (mv + 50u) / 100u;
        scope_format_u32(number, v_x10 / 10u);
        ui_text_copy(&out[3], number, 7);
        n = (uint8_t)(3u + scope_text_len(number));
        out[n++] = '.';
        out[n++] = (char)('0' + v_x10 % 10u);
        out[n++] = 'V';
        out[n] = 0;
    }
}

static void scope_format_mv(char out[10], uint32_t mv, const char *suffix) {
    char number[11];
    uint8_t n;

    if (mv < 1000u) {
        scope_format_u32(number, mv);
        ui_text_copy(out, number, 6);
        n = scope_text_len(number);
        out[n++] = 'M';
        out[n++] = 'V';
    } else {
        uint32_t v_x10 = (mv + 50u) / 100u;
        scope_format_u32(number, v_x10 / 10u);
        ui_text_copy(out, number, 6);
        n = scope_text_len(number);
        out[n++] = '.';
        out[n++] = (char)('0' + v_x10 % 10u);
        out[n++] = 'V';
    }
    while (*suffix && n < 9u) {
        out[n++] = *suffix++;
    }
    out[n] = 0;
}

static void scope_format_signed_mv(char out[11], int32_t mv) {
    char mag[10];
    uint32_t abs_mv;
    uint8_t pos = 0;

    if (mv < 0) {
        out[pos++] = '-';
        abs_mv = (uint32_t)(-mv);
    } else {
        out[pos++] = '+';
        abs_mv = (uint32_t)mv;
    }
    scope_format_mv(mag, abs_mv, "");
    for (uint8_t i = 0; mag[i] && pos < 10u; ++i) {
        out[pos++] = mag[i];
    }
    out[pos] = 0;
}

static void scope_format_measure_voltage(char out[12], int32_t mv) {
    char number[11];
    uint32_t abs_mv;
    uint32_t frac;
    uint8_t pos = 0;
    uint8_t max_int_chars;

    if (mv < 0) {
        out[pos++] = '-';
        abs_mv = (uint32_t)(-mv);
        max_int_chars = 4;
    } else {
        abs_mv = (uint32_t)mv;
        max_int_chars = 5;
    }
    scope_format_u32(number, abs_mv / 1000u);
    for (uint8_t i = 0; number[i] && i < max_int_chars; ++i) {
        out[pos++] = number[i];
    }
    frac = abs_mv % 1000u;
    out[pos++] = '.';
    out[pos++] = (char)('0' + (frac / 100u) % 10u);
    out[pos++] = (char)('0' + (frac / 10u) % 10u);
    out[pos++] = (char)('0' + frac % 10u);
    out[pos++] = 'V';
    out[pos] = 0;
}

#if SCOPE_UI_SAFE_STUB
static void scope_format_freq(char out[10]) {
    uint32_t hz = 1000000000u / ((uint32_t)scope_record_count() * scope_sample_period_ns());
    char number[11];
    uint8_t n;

    if (hz < 1000u) {
        scope_format_u32(number, hz);
        ui_text_copy(out, number, 6);
        n = scope_text_len(number);
        out[n++] = 'H';
        out[n++] = 'Z';
        out[n] = 0;
    } else {
        uint32_t khz_x10 = (hz + 50u) / 100u;
        scope_format_u32(number, khz_x10 / 10u);
        ui_text_copy(out, number, 6);
        n = scope_text_len(number);
        out[n++] = '.';
        out[n++] = (char)('0' + khz_x10 % 10u);
        out[n++] = 'K';
        out[n++] = 'H';
        out[n++] = 'Z';
        out[n] = 0;
    }
}
#endif

static void draw_scope_cursor_readout(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh, uint16_t bg) {
    (void)gx;
    (void)gy;
    (void)gw;
    (void)gh;
    (void)bg;
}

// Drawn as a rounded dialog further down, next to the other dialogs.
static void draw_scope_calibration_overlay(void);

static int32_t scope_raw_delta_mv(uint8_t idx, uint8_t raw) {
    return scope_counts_mv(idx, (int32_t)raw - 128, 1);
}

static uint32_t scope_raw_span_mv(uint8_t idx, uint8_t raw_span) {
    return (uint32_t)scope_counts_mv(idx, raw_span, 1);
}

static float scope_estimate_freq_hz_window(uint8_t idx, uint16_t start, uint16_t end, uint8_t min_raw, uint8_t max_raw) {
    if (end > scope_record_count()) end = scope_record_count();
    if (start >= end) return 0;
    scope_levels_t levels = {.min = (int)min_raw - 128, .max = (int)max_raw - 128, .count = end - start};
    return scope_period_hz(scope_edges(scope_signal(idx, start, end - start, 0), &levels, 0).period);
}

static int32_t scope_filtered_mean_mv(uint8_t idx) {
    if (!scope_measure_hist_ready || !scope_live_filter()) return scope_mean_mv[idx];
    return scope_round_mv(scope_smooth_mean[idx] * scope_current_scale(idx));
}

static uint32_t scope_rms_raw_mv(uint8_t idx, float rms_raw) {
    return (uint32_t)scope_round_mv(scope_current_scale(idx) * rms_raw);
}

static void scope_sort_freq(float values[SCOPE_MEASURE_WINDOW]) {
    for (uint8_t i = 0; i < SCOPE_MEASURE_WINDOW - 1u; ++i) {
        uint8_t swapped = 0;
        for (uint8_t j = (uint8_t)(SCOPE_MEASURE_WINDOW - 1u); j > i; --j) {
            if (values[j - 1u] > values[j]) {
                float tmp = values[j - 1u];
                values[j - 1u] = values[j];
                values[j] = tmp;
                swapped = 1;
            }
        }
        if (!swapped) {
            break;
        }
    }
}

static float scope_filtered_freq_hz(uint8_t idx) {
    float values[SCOPE_MEASURE_WINDOW], sum = 0;

    if (idx >= 2u) {
        idx = 0;
    }
    if (!scope_ch_enabled[idx]) return 0;
    if (!scope_measure_hist_ready) {
        if (scope_slow_roll_active()) return 0;
        uint16_t guard = scope_yt_capture_guard();
        return scope_estimate_freq_hz_window(idx, guard, scope_record_count() - guard, scope_min_raw[idx], scope_max_raw[idx]);
    }
    // Timing may already be cached for another readout (e.g. pulse width)
    // without an entry in the live frequency history.
    float latest = scope_measure_window_frequency(idx);
    scope_measure_freq_hist[idx][scope_measure_current_slot()] = latest;
    if (latest == 0 || !scope_live_filter()) return latest;
    for (uint8_t i = 0; i < SCOPE_MEASURE_WINDOW; ++i) {
        float f = scope_measure_freq_hist[idx][i];
        values[i] = __builtin_fabsf(f - latest) <= latest * 0.15f ? f : latest;
    }
    scope_sort_freq(values);
    for (uint8_t i = SCOPE_FREQ_AVG_START; i < (uint8_t)(SCOPE_FREQ_AVG_START + SCOPE_FREQ_AVG_COUNT); ++i) {
        sum += values[i];
    }
    return sum / SCOPE_FREQ_AVG_COUNT;
}

// Window edges are in acquisition samples, not interpolated LCD pixels.
// In a partially filled ROLL record, empty columns have no sample.
static scope_signal_t scope_gated_signal(uint8_t ch) {
    uint8_t roll = scope_slow_roll_active();
    scope_plot_window_t w = roll ? (scope_plot_window_t){.count = SCOPE_SLOW_ROLL_MAX_POINTS} : scope_plot_window();
    int intervals = w.count - 1 + w.zoom;
    int a = w.phase != 0, b = intervals;
    if (scope_measure_gate == MEAS_CURSORS) {
        unsigned x = scope_cursor_x[0], y = scope_cursor_x[1];
        if (x > y) { unsigned tmp = x; x = y; y = tmp; }
        // Include only physical samples inside the two cursor positions.
        const unsigned unit = 255u * SCOPE_PHASE_ONE;
        a = (x * intervals * SCOPE_PHASE_ONE + 255u * w.phase + unit - 1u) / unit;
        b = (y * intervals * SCOPE_PHASE_ONE + 255u * w.phase) / unit;
        if (x == y) b = -1;
    }
    if (roll) {
        a -= scope_roll_display_offset;
        b -= scope_roll_display_offset;
        if (a < 0) a = 0;
        if (b >= roll_front.count) b = (int)roll_front.count - 1;
    } else if (ui.scope_display == SCOPE_DISPLAY_YT) {
        int limit = HW_TARGET_HW40 ? SCOPE_CAPTURE_VALID_END : scope_record_count();
        if (w.start + b >= limit) b = limit - w.start - 1;
        if (scope_frame_peak && b >= a) {
            // A cursor cannot split a min/max pair.
            a &= ~1;
            b |= 1;
        }
    }
    return scope_signal(ch, w.start + a, b >= a ? b - a + 1 : 0, roll);
}

typedef struct {
    uint16_t start, count;
    uint8_t roll, timing, transitions;
    scope_levels_t levels;
    scope_edges_t edges;
} scope_gate_cache_t;

static const scope_gate_cache_t *scope_gate_results(uint8_t ch, uint8_t timing) {
    static scope_gate_cache_t cache[2];
    scope_gate_cache_t *m = &cache[ch];
    scope_signal_t s = scope_gated_signal(ch);
    if (!(scope_gate_known & (1u << ch)) || m->start != s.start ||
        m->count != s.count || m->roll != (s.roll != 0)) {
        scope_gate_known |= 1u << ch;
        m->start = s.start;
        m->count = s.count;
        m->roll = s.roll != 0;
        m->timing = m->transitions = 0;
        if (s.roll) {
            m->levels = scope_roll_levels(ch, s.start, s.count);
        } else {
            scope_raw_stats_t stats = {.min = 255};
            for (unsigned i = 0; i < s.count; ++i)
                scope_accumulate_raw(&stats, scope_signal_raw(s, i));
            m->levels = scope_raw_levels(&stats, s.count);
        }
    }
    if (timing && (!m->timing || (!m->transitions && scope_need_transitions(ch)))) {
        m->transitions = scope_need_transitions(ch);
        m->edges = scope_edges(s, &m->levels, m->transitions);
        m->timing = 1;
    }
    return m;
}

static float scope_readout_frequency(uint8_t ch) {
    if (scope_frame_peak) return 0;
    if (scope_measure_gate == MEAS_RECORD) return scope_filtered_freq_hz(ch);
    return scope_period_hz(scope_gate_results(ch, 1)->edges.period);
}

void ui_scope_frequency_text(char out[12], uint8_t idx) {
    float hz = ui.mode == UI_MODE_SCOPE && scope_frame_valid && idx < 2 && scope_ch_enabled[idx]
                 ? scope_readout_frequency(idx) : 0;
    if (hz <= 0) {
        ui_text_copy(out, "--", 11);
    } else if (hz < 0.1f) {
        scope_format_u32(out, (uint32_t)(hz * 1000.0f + 0.5f));
        ui_text_copy(out + scope_text_len(out), "mHz", 4);
    } else {
        scope_format_frequency_reading(out, hz);
    }
}

static void scope_format_interval(char out[12], float samples, uint8_t percent) {
    if (!(samples > 0)) { ui_text_copy(out, "--", 11); return; }
    static const char *const units[] = {"ns", "us", "ms", "s"};
    unsigned u = 0;
    float n = percent ? samples : samples * scope_sample_interval_ns();
    while (!percent && n >= 999.95f && u < 3u) { n *= 0.001f; ++u; }
    uint32_t scale = percent || n >= 100 ? 10u : n >= 10 ? 100u : 1000u;
    uint32_t v = (uint32_t)(n * scale + 0.5f);
    scope_format_u32(out, v / scale);
    unsigned pos = scope_text_len(out);
    out[pos++] = '.';
    while (scale > 1) {
        scale /= 10;
        out[pos++] = '0' + (v / scale) % 10;
    }
    ui_text_copy(out + pos, percent ? "%" : units[u], 12u - pos);
}

static uint32_t scope_readout_vpp(uint8_t ch) {
    if (scope_measure_gate == MEAS_RECORD && !scope_slow_roll_active())
        return scope_raw_span_mv(ch, scope_max_raw[ch] - scope_min_raw[ch]);
    const scope_levels_t *m = scope_measure_gate == MEAS_RECORD ? &scope_levels[ch] : &scope_gate_results(ch, 0)->levels;
    return scope_round_mv((m->max - m->min) * scope_current_scale(ch));
}

static void scope_measure_value_for(char out[12], uint8_t idx, uint8_t measure) {
    if (idx >= 2u) idx = 0;
    if (measure >= SCOPE_MEASURE_COUNT) measure = SCOPE_MEASURE_VPP;
    if (scope_frame_peak && measure != SCOPE_MEASURE_VPP &&
        measure != SCOPE_MEASURE_VMIN && measure != SCOPE_MEASURE_VMAX) {
        ui_text_copy(out, "--", 11);
        return;
    }
    if (measure == SCOPE_MEASURE_FREQ) { ui_scope_frequency_text(out, idx); return; }
    uint8_t timing = measure > SCOPE_MEASURE_FREQ && measure != SCOPE_MEASURE_AC_RMS;
    uint8_t record = scope_measure_gate == MEAS_RECORD;
    const scope_gate_cache_t *gate = record ? 0 : scope_gate_results(idx, timing);
    scope_levels_t s = gate ? gate->levels : scope_levels[idx];
    if (!s.count) { ui_text_copy(out, "--", 11); return; }
    if ((s.low_clip && (measure != SCOPE_MEASURE_VMAX || s.min == s.max)) ||
        (s.high_clip && (measure != SCOPE_MEASURE_VMIN || s.min == s.max))) {
        ui_text_copy(out, "CLIP", 11);
        return;
    }
    if (timing) {
        if (record) scope_measure_window_frequency(idx);
        const scope_edges_t *e = gate ? &gate->edges : &scope_record_edges[idx];
        float samples = measure == SCOPE_MEASURE_HIGH ? e->high :
                        measure == SCOPE_MEASURE_LOW ? e->low :
                        measure == SCOPE_MEASURE_RISE ? e->rise :
                        measure == SCOPE_MEASURE_FALL ? e->fall :
                        measure == SCOPE_MEASURE_DUTY ? e->duty : e->period;
        scope_format_interval(out, samples, measure == SCOPE_MEASURE_DUTY);
        return;
    }
    int32_t mv;
    if (measure == SCOPE_MEASURE_VPP) mv = scope_readout_vpp(idx);
    else if (measure == SCOPE_MEASURE_VMAX || measure == SCOPE_MEASURE_VMIN)
        mv = scope_round_mv((measure == SCOPE_MEASURE_VMAX ? s.max : s.min) * scope_current_scale(idx));
    else if (measure == SCOPE_MEASURE_VAVG)
        mv = record ? scope_filtered_mean_mv(idx) : scope_round_mv(s.mean * scope_current_scale(idx));
    else {
        float power = s.mean_square;
        if (measure == SCOPE_MEASURE_AC_RMS) power -= s.mean * s.mean;
        else if (record && scope_live_filter() && scope_measure_hist_ready) power = scope_smooth_square[idx];
        mv = scope_rms_raw_mv(idx, scope_sqrt(power));
    }
    scope_format_measure_voltage(out, mv);
}

// ---------------------------------------------------------------------------
// Oscilloscope chrome in the modern style. The traces themselves are drawn
// by the existing fast code; only what surrounds them changes here.
// ---------------------------------------------------------------------------

// "20mV" -> "20 mV", "1us" -> "1 µs", "0.090V" -> "0.090 V".
static void scope_pretty_value(const char *in, char *out, uint8_t size) {
    uint8_t o = 0;
    uint8_t spaced = 0;
    for (; *in && o + 3u < size; ++in) {
        char c = *in;
        uint8_t alpha = (uint8_t)((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z'));
        uint8_t after_number = (uint8_t)(o && ((out[o - 1u] >= '0' && out[o - 1u] <= '9') || out[o - 1u] == '.'));
        if (alpha && !spaced && after_number) {
            out[o++] = ' ';
            spaced = 1;
            if (c == 'u' && in[1] >= 'A') {
                out[o++] = (char)0xC2;
                out[o++] = (char)0xB5;
                continue;
            }
        }
        out[o++] = c;
    }
    out[o] = 0;
    // Scope units arrive upper case ("MV", "KHZ"); on a scope M is milli
    // for volts and seconds, and k/M for hertz.
    {
        static const char *const from[] = {"MV", "UV", "KHZ", "MHZ", "HZ", "MS", "US", "NS", "DB"};
        static const char *const to[] = {"mV", "\xC2\xB5V", "kHz", "MHz", "Hz", "ms", "\xC2\xB5s", "ns", "dB"};
        char *unit = out;
        while (*unit && *unit != ' ') {
            ++unit;
        }
        if (*unit == ' ') {
            ++unit;
            for (uint8_t i = 0; i < 9u; ++i) {
                if (ui_text_equal(unit, from[i])) {
                    ui_text_copy(unit, to[i], (uint8_t)(size - (uint8_t)(unit - out)));
                    break;
                }
            }
        }
    }
}

static uint16_t scope_tint(uint16_t color, uint16_t under) {
    return gfx_blend(color, under, 4);
}

// A pill with an optional small label in front of a value, sized to fit.
static uint16_t scope_pill_width(const char *label, const char *value) {
    uint16_t w = (uint16_t)(gfx_text_width(&font_medium, value) + 14u);
    if (label) {
        w = (uint16_t)(w + gfx_text_width(&font_small, label) + 5u);
    }
    return w;
}

static void scope_draw_pill(int16_t x, uint16_t y, uint16_t w, const char *label, const char *value,
                            uint16_t fill, uint16_t label_fg, uint16_t value_fg, uint16_t under) {
    int16_t tx = (int16_t)(x + 7);
    gfx_round_rect((uint16_t)x, y, w, SCOPE_PILL_H, 8, fill, under);
    if (label) {
        tx = gfx_text(tx, (int16_t)(y + 3u), &font_small, label, label_fg, fill);
        tx = (int16_t)(tx + 5);
    }
    gfx_text(tx, (int16_t)(y + 1u), &font_medium, value, value_fg, fill);
}

static void scope_channel_range_text(uint8_t idx, char out[16]) {
    char raw[12];
    const char *value;
    const char *unit;
    scope_vdiv_display(idx, &value, &unit);
    ui_text_copy(raw, value, sizeof(raw));
    ui_text_append(raw, unit, sizeof(raw));
    scope_pretty_value(raw, out, 16);
}

static const char *scope_run_label(void) {
    if (ui.running && ui.scope_trigger_mode == SCOPE_TRIGGER_FREE) return "FREE";
    return ui.running ? (scope_slow_roll_active() ? "ROLL" : "RUN") : "HOLD";
}

// While a key row covers the scale bar, the status bar carries its values.
static void draw_scope_status_scale(void) {
    enum { TITLE_GAP_PX = 10, ICONS_GAP_PX = 4 };
    char text[3][16];
    ui_status_item_t items[4];
    uint8_t n = 0;

    for (uint8_t ch = 0; ch < 2u; ++ch) {
        if (scope_ch_enabled[ch]) {
            scope_channel_range_text(ch, text[ch]);
            items[n++] = (ui_status_item_t){text[ch], ch ? C_CH2 : C_CH1};
        }
    }
    scope_pretty_value(scope_timebase_label(), text[2], sizeof(text[2]));
    items[n++] = (ui_status_item_t){text[2], D_TEXT};
    items[n++] = (ui_status_item_t){scope_run_label(), ui.running ? D_GREEN : D_AMBER};
    ui_status_strip_draw((int16_t)(status_free_left + TITLE_GAP_PX), (int16_t)(status_free_right - ICONS_GAP_PX),
                         items, n);
}

// Bottom bar: [CH1 20 mV]   [50 ns] [RUN]   [CH2 20 mV]
static void draw_scope_scale_status(uint16_t y, uint16_t bg) {
    char range[16];
    char tb[16];
    const char *run = scope_run_label();
    uint16_t run_color = ui.running ? D_GREEN : D_AMBER;
    uint8_t direct_ch = scope_direct_vdiv_channel();
    uint16_t tb_w;
    uint16_t run_w;
    int16_t x;

    lcd_rect(0, y, LCD_WIDTH, 19, bg);
    scope_pretty_value(scope_timebase_label(), tb, sizeof(tb));

    for (uint8_t ch = 0; ch < SETTINGS_SCOPE_CHANNEL_COUNT; ++ch) {
        const char *label = ch ? "CH2" : "CH1";
        const char *value = "off";
        uint16_t color = ch ? C_CH2 : C_CH1;
        uint8_t enabled = scope_ch_enabled[ch];
        uint8_t selected = ch == direct_ch;
        if (enabled) {
            scope_channel_range_text(ch, range);
            value = range;
        }
        uint16_t width = scope_pill_width(label, value);
        x = ch ? (int16_t)(312 - width) : 8;
        scope_draw_pill(x, (uint16_t)(y + 1u), width, label, value,
                        selected ? color : enabled ? scope_tint(color, bg) : D_CARD,
                        selected ? D_BG : enabled ? color : D_MUTED,
                        selected ? D_BG : enabled ? D_TEXT : D_MUTED, bg);
    }

    tb_w = scope_pill_width(0, tb);
    run_w = scope_pill_width(0, run);
    x = (int16_t)((LCD_WIDTH - (tb_w + 6u + run_w)) / 2u);
    scope_draw_pill(x, (uint16_t)(y + 1u), tb_w, 0, tb, D_CARD, D_TEXT, D_TEXT, bg);
    scope_draw_pill((int16_t)(x + (int16_t)tb_w + 6), (uint16_t)(y + 1u), run_w, 0, run,
                    scope_tint(run_color, bg), run_color, run_color, bg);
}

// Dotted graticule: dots every 4 px on division lines, a finer dotted
// centre cross with 1/5-division ticks. Collect pass marks the area once.
static void scope_draw_graticule(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh) {
    uint16_t cx = (uint16_t)(gx + ((uint32_t)gw * (SCOPE_X_DIVS / 2u)) / SCOPE_X_DIVS);
    uint16_t cy = (uint16_t)(gy + ((uint32_t)gh * (SCOPE_Y_DIVS / 2u)) / SCOPE_Y_DIVS);

    gfx_round_rect(gx, gy, gw, gh, 10, D_PLOT, D_BG);
    if (lcd_collecting()) {
        return;
    }
    for (uint8_t div = 1; div < SCOPE_X_DIVS; ++div) {
        uint16_t x = (uint16_t)(gx + ((uint32_t)gw * div) / SCOPE_X_DIVS);
        for (uint16_t y = (uint16_t)(gy + 4u); y < (uint16_t)(gy + gh - 3u); y = (uint16_t)(y + 4u)) {
            lcd_pixel((int16_t)x, (int16_t)y, D_PLOT_DOT);
        }
    }
    for (uint8_t div = 1; div < SCOPE_Y_DIVS; ++div) {
        uint16_t y = (uint16_t)(gy + ((uint32_t)gh * div) / SCOPE_Y_DIVS);
        for (uint16_t x = (uint16_t)(gx + 4u); x < (uint16_t)(gx + gw - 3u); x = (uint16_t)(x + 4u)) {
            lcd_pixel((int16_t)x, (int16_t)y, D_PLOT_DOT);
        }
    }
    for (uint16_t y = (uint16_t)(gy + 3u); y < (uint16_t)(gy + gh - 2u); y = (uint16_t)(y + 2u)) {
        lcd_pixel((int16_t)cx, (int16_t)y, D_PLOT_AXIS);
    }
    for (uint16_t x = (uint16_t)(gx + 3u); x < (uint16_t)(gx + gw - 2u); x = (uint16_t)(x + 2u)) {
        lcd_pixel((int16_t)x, (int16_t)cy, D_PLOT_AXIS);
    }
    for (uint8_t t = 1; t < SCOPE_X_DIVS * 5u; ++t) {
        uint16_t x = (uint16_t)(gx + ((uint32_t)gw * t) / (SCOPE_X_DIVS * 5u));
        lcd_rect(x, (uint16_t)(cy - 2u), 1, 5, D_PLOT_AXIS);
    }
    for (uint8_t t = 1; t < SCOPE_Y_DIVS * 5u; ++t) {
        uint16_t y = (uint16_t)(gy + ((uint32_t)gh * t) / (SCOPE_Y_DIVS * 5u));
        lcd_rect((uint16_t)(cx - 2u), y, 5, 1, D_PLOT_AXIS);
    }
}

static uint16_t scope_measure_first_y(uint16_t bottom, unsigned rows) {
    if (softkeys_visible() && bottom > SCOPE_SOFTKEY_TOP) bottom = SCOPE_SOFTKEY_TOP;
    return (uint16_t)(bottom - 3u - SCOPE_PILL_H - (rows - 1u) * SCOPE_MEASURE_ROW_H);
}

static void draw_scope_measure_readout(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh) {
    if (!scope_measure_visible || !scope_frame_valid) return;

    uint16_t right = gx + gw;
    uint16_t right_min = gx + gw / 2u + 4u;
    for (unsigned ch = 0; ch < 2; ++ch) {
        unsigned count = scope_readouts.count[ch];
        if (!count) continue;
        uint16_t color = ch ? C_CH2 : C_CH1;
        uint16_t fill = scope_tint(color, D_PLOT);
        uint16_t y = scope_measure_first_y(gy + gh, count);
        for (unsigned i = 0; i < count; ++i) {
            const scope_readout_t *row = &scope_readouts.row[ch][i];
            uint16_t x = gx;
            if (ch) x = row->width < right - right_min ? right - row->width : right_min;
            scope_draw_pill((int16_t)x, y, row->width, scope_measure_pretty_label(row->measure),
                            row->value, fill, color, D_TEXT, D_PLOT);
            y += SCOPE_MEASURE_ROW_H;
        }
    }
}

static uint16_t scope_channel_color(uint8_t ch) {
    return ch == 2u ? C_CH2 : C_CH1;
}

static void scope_elapse_readouts(uint32_t ms) {
    scope_readouts.delay_ms = ms < scope_readouts.delay_ms ? scope_readouts.delay_ms - ms : 0;
}

static void scope_refresh_readouts(void) {
    scope_readouts.changed[0] = scope_readouts.changed[1] = 0;
    scope_readouts.layout_changed = scope_readouts.pending = 0;
    if (!scope_measure_visible || !scope_frame_valid) {
        scope_readouts.delay_ms = 0;
        return;
    }
    uint16_t mask0 = scope_ch_enabled[0] ? scope_measure_mask[0] : 0;
    uint16_t mask1 = scope_ch_enabled[1] ? scope_measure_mask[1] : 0;
    uint8_t probes = scope_probe_x10[0] | (scope_probe_x10[1] << 1);
    if (ui.running && scope_readouts.delay_ms && scope_readouts.probes == probes &&
        scope_readouts.gate == scope_measure_gate && scope_readouts.mask[0] == mask0 &&
        scope_readouts.mask[1] == mask1) {
        scope_readouts.pending = scope_readouts.frame != scope_frame_id;
        return;
    }
    scope_readouts.layout_changed = scope_readouts.mask[0] != mask0 || scope_readouts.mask[1] != mask1;
    scope_readouts.mask[0] = mask0;
    scope_readouts.mask[1] = mask1;
    scope_readouts.probes = probes;
    scope_readouts.gate = scope_measure_gate;
    scope_readouts.frame = scope_frame_id;
    scope_readouts.delay_ms = SCOPE_READOUT_INTERVAL_MS;
    for (unsigned ch = 0; ch < 2; ++ch) {
        unsigned count = 0;
        uint16_t widest = 0;
        for (unsigned m = 0; m < SCOPE_MEASURE_COUNT && count < SETTINGS_SCOPE_MAX_READOUTS; ++m) {
            if (!(scope_readouts.mask[ch] & scope_measure_bit(m))) continue;
            scope_readout_t *row = &scope_readouts.row[ch][count++];
            char raw[12], pretty[sizeof(row->value)];
            scope_measure_value_for(raw, ch, m);
            scope_pretty_value(raw, pretty, sizeof(pretty));
            if (row->measure != m || !ui_text_equal(row->value, pretty)) {
                uint16_t width = scope_pill_width(scope_measure_pretty_label(m), pretty);
                if (row->width != width) scope_readouts.layout_changed = 1;
                scope_readouts.changed[ch] |= scope_measure_bit(m);
                row->measure = m;
                row->width = width;
                ui_text_copy(row->value, pretty, sizeof(row->value));
            }
            if (row->width > widest) widest = row->width;
        }
        scope_readouts.count[ch] = count;
        scope_readouts.widest[ch] = widest;
    }
}

// The box one channel's pills fill in draw_scope_measure_readout (called
// with the plot inset by 6 px); empty while they are not shown.
static scope_box_t scope_measure_box(uint8_t ch, uint16_t gx, uint16_t gw, uint16_t bottom) {
    scope_box_t box = {0, 0, 0, 0};
    unsigned count = scope_readouts.count[ch];
    if (SCOPE_UI_SAFE_STUB || !scope_measure_visible || !scope_frame_valid || !count) return box;
    uint16_t w = scope_readouts.widest[ch];
    box.y0 = (int16_t)scope_measure_first_y(bottom, count);
    box.y1 = (int16_t)(box.y0 + (count - 1u) * SCOPE_MEASURE_ROW_H + SCOPE_PILL_H);
    box.x0 = (int16_t)(ch ? gx + gw - 6u - w : gx + 6u);
    box.x1 = (int16_t)(box.x0 + w);
    return box;
}

static int16_t scope_channel_center(int16_t base, uint8_t ch2) {
    int8_t pos = scope_ch_pos[ch2 ? 1u : 0u];

    return (int16_t)(base + (int16_t)pos);
}

static void draw_scope_move_marker(uint16_t gx, int16_t y, uint16_t color, char label[2], uint16_t bg) {
    int16_t cy = y;

    if (cy < 7) {
        cy = 7;
    } else if (cy > (int16_t)(LCD_HEIGHT - 8u)) {
        cy = (int16_t)(LCD_HEIGHT - 8u);
    }

    for (int8_t dy = -5; dy <= 5; ++dy) {
        uint8_t mag = (uint8_t)(dy < 0 ? -dy : dy);
        uint8_t len = (uint8_t)(12u - mag);
        lcd_rect((uint16_t)(gx + 1u), (uint16_t)(cy + dy), len, 1, color);
    }
    lcd_rect((uint16_t)(gx + 2u), (uint16_t)(cy - 3), 5, 7, color);
    lcd_text((uint16_t)(gx + 3u), (uint16_t)(cy - 4), label, C_BG, color, 1);
    (void)bg;
}

static uint8_t scope_h_value_outside_visible(void) {
    uint8_t value_timebase = scope_h_value_timebase < SCOPE_TIMEBASE_COUNT ?
        scope_h_value_timebase :
        scope_safe_timebase();
    uint32_t value_unit = scope_timebase_unit_ns[value_timebase];
    uint32_t visible_unit = scope_timebase_unit_ns[scope_view_timebase()];
    uint8_t mag = (uint8_t)(scope_h_value_pos < 0 ? -scope_h_value_pos : scope_h_value_pos);
    uint32_t whole;
    uint32_t rem;
    uint32_t base;
    uint8_t remaining;
    uint8_t extra = 0;
    uint32_t acc = 0;

    if (!mag || !visible_unit) {
        return 0;
    }
    whole = value_unit / visible_unit;
    rem = value_unit % visible_unit;
    if (whole > (uint32_t)SCOPE_H_POS_LIMIT / mag) {
        return 1;
    }
    base = whole * mag;
    if (base > SCOPE_H_POS_LIMIT) {
        return 1;
    }
    remaining = (uint8_t)(SCOPE_H_POS_LIMIT - base);
    if (remaining >= mag || !rem) {
        return 0;
    }
    for (uint8_t i = 0; i < mag; ++i) {
        acc += rem;
        if (acc >= visible_unit) {
            acc -= visible_unit;
            ++extra;
        }
    }
    return (uint8_t)(extra > remaining || (extra == remaining && acc));
}

static void draw_scope_hpos_label(int16_t x, uint16_t gy, uint16_t bg, uint8_t outside) {
    int16_t cx = x;
    const char *label = outside ? (scope_h_value_pos < 0 ? "<<" : ">>") : scope_h_pos_label();
    uint16_t label_w = lcd_text_width(label, 1);
    uint16_t label_x;
    uint16_t label_y = gy >= 9u ? (uint16_t)(gy - 9u) : 0u;

    if (!outside && !scope_h_value_pos) {
        return;
    }
    if (cx < 1) {
        cx = 1;
    } else if (cx > (int16_t)(LCD_WIDTH - 2u)) {
        cx = (int16_t)(LCD_WIDTH - 2u);
    }
    label_x = cx > (int16_t)(label_w / 2u) ? (uint16_t)(cx - (int16_t)(label_w / 2u)) : 0u;
    if (label_x > LCD_WIDTH - label_w) {
        label_x = (uint16_t)(LCD_WIDTH - label_w);
    }
    lcd_text(label_x, label_y, label, C_TEXT, bg, 1);
}

static void draw_scope_hpos_line(int16_t x, uint16_t gy, uint16_t bg, uint8_t outside) {
    int16_t cx = x;

    if (cx < 1) {
        cx = 1;
    } else if (cx > (int16_t)(LCD_WIDTH - 2u)) {
        cx = (int16_t)(LCD_WIDTH - 2u);
    }
    // A small downward pointer at the top of the plot.
    for (uint8_t r = 0; r < 5u; ++r) {
        lcd_rect((uint16_t)(cx - 4 + r), (uint16_t)(gy + 1u + r), (uint16_t)(9u - 2u * r), 1, D_TEXT);
    }
    draw_scope_hpos_label(cx, gy, bg, outside);
}

static void draw_scope_hpos_marker(int16_t x, uint16_t gy) {
    int16_t cx = x;
    uint16_t top_y = gy >= 8u ? (uint16_t)(gy - 8u) : 0u;
    uint16_t color = C_TEXT;

    if (cx < 5) {
        cx = 5;
    } else if (cx > (int16_t)(LCD_WIDTH - 6u)) {
        cx = (int16_t)(LCD_WIDTH - 6u);
    }

    for (int8_t dx = -4; dx <= 4; ++dx) {
        uint8_t mag = (uint8_t)(dx < 0 ? -dx : dx);
        uint8_t len = (uint8_t)(9u - mag);
        lcd_rect((uint16_t)(cx + dx), top_y, 1, len, color);
    }
    lcd_rect((uint16_t)(cx - 2), (uint16_t)(top_y + 2u), 5, 4, color);
}

static void draw_scope_hpos_indicator(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh, uint16_t bg) {
    int16_t center;
    int16_t x;
    uint16_t range;
    uint8_t outside;

    if (ui.scope_display == SCOPE_DISPLAY_XY) {
        return;
    }

    range = (uint16_t)(gw / 2u - 1u);
    center = (int16_t)(gx + gw / 2u);
    x = (int16_t)(center + ((int16_t)scope_h_pos * (int16_t)range) / SCOPE_H_POS_LIMIT);
    outside = scope_h_value_outside_visible();
    if (ui.scope_move_mode && ui.scope_move_sel == SCOPE_MOVE_SEL_X) {
        draw_scope_hpos_marker(x, gy);
        if (outside) {
            draw_scope_hpos_label(x, gy, bg, 1);
        }
    } else {
        draw_scope_hpos_line(x, gy, bg, outside);
    }

    (void)center;
    (void)range;
    (void)gh;
    (void)bg;
}

static void draw_scope_channel_markers(uint16_t gx,
                                       uint16_t gy,
                                       uint16_t gh,
                                       int16_t ch1_center,
                                       int16_t ch2_center,
                                       uint16_t bg) {
    int16_t centers[2] = {ch1_center, ch2_center};

    for (uint8_t i = 0; i < 2u; ++i) {
        int16_t y = centers[i];
        uint16_t color = scope_channel_color((uint8_t)(i + 1u));
        char label[2] = {(char)('1' + i), 0};

        if (!scope_ch_enabled[i]) {
            continue;
        }
        if (y < (int16_t)(gy + 2u)) {
            y = (int16_t)(gy + 2u);
        } else if (y > (int16_t)(gy + gh - 8u)) {
            y = (int16_t)(gy + gh - 8u);
        }
        if (ui.scope_move_mode &&
            ui.active_ch == i + 1u &&
            (ui.scope_move_sel == SCOPE_MOVE_SEL_CHANNEL ||
             ui.scope_move_sel == SCOPE_MOVE_SEL_Y)) {
            draw_scope_move_marker(gx, y, color, label, bg);
            continue;
        }
        {
            // A small rounded tag on the plot's left edge, pointing at the
            // channel's zero line; the active channel's tag is outlined.
            int16_t ty = (int16_t)(y - 6);
            uint8_t active = ui.active_ch == i + 1u;
            if (ty < (int16_t)(gy + 1u)) {
                ty = (int16_t)(gy + 1u);
            }
            if (active) {
                gfx_round_rect((uint16_t)(gx + 1u), (uint16_t)ty, 15, 13, 4, D_TEXT, bg);
                gfx_round_rect((uint16_t)(gx + 2u), (uint16_t)(ty + 1), 13, 11, 3, color, D_TEXT);
            } else {
                gfx_round_rect((uint16_t)(gx + 2u), (uint16_t)(ty + 1), 13, 11, 3, color, bg);
            }
            gfx_text_center((int16_t)(gx + 2u), (int16_t)(ty + 1), 13, &font_small, label, D_BG, color);
            lcd_rect((uint16_t)(gx + 15u), (uint16_t)y, 3, 1, color);
        }
    }
}

static void draw_scope_trigger_line(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh, uint16_t bg) {
    if (ui.scope_trigger_mode == SCOPE_TRIGGER_FREE) return;
    int16_t y;
    uint8_t src = scope_trigger_source_index();
    uint16_t color = ui.scope_trigger_mode == SCOPE_TRIGGER_SINGLE ? C_WARN : scope_channel_color((uint8_t)(src + 1u));
    const char *level = scope_trigger_level_label();
    int16_t center;

    if (ui.scope_display == SCOPE_DISPLAY_XY ||
        !scope_ch_enabled[src]) {
        return;
    }
    center = scope_channel_center(scope_channel_base_center_for(src), src);
    y = scope_scaled_sample_y(src, ui.scope_trigger_level, center, (int16_t)gh,
                              (int16_t)(gy + 1u), (int16_t)(gy + gh - 2u));
    // The dashes stop short of the measurement pills, and the tag moves off them.
    scope_box_t pills[2] = {scope_measure_box(0, gx, gw, (uint16_t)(gy + gh)), scope_measure_box(1, gx, gw, (uint16_t)(gy + gh))};
    for (uint16_t x = (uint16_t)(gx + 1u); x < (uint16_t)(gx + gw - 1u); x = (uint16_t)(x + 8u)) {
        scope_box_t dash = {(int16_t)(x - SCOPE_OVERLAY_GAP_PX), y, (int16_t)(x + 5u + SCOPE_OVERLAY_GAP_PX), (int16_t)(y + 1)};
        if (!scope_box_overlaps(dash, pills[0]) && !scope_box_overlaps(dash, pills[1])) lcd_rect(x, (uint16_t)y, 5, 1, color);
    }
    {
        char pretty[16];
        const char *icon = ui.scope_trigger_edge ? ICON_EDGE_FALL_SM : ICON_EDGE_RISE_SM;
        uint16_t fill = scope_tint(color, bg);
        scope_box_t plot = {(int16_t)gx, (int16_t)gy, (int16_t)(gx + gw), (int16_t)(gy + gh)};
        scope_box_t tag;
        int16_t py = (int16_t)(y > (int16_t)(gy + 18u) ? y - 16 : y + 3);

        scope_pretty_value(level, pretty, sizeof(pretty));
        tag = (scope_box_t){(int16_t)(gx + gw - 6u - (gfx_text_width(&font_small, pretty) + 11u + 4u + 12u)), py,
                            (int16_t)(gx + gw - 6u), (int16_t)(py + 14)};
        tag = scope_trigger_tag_place(tag, pills, plot);
        gfx_round_rect((uint16_t)tag.x0, (uint16_t)tag.y0, (uint16_t)(tag.x1 - tag.x0), 14, 7, fill, bg);
        gfx_text((int16_t)(tag.x0 + 6), (int16_t)(tag.y0 + 2), &font_icons, icon, color, fill);
        gfx_text((int16_t)(tag.x0 + 21), (int16_t)(tag.y0 + 1), &font_small, pretty, color, fill);
    }
}

#if SCOPE_UI_SAFE_STUB
static int16_t scope_stub_amp(uint8_t ch2);

static void draw_scope_measurements(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh, uint16_t bg) {
    char ch1[10];
    char ch2[10];
    char freq[10];
    uint32_t ch1_mv = (uint32_t)scope_stub_amp(0) * 16u * scope_vdiv_mv_for_channel(0) / gh;
    uint32_t ch2_mv = (uint32_t)scope_stub_amp(1) * 16u * scope_vdiv_mv_for_channel(1) / gh;

    scope_format_mv(ch1, ch1_mv, "PP");
    scope_format_mv(ch2, ch2_mv, "PP");
    scope_format_freq(freq);
    if (scope_ch_enabled[0]) {
        lcd_text((uint16_t)(gx + 5u), (uint16_t)(gy + 15u), ch1, C_CH1, bg, 1);
    }
    if (scope_ch_enabled[1]) {
        lcd_text((uint16_t)(gx + 76u), (uint16_t)(gy + 15u), ch2, C_CH2, bg, 1);
    }
    lcd_text((uint16_t)(gx + gw - 58u), (uint16_t)(gy + 15u), freq, C_TEXT, bg, 1);
}
#endif

#if SCOPE_UI_SAFE_STUB
static void draw_scope_stub_grid(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh, uint16_t bg) {
    lcd_rect(gx, gy, gw, gh, bg);
    lcd_frame(gx, gy, gw, gh, C_GRID);
    for (uint8_t div = 1; div < SCOPE_X_DIVS; ++div) {
        uint16_t x = (uint16_t)(gx + ((uint32_t)gw * div) / SCOPE_X_DIVS);
        lcd_rect(x, (uint16_t)(gy + 1u), 1, (uint16_t)(gh - 2u), C_GRID);
    }
    for (uint8_t div = 1; div < SCOPE_Y_DIVS; ++div) {
        uint16_t y = (uint16_t)(gy + ((uint32_t)gh * div) / SCOPE_Y_DIVS);
        lcd_rect((uint16_t)(gx + 1u), y, (uint16_t)(gw - 2u), 1, C_GRID);
    }
    lcd_rect((uint16_t)(gx + ((uint32_t)gw * 6u) / SCOPE_X_DIVS), (uint16_t)(gy + 1u), 2, (uint16_t)(gh - 2u), RGB565(67, 85, 95));
    lcd_rect((uint16_t)(gx + 1u), (uint16_t)(gy + ((uint32_t)gh * 4u) / SCOPE_Y_DIVS), (uint16_t)(gw - 2u), 2, RGB565(67, 85, 95));
}

static int16_t scope_stub_y(uint16_t px, uint16_t width, int16_t center, int16_t amp, uint8_t phase_offset) {
    uint8_t phase = width ? (uint8_t)(((uint32_t)px * 256u / width + phase_offset) & 0xFFu) : phase_offset;
    return (int16_t)(center - scope_sine_interp(phase) * amp / 64);
}

static int16_t scope_stub_amp(uint8_t ch2) {
    uint8_t vdiv = scope_safe_vdiv();

    if (vdiv == 1u) {
        return ch2 ? 27 : 36;
    }
    if (vdiv == 2u) {
        return ch2 ? 21 : 28;
    }
    return ch2 ? 34 : 46;
}

static void draw_scope_stub_trace(uint16_t gx,
                                  uint16_t gy,
                                  uint16_t gw,
                                  uint16_t gh,
                                  int16_t center,
                                  int16_t amp,
                                  uint16_t color,
                                  uint8_t phase_offset) {
    uint16_t plot_w = (uint16_t)(gw - 3u);
    int16_t x0 = (int16_t)(gx + 1u);
    int16_t prev_x = x0;
    int16_t prev_y = scope_stub_y(0, plot_w, center, amp, phase_offset);

    (void)gy;
    (void)gh;
    for (uint16_t px = 4; px <= plot_w; px = (uint16_t)(px + 4u)) {
        int16_t x = (int16_t)(x0 + px);
        int16_t y = scope_stub_y(px, plot_w, center, amp, phase_offset);
        lcd_line(prev_x, prev_y, x, y, color);
        prev_x = x;
        prev_y = y;
    }
}
#endif

// Clip segments, not individual samples: two points outside on the same
// side have no visible connection along the edge of the graticule.
static void scope_trace_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                             int16_t top, int16_t bottom, uint16_t color) {
    if ((y0 < top && y1 < top) || (y0 > bottom && y1 > bottom)) return;
    int16_t a = y0 < top ? top : y0 > bottom ? bottom : y0;
    int16_t b = y1 < top ? top : y1 > bottom ? bottom : y1;
    int16_t dx = x1 - x0;
    int32_t dy = (int32_t)y1 - y0;
    if (b != y1) x1 = (int16_t)(x0 + (int32_t)(b - y0) * dx / dy);
    if (a != y0) x0 += (int16_t)((int32_t)(a - y0) * dx / dy);
    lcd_line(x0, a, x1, b, color);
}

// As on the original scope, join consecutive samples vertically at the
// first sample's X. Coalesce flat runs without skipping any columns.
static void scope_draw_columns(const scope_column_t *columns, uint16_t count, int16_t x0,
                               int16_t top, int16_t bottom, uint16_t color) {
    for (uint16_t i = 0; i < count;) {
        uint16_t end = i + 1u;
        int16_t lo = columns[i].top, hi = columns[i].bottom;
        while (end < count && columns[end].top == lo && columns[end].bottom == hi) ++end;
        if (lo < top) lo = top;
        if (hi > bottom) hi = bottom;
        if (lo <= hi) lcd_rect((uint16_t)(x0 + i), (uint16_t)lo, end - i,
                               (uint16_t)(hi - lo + 1), color);
        i = end;
    }
}

static void draw_scope_afterglow_trace(uint8_t ch,
                                       int16_t x0,
                                       uint16_t width,
                                       int16_t top, int16_t bottom,
                                       uint16_t color) {
    if (ch >= 2u || !scope_ch_enabled[ch] || !ui.scope_afterglow ||
        !scope_after_valid[ch] || scope_after_count[ch] < 2u) {
        return;
    }

    if (ch == 0 && (scope_hide_traces == 1 || scope_hide_traces == 3)) {
        return;
    }
    if (ch == 1 && (scope_hide_traces == 2 || scope_hide_traces == 3)) {
        return;
    }

    uint16_t count = scope_after_count[ch];
    if (count > width + 1u) count = width + 1u;
    scope_draw_columns(scope_after_columns[ch], count, x0, top, bottom, scope_dim_color(color));
}

static void draw_scope_xy(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh, uint16_t color) {
    int16_t prev_x = -1;
    int16_t prev_y = -1;
    uint16_t start = ui.scope_display == SCOPE_DISPLAY_ROLL ? scope_roll_offset : 0u;

    if (!scope_ch_enabled[0] || !scope_ch_enabled[1]) {
        return;
    }

    if (scope_hide_traces > 0) {
        return;
    }

    for (uint16_t i = 0; i < SCOPE_SAMPLE_COUNT; i = (uint16_t)(i + 16u)) {
        uint16_t idx = (uint16_t)((start + i) & (SCOPE_SAMPLE_COUNT - 1u));
        uint8_t raw_x = scope_sample_raw_at(idx, 0);
        uint8_t raw_y = scope_sample_raw_at(idx, 1);
        int16_t x = (int16_t)(gx + 2u + (uint32_t)raw_x * (gw - 5u) / 255u);
        int16_t y = (int16_t)(gy + gh - 3u - (uint32_t)raw_y * (gh - 5u) / 255u);

        if (prev_x >= 0) {
            lcd_line(prev_x, prev_y, x, y, color);
        } else {
            lcd_rect((uint16_t)x, (uint16_t)y, 1, 1, color);
        }
        prev_x = x;
        prev_y = y;
    }
}

static void draw_scope_cursors(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh, uint16_t bg) {
    (void)bg;
    if (scope_fft_src == 4u && ui.scope_cursor_mode == SCOPE_CURSOR_BODE) {
        uint16_t half_h = (uint16_t)(gh / 2u);
        uint8_t sub = bode_cursor_sub;
        for (uint8_t i = 0; i < 2u; ++i) {
            uint16_t color = i == ui.scope_cursor_sel ? C_TEXT : C_MUTED;
            if (sub == 0u) {
                uint16_t x = (uint16_t)(gx + 1u + (uint32_t)scope_cursor_x[i] * (gw - 3u) / 255u);
                lcd_rect(x, (uint16_t)(gy + 1u), 1, (uint16_t)(gh - 2u), color);
                lcd_text((uint16_t)(x > 8u ? x - 7u : x), (uint16_t)(gy + 3u), i ? "F2" : "F1", color, bg, 1);
            } else {
                uint16_t base = (sub == 1u) ? gy : (uint16_t)(gy + half_h);
                uint16_t y = (uint16_t)(base + 1u + (uint32_t)scope_cursor_y[i] * (half_h - 3u) / 255u);
                lcd_rect((uint16_t)(gx + 1u), y, (uint16_t)(gw - 2u), 1, color);
                const char *cl = (sub == 1u) ? (i ? "DB2" : "DB1") : (i ? "P2" : "P1");
                lcd_text((uint16_t)(gx + 4u), (uint16_t)(y > 8u ? y - 7u : y), cl, color, bg, 1);
            }
        }
        return;
    }
    if (ui.scope_cursor_mode == SCOPE_CURSOR_TIME) {
        for (uint8_t i = 0; i < 2u; ++i) {
            uint16_t x = (uint16_t)(gx + 1u + (uint32_t)scope_cursor_x[i] * (gw - 3u) / 255u);
            uint16_t color = i == ui.scope_cursor_sel ? C_TEXT : C_MUTED;
            lcd_rect(x, (uint16_t)(gy + 1u), 1, (uint16_t)(gh - 2u), color);
            const char *cl;
            if (scope_fft_src == 4u) {
                cl = i ? "DB2" : "DB1";
            } else if (scope_fft_src == 1u || scope_fft_src == 2u) {
                cl = i ? "F2" : "F1";
            } else {
                cl = i ? "T2" : "T1";
            }
            lcd_text((uint16_t)(x > 8u ? x - 7u : x), (uint16_t)(gy + 3u), cl, color, bg, 1);
        }
    } else if (ui.scope_cursor_mode == SCOPE_CURSOR_LEVEL) {
        uint16_t half_h = (uint16_t)(gh / 2u);
        for (uint8_t i = 0; i < 2u; ++i) {
            uint16_t y;
            if (scope_fft_src == 4u) {
                uint16_t base = (i == 0u) ? gy : (uint16_t)(gy + half_h);
                y = (uint16_t)(base + 1u + (uint32_t)scope_cursor_y[i] * (half_h - 3u) / 255u);
            } else {
                y = (uint16_t)(gy + 1u + (uint32_t)scope_cursor_y[i] * (gh - 3u) / 255u);
            }
            uint16_t color = i == ui.scope_cursor_sel ? C_TEXT : C_MUTED;
            lcd_rect((uint16_t)(gx + 1u), y, (uint16_t)(gw - 2u), 1, color);
            const char *cl = (scope_fft_src == 4u) ? (i ? "P2" : "P1") : (i ? "Y2" : "Y1");
            lcd_text((uint16_t)(gx + 4u), (uint16_t)(y > 8u ? y - 7u : y), cl, color, bg, 1);
        }
    }
}

static scope_column_t scope_column(uint8_t a, uint8_t b) {
    return a < b ? (scope_column_t){a, b} : (scope_column_t){b, a};
}

#if LEGACY_RING_TRIGGER
typedef struct { uint8_t lo, hi; } scope_peak_t;

// One FPGA time bin is [min1, min2, max1, max2]. Reduce whole bins,
// repeating a bin when zoomed in, never interpolating between extrema.
static scope_peak_t scope_peak_bin(scope_plot_window_t w, uint8_t ch, unsigned x, unsigned columns) {
    unsigned bins = w.count / 2u;
    unsigned first = x * bins / columns;
    unsigned end = (x + 1u) * bins / columns;
    const uint8_t *p = scope_samples + 2u * w.start + ch + 4u * first;
    scope_peak_t out = {p[0], p[2]};
    for (unsigned i = first + 1u; i < end; ++i) {
        p += 4;
        if (p[0] < out.lo) out.lo = p[0];
        if (p[2] > out.hi) out.hi = p[2];
    }
    return out;
}
#endif

static void scope_prepare_columns(scope_column_t *out, uint16_t count, scope_plot_window_t w,
                                  uint8_t ch, int16_t center, int16_t height, uint16_t width) {
    if (!count) return;
#if LEGACY_RING_TRIGGER
    if (scope_frame_valid && scope_frame_peak) {
        scope_column_t prev = {0};
        for (uint16_t x = 0; x < count; ++x) {
            scope_peak_t bin = scope_peak_bin(w, ch, x, count);
            uint8_t a = (uint8_t)scope_scaled_sample_y(ch, bin.lo, center, height, 0, UINT8_MAX);
            uint8_t b = (uint8_t)scope_scaled_sample_y(ch, bin.hi, center, height, 0, UINT8_MAX);
            scope_column_t cur = scope_column(a, b);
            out[x] = cur;
            // Only bridge disjoint envelopes. A single spike stays one pixel wide.
            if (x && prev.bottom < cur.top) out[x].top = prev.bottom;
            if (x && prev.top > cur.bottom) out[x].bottom = prev.top;
            prev = cur;
        }
        return;
    }
#endif
    if (scope_frame_valid && ui.scope_display == SCOPE_DISPLAY_YT && width && w.count > width + 1u) {
        // Include the shared endpoint: adjacent columns meet even on steep ramps.
        uint16_t off = 0;
        uint8_t raw = scope_samples[scope_raw_index(w.start, ch)];
        for (uint16_t x = 0; x < count; ++x) {
            uint8_t lo = raw, hi = raw;
            uint16_t end = x == width ? off : (uint16_t)((uint32_t)(x+1u)*(w.count-1u)/width);
            while (off < end) {
                ++off;
                raw = scope_samples[scope_raw_index((w.start + off) & (scope_record_count()-1u), ch)];
                if (raw < lo) lo = raw;
                if (raw > hi) hi = raw;
            }
            uint8_t a = (uint8_t)scope_scaled_sample_y(ch, lo, center, height, 0, UINT8_MAX);
            uint8_t b = lo == hi ? a : (uint8_t)scope_scaled_sample_y(ch, hi, center, height, 0, UINT8_MAX);
            out[x] = scope_column(a, b);
        }
    } else {
        uint8_t a = (uint8_t)scope_sample_y(w, 0, ch, center, height, width, 0, UINT8_MAX);
        for (uint16_t x = 0; x < count; ++x) {
            uint8_t b = x+1u == count ? a :
                (uint8_t)scope_sample_y(w, x+1u, ch, center, height, width, 0, UINT8_MAX);
            out[x] = scope_column(a,b);
            a = b;
        }
    }
}

static scope_trace_cache_t *scope_trace_prepare(uint8_t ch2,
                                                int16_t x0,
                                                int16_t center,
                                                int16_t grid_height,
                                                uint16_t width,
                                                int16_t min_y,
                                                int16_t max_y) {
    scope_trace_cache_t *cache = &scope_trace_cache[ch2 ? 1u : 0u];
    if (cache->valid &&
        cache->ch2 == ch2 &&
        cache->timebase == ui.scope_timebase &&
        cache->phase == ui.scope_phase &&
        cache->frame_id == scope_frame_id &&
        cache->width == width &&
        cache->x0 == x0 &&
        cache->center == center &&
        cache->grid_height == grid_height &&
        cache->min_y == min_y &&
        cache->max_y == max_y) {
        return cache;
    }

    uint16_t count = width < SCOPE_TRACE_MAX_POINTS ? width + 1u : SCOPE_TRACE_MAX_POINTS;
    scope_plot_window_t window = scope_plot_window();
    scope_prepare_columns(cache->columns, count, window, ch2, center, grid_height, width);

    cache->valid = 1;
    cache->ch2 = ch2;
    cache->timebase = ui.scope_timebase;
    cache->count = count;
    cache->phase = ui.scope_phase;
    cache->frame_id = scope_frame_id;
    cache->width = width;
    cache->x0 = x0;
    cache->center = center;
    cache->grid_height = grid_height;
    cache->min_y = min_y;
    cache->max_y = max_y;
    return cache;
}

typedef struct { int16_t x0, y0, x1, y1; } scope_damage_rect_t;
static struct {
    union {
        int16_t y[2][SCOPE_SLOW_ROLL_MAX_POINTS];
        scope_column_t columns[2][PLOT_W - 2];
    };
    uint16_t count, seq;
    int16_t offset;
    uint8_t valid, timebase, yt_valid, yt_channels;
} scope_painted;
static scope_damage_rect_t scope_damage;
static uint8_t scope_partial;

static void scope_damage_include(int x0, int y0, int x1, int y1) {
    if (y0 < PLOT_Y + 1) y0 = PLOT_Y + 1;
    if (y1 > PLOT_Y + PLOT_H - 2) y1 = PLOT_Y + PLOT_H - 2;
    if (y1 < y0) return;
    if (x0 < scope_damage.x0) scope_damage.x0 = x0;
    if (x1 > scope_damage.x1) scope_damage.x1 = x1;
    if (y0 < scope_damage.y0) scope_damage.y0 = y0;
    if (y1 > scope_damage.y1) scope_damage.y1 = y1;
}

static int roll_x(int i) {
    return PLOT_X + 1 + i * (PLOT_W - 3) / (SCOPE_SLOW_ROLL_MAX_POINTS - 1);
}

// Measurement pills whose value changed join the damage. The trigger tag and the
// gaps in its dashes follow the pill widths, so a width change redraws everything.
static void scope_include_changed_measurements(void) {
    if (scope_readouts.layout_changed) scope_partial = 0;
    for (uint8_t ch = 0; ch < 2; ++ch) {
        if (!scope_readouts.changed[ch]) continue;
        unsigned rows = scope_readouts.count[ch];
        if (!rows) continue;
        int y = scope_measure_first_y(PLOT_Y + PLOT_H, rows);
        for (unsigned i = 0; i < rows; ++i) {
            uint8_t m = scope_readouts.row[ch][i].measure;
            if (scope_readouts.changed[ch] & scope_measure_bit(m)) {
                scope_damage_include(ch ? LCD_WIDTH / 2 : PLOT_X, y,
                             ch ? PLOT_X + PLOT_W - 1 : LCD_WIDTH / 2, y + SCOPE_PILL_H - 1);
            }
            y += SCOPE_MEASURE_ROW_H;
        }
    }
}

static void roll_prepare_damage(void) {
    uint16_t count = scope_slow_roll_count;
    int offset = scope_roll_display_offset;
    scope_partial = scope_painted.valid && scope_painted.timebase == ui.scope_timebase;
    scope_damage = (scope_damage_rect_t){LCD_WIDTH, LCD_HEIGHT, -1, -1};
    // Before the ring fills, only the joining segment and the new tail can change.
    unsigned start = 0;
    unsigned end = SCOPE_SLOW_ROLL_MAX_POINTS;
    if (scope_partial && !offset && !scope_painted.offset && count > scope_painted.count &&
        count - scope_painted.count == (uint16_t)(scope_slow_roll_seq - scope_painted.seq)) {
        start = scope_painted.count;
        end = count;
    }
    for (unsigned ch = 0; ch < 2; ++ch) {
        int center = scope_channel_center(scope_channel_base_center_for(ch), ch);
        int prev_old = start ? scope_painted.y[ch][start - 1] : INT16_MIN, prev_new = prev_old;
        int prev_changed = 0;
        if (!scope_ch_enabled[ch] || (scope_hide_traces & (1u << ch))) continue;
        for (unsigned col = start; col < end; ++col) {
            int i = (int)col - offset;
            int old = scope_painted.y[ch][col];
            int y = i >= 0 && i < count ? scope_roll_y(ch, i, center, PLOT_H) : INT16_MIN;
            int changed = old != y;
            if (scope_partial && (changed || prev_changed)) {
                int lo = INT16_MAX, hi = INT16_MIN;
                if (y != INT16_MIN) { lo = hi = y; }
                if (old != INT16_MIN && old < lo) lo = old;
                if (old > hi) hi = old;
                if (prev_new != INT16_MIN && y != INT16_MIN) {
                    if (prev_new < lo) lo = prev_new;
                    if (prev_new > hi) hi = prev_new;
                }
                if (prev_old != INT16_MIN && old != INT16_MIN) {
                    if (prev_old < lo) lo = prev_old;
                    if (prev_old > hi) hi = prev_old;
                }
                scope_damage_include(roll_x(col ? col - 1 : col), lo, roll_x(col), hi);
            }
            scope_painted.y[ch][col] = y;
            prev_old = old; prev_new = y; prev_changed = changed;
        }
    }
    if (scope_measure_visible) {
        scope_include_changed_measurements();
    }
    scope_painted.valid = 1;
    scope_painted.timebase = ui.scope_timebase;
    scope_painted.count = count;
    scope_painted.seq = scope_slow_roll_seq;
    scope_painted.offset = offset;
}

static scope_column_t scope_clipped_column(scope_column_t c) {
    unsigned lo = c.top, hi = c.bottom;
    if (lo < PLOT_Y + 1) lo = PLOT_Y + 1;
    if (hi > PLOT_Y + PLOT_H - 2) hi = PLOT_Y + PLOT_H - 2;
    return lo <= hi ? (scope_column_t){lo, hi} : (scope_column_t){255u, 0u};
}

static void scope_yt_prepare_damage(void) {
    uint8_t channels = scope_ch_enabled[0] | (scope_ch_enabled[1] << 1u);
    uint16_t width = PLOT_W - 3u, x = PLOT_X + 1u;
    scope_partial = scope_painted.yt_valid && scope_painted.timebase == ui.scope_timebase &&
                   scope_painted.yt_channels == channels;
    scope_damage = (scope_damage_rect_t){LCD_WIDTH, LCD_HEIGHT, -1, -1};
    for (uint8_t ch = 0; ch < 2; ++ch) {
        if (!(channels & (1u << ch)) || (scope_hide_traces & (1u << ch))) continue;
        int16_t base = (int16_t)(PLOT_Y + PLOT_H / 2 + (ch ? 28 : -28));
        int16_t center = scope_channel_center(base, ch);
        const scope_trace_cache_t *trace = scope_trace_prepare(ch, x, center, PLOT_H, width,
                                                              PLOT_Y + 1, PLOT_Y + PLOT_H - 2);
        for (uint16_t i = 0; i < trace->count; ++i) {
            scope_column_t prev = scope_painted.columns[ch][i];
            scope_column_t next = scope_clipped_column(trace->columns[i]);
            if (scope_partial && (prev.top != next.top || prev.bottom != next.bottom)) {
                scope_damage_include(x + i, prev.top, x + i, prev.bottom);
                scope_damage_include(x + i, next.top, x + i, next.bottom);
            }
            scope_painted.columns[ch][i] = next;
        }
    }
    uint8_t can_reuse = scope_partial;
    if (scope_measure_visible) scope_include_changed_measurements();
    if (can_reuse && !scope_partial) {
        // A pill width change can also move the trigger tag anywhere on the
        // plot, but does not affect the header or scale bar.
        scope_damage = (scope_damage_rect_t){PLOT_X, PLOT_Y, PLOT_X + PLOT_W - 1, PLOT_Y + PLOT_H - 1};
        scope_partial = 1;
    }
    scope_painted.yt_valid = 1;
    scope_painted.yt_channels = channels;
    scope_painted.timebase = ui.scope_timebase;
}

static void draw_scope_slow_roll_trace(uint8_t ch,
                                       int16_t x0,
                                       uint16_t width,
                                       int16_t center,
                                       uint16_t gy,
                                       uint16_t gh,
                                       uint16_t color) {
    if (ch >= 2u || !scope_ch_enabled[ch] || !scope_slow_roll_count) {
        return;
    }

    if (ch == 0 && (scope_hide_traces == 1 || scope_hide_traces == 3)) {
        return;
    }
    if (ch == 1 && (scope_hide_traces == 2 || scope_hide_traces == 3)) {
        return;
    }

    uint16_t count = scope_slow_roll_count;
    int16_t top = (int16_t)(gy + 1u), bottom = (int16_t)(gy + gh - 2u);
    int16_t prev_x = 0;
    int16_t prev_y = 0;
    uint8_t have_prev = 0;

    uint16_t first = 0;
    if (scope_partial) {
        // Include a neighbour on each side: a segment can cross the clip boundary.
        int left = (scope_damage.x0 - x0) * (int)(SCOPE_SLOW_ROLL_MAX_POINTS - 1) / width - scope_roll_display_offset - 1;
        int end = (scope_damage.x1 - x0) * (int)(SCOPE_SLOW_ROLL_MAX_POINTS - 1) / width - scope_roll_display_offset + 3;
        if (end <= 0 || left >= count) return;
        if (left > 0) first = (uint16_t)left;
        if (end < count) count = (uint16_t)end;
    }
    for (uint16_t i = first; i < count; ++i) {
        int16_t display_i = (int16_t)i + scope_roll_display_offset;
        int16_t x;
        if (display_i < 0 || display_i >= (int16_t)SCOPE_SLOW_ROLL_MAX_POINTS || roll_gap(i)) {
            have_prev = 0;
            continue;
        }
        int16_t y = scope_partial ? scope_painted.y[ch][display_i] : scope_roll_y(ch, i, center, gh);
        x = (int16_t)(x0 + ((uint32_t)(uint16_t)display_i * width) / (SCOPE_SLOW_ROLL_MAX_POINTS - 1u));
        if (!have_prev) {
            if (y >= top && y <= bottom) lcd_pixel(x, y, color);
            prev_x = x;
            prev_y = y;
            have_prev = 1;
            continue;
        }
        scope_trace_line(prev_x, prev_y, x, y, top, bottom, color);
        prev_x = x;
        prev_y = y;
    }
}

static void draw_scope_trace(uint16_t color,
                             uint8_t ch2,
                             int16_t x0,
                             int16_t center,
                             uint16_t width,
                             uint16_t gy,
                             uint16_t gh) {
    scope_trace_cache_t *trace;

    if (!scope_ch_enabled[ch2 ? 1u : 0u]) {
        return;
    }
    trace = scope_trace_prepare(ch2,
                                x0,
                                center,
                                (int16_t)gh,
                                width,
                                (int16_t)(gy + 1u),
                                (int16_t)(gy + gh - 2u));
    if (trace->count < 2u) {
        return;
    }

    if (!ch2 && (scope_hide_traces == 1 || scope_hide_traces == 3)) {
        return; 
    }
    if (ch2 && (scope_hide_traces == 2 || scope_hide_traces == 3)) {
        return; 
    }

    scope_draw_columns(trace->columns, trace->count, x0, trace->min_y, trace->max_y, color);
}

static void ui_draw_math_waveform(uint16_t gx, uint16_t gy, uint16_t gw, uint16_t gh) {
    if (!scope_math_mode || !scope_frame_valid ||
        !scope_ch_enabled[0] || !scope_ch_enabled[1] || gw < 4u || gh < 4u) {
        return;
    }

    int16_t center_y = (int16_t)(gy + gh / 2u);
    int16_t prev_y = -1;
    int16_t prev_x = 0;
    uint16_t math_color = RGB565(255, 0, 255);
    uint16_t width = (uint16_t)(gw - 3u);
    uint8_t slow_roll = scope_slow_roll_active();
    scope_plot_window_t window = {0};
    if (!slow_roll) window = scope_plot_window();
    uint16_t sample_count = slow_roll ? scope_slow_roll_count :
        (uint16_t)(width + 1u);
    if (!slow_roll && sample_count > SCOPE_TRACE_MAX_POINTS) sample_count = SCOPE_TRACE_MAX_POINTS;
    if (slow_roll && sample_count > SCOPE_SLOW_ROLL_MAX_POINTS) sample_count = SCOPE_SLOW_ROLL_MAX_POINTS;
    // Math uses the first operand's V/div and probe scale, independent of trace positions.
    uint8_t reference_ch = scope_math_op == 2u ? 1u : 0u;
    int32_t vdiv = (int32_t)scope_vdiv_mv_for_channel(reference_ch);

    for (uint16_t i = 0; i < sample_count; ++i) {
        uint16_t x_offset;
        uint8_t raw0;
        uint8_t raw1;
        if (slow_roll) {
            int16_t display_i = (int16_t)i + scope_roll_display_offset;
            if (display_i < 0 || display_i >= SCOPE_SLOW_ROLL_MAX_POINTS || roll_gap(i)) {
                prev_y = -1;
                continue;
            }
            x_offset = (uint16_t)((uint32_t)display_i * width / (SCOPE_SLOW_ROLL_MAX_POINTS - 1u));
        } else {
            x_offset = i;
            raw0 = scope_plot_raw(window, x_offset, 0, width, 1);
            raw1 = scope_plot_raw(window, x_offset, 1, width, 1);
        }
        int32_t mv0 = slow_roll ? roll_mv(0, i) : scope_raw_delta_mv(0, raw0);
        int32_t mv1 = slow_roll ? roll_mv(1, i) : scope_raw_delta_mv(1, raw1);
        int32_t mv = scope_math_op == 0u ? mv0 + mv1 :
            (scope_math_op == 1u ? mv0 - mv1 : mv1 - mv0);
        int32_t computed_y = center_y - scope_mv_to_pixels(mv, vdiv, (int16_t)gh);
        if (computed_y < gy + 1) computed_y = gy + 1;
        if (computed_y > gy + gh - 2) computed_y = gy + gh - 2;
        int16_t x = (int16_t)(gx + 1u + x_offset);
        if (prev_y != -1) {
            lcd_line(prev_x, prev_y, x, (int16_t)computed_y, math_color);
        }
        prev_x = x;
        prev_y = (int16_t)computed_y;
    }
}

static void draw_scope_immersive(void) {
    const uint16_t grid_bg = D_PLOT;
    uint16_t gx = PLOT_X, gy = PLOT_Y, gw = PLOT_W, gh = PLOT_H;

    if (!scope_partial) {
        lcd_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, D_BG);
        ui_draw_status_bar(scope_title(), D_SCOPE);
    }

#if SCOPE_UI_SAFE_STUB
    scope_sanitize_state();
    int16_t ch1_center = scope_channel_center((int16_t)(gy + gh / 2u - 30u), 0);
    int16_t ch2_center = scope_channel_center((int16_t)(gy + gh / 2u + 34u), 1);
    draw_scope_stub_grid(gx, gy, gw, gh, grid_bg);
    if (ui.scope_display == SCOPE_DISPLAY_XY) {
        draw_scope_xy(gx, gy, gw, gh, C_SCOPE);
    } else {
        if (ui.scope_afterglow) {
            if (scope_ch_enabled[0]) {
                draw_scope_stub_trace(gx, gy, gw, gh, ch1_center, (int16_t)(scope_stub_amp(0) + 16), scope_dim_color(C_CH1), (uint8_t)(ui.scope_phase - 18u));
            }
            if (scope_ch_enabled[1]) {
                draw_scope_stub_trace(gx, gy, gw, gh, ch2_center, (int16_t)(scope_stub_amp(1) + 12), scope_dim_color(C_CH2), (uint8_t)(ui.scope_phase + 46u));
            }
        }
        if (scope_ch_enabled[0]) {
            draw_scope_stub_trace(gx, gy, gw, gh, ch1_center, (int16_t)(scope_stub_amp(0) + 16), C_CH1, (uint8_t)ui.scope_phase);
        }
        if (scope_ch_enabled[1]) {
            draw_scope_stub_trace(gx, gy, gw, gh, ch2_center, (int16_t)(scope_stub_amp(1) + 12), C_CH2, (uint8_t)(ui.scope_phase + 64u));
        }
        draw_scope_channel_markers(gx, gy, gh, ch1_center, ch2_center, grid_bg);
    }
    draw_scope_trigger_line(gx, gy, gw, gh, grid_bg);
    draw_scope_cursors(gx, gy, gw, gh, grid_bg);
    draw_scope_cursor_readout(gx, gy, gw, gh, grid_bg);
    draw_scope_hpos_indicator(gx, gy, gw, gh, grid_bg);
    draw_scope_measurements(gx, gy, gw, gh, grid_bg);
    draw_scope_scale_status(220, grid_bg);
    return;
#endif

    scope_draw_graticule(gx, gy, gw, gh);

    if (scope_frame_valid || !scope_hw_enabled() || scope_fft_src == 4u) {
        if (ui.scope_display == SCOPE_DISPLAY_XY) {
            draw_scope_xy(gx, gy, gw, gh, C_SCOPE);
        } else {
            int16_t plot_x0 = (int16_t)(gx + 1u);
            uint16_t plot_w = (uint16_t)(gw - 3u);
            int16_t ch1_center = scope_channel_center((int16_t)(gy + gh / 2u - 28u), 0);
            int16_t ch2_center = scope_channel_center((int16_t)(gy + gh / 2u + 28u), 1);
            if (scope_slow_roll_active()) {
                draw_scope_slow_roll_trace(0, plot_x0, plot_w, ch1_center, gy, gh, C_CH1);
                draw_scope_slow_roll_trace(1, plot_x0, plot_w, ch2_center, gy, gh, C_CH2);
            } else if (scope_fft_src == 4u) {
                ui_draw_bode(gx, gy, gw, gh);
            } else {
                draw_scope_afterglow_trace(0, plot_x0, plot_w, gy + 1, gy + gh - 2, C_CH1);
                draw_scope_afterglow_trace(1, plot_x0, plot_w, gy + 1, gy + gh - 2, C_CH2);
                draw_scope_trace(C_CH1, 0, plot_x0, ch1_center, plot_w, gy, gh);
                draw_scope_trace(C_CH2, 1, plot_x0, ch2_center, plot_w, gy, gh);
            }
            if (scope_fft_src != 4u) {
                ui_draw_math_waveform(gx, gy, gw, gh);
                ui_draw_fft_spectrum(gx, gy, gw, gh);
                draw_scope_channel_markers(gx, gy, gh, ch1_center, ch2_center, grid_bg);
                draw_scope_trigger_line(gx, gy, gw, gh, grid_bg);
            }
        }
        draw_scope_cursors(gx, gy, gw, gh, grid_bg);
        draw_scope_cursor_readout(gx, gy, gw, gh, grid_bg);
        draw_scope_hpos_indicator(gx, gy, gw, gh, grid_bg);
        draw_scope_measure_readout((uint16_t)(gx + 6u), gy, (uint16_t)(gw - 12u), gh);
    } else {
        gfx_text_center((int16_t)gx, (int16_t)(gy + 80u), gw, &font_medium,
                        scope_hw_ready() ? "Waiting for trigger" : "Starting FPGA", D_MUTED, grid_bg);
    }

    if (!scope_partial) {
        draw_scope_scale_status(220, D_BG);
        ui_draw_math_menu();
    }
}

static uint8_t gen_clamped_duty(void) {
    uint8_t duty = ui.gen_duty_percent;

    if (duty < 1u) {
        duty = 1u;
    } else if (duty > 100u) {
        duty = 100u;
    }
    return duty;
}

static uint8_t gen_clamped_amp_tenths(void) {
    uint8_t amp_tenths = ui.gen_amp_tenths_v;

    if (amp_tenths < 1u) {
        amp_tenths = 1u;
    } else if (amp_tenths > 33u) {
        amp_tenths = 33u;
    }
    return amp_tenths;
}

static void arb_load_waveform(void);

static void gen_cycle_wave(int8_t dir) {
    uint8_t idx = 0;
    uint8_t count = (uint8_t)sizeof(gen_wave_order);

    for (uint8_t i = 0; i < count; ++i) {
        if (gen_wave_order[i] == ui.gen_wave) {
            idx = i;
            break;
        }
    }

    if (dir > 0) {
        idx = (uint8_t)((idx + 1u) % count);
    } else {
        idx = idx == 0u ? (uint8_t)(count - 1u) : (uint8_t)(idx - 1u);
    }
    ui.gen_wave = gen_wave_order[idx];
    gen_normalize_param();
    if (ui.gen_wave == SIGGEN_WAVE_ARBITRARY) {
        arb_scan_files();
        if (arb_file_index >= arb_file_count() && arb_file_count() > 0) {
            arb_file_index = 0;
        }
        arb_load_waveform();
    }
}

static uint8_t gen_wave_uses_duty(void) {
    if (ui.gen_wave == SIGGEN_WAVE_ARBITRARY) {
        return 1;
    }
    return ui.gen_wave == SIGGEN_WAVE_SQUARE ||
           ui.gen_wave == SIGGEN_WAVE_TRIANGLE ||
           ui.gen_wave == SIGGEN_WAVE_SINKER_PULSE;
}

static uint8_t gen_param_available(uint8_t param) {
    if (ui.gen_wave == SIGGEN_WAVE_ARBITRARY) {
        return 1;
    }
    return param != GEN_PARAM_DUTY || gen_wave_uses_duty();
}

static void gen_normalize_param(void) {
    if (ui.gen_param >= GEN_PARAM_COUNT || !gen_param_available(ui.gen_param)) {
        ui.gen_param = GEN_PARAM_FREQ;
    }
}

static uint8_t gen_preview_cycles_for(uint32_t freq_hz) {
    if (freq_hz < 100u) {
        return 1;
    }
    if (freq_hz < 1000u) {
        return 2;
    }
    if (freq_hz < 10000u) {
        return 3;
    }
    if (freq_hz < 100000u) {
        return 5;
    }
    if (freq_hz < 1000000u) {
        return 7;
    }
    return 9;
}

static uint8_t gen_preview_cycles(void) {
    return gen_preview_cycles_for(ui.gen_freq_hz);
}

static uint16_t gen_preview_exp_rise(uint8_t phase) {
    uint32_t x = phase;
    return (uint16_t)((x * x * x) / (255u * 255u));
}

static uint16_t gen_preview_lorentz(uint8_t phase) {
    int32_t x = (int32_t)phase - 128;
    uint32_t g2 = 23u * 23u;
    uint32_t x2 = (uint32_t)(x * x);
    return (uint16_t)(255u * g2 / (x2 + g2));
}

static uint16_t gen_preview_sample(uint8_t phase, uint16_t point) {
    uint8_t duty = gen_clamped_duty();
    uint16_t split = (uint16_t)((uint32_t)duty * 255u / 100u);
    uint16_t value;

    if (ui.gen_wave == SIGGEN_WAVE_SQUARE && duty >= 100u) {
        return 255u;
    }
    if (split < 1u) {
        split = 1u;
    } else if (split > 254u) {
        split = 254u;
    }

    if (ui.gen_wave == SIGGEN_WAVE_SQUARE) {
        return phase < split ? 255u : 0u;
    } else if (ui.gen_wave == SIGGEN_WAVE_SAW) {
        return phase;
    } else if (ui.gen_wave == SIGGEN_WAVE_TRIANGLE) {
        if (phase < split) {
            return (uint16_t)((uint32_t)phase * 255u / split);
        }
        return (uint16_t)((uint32_t)(255u - phase) * 255u / (255u - split));
    } else if (ui.gen_wave == SIGGEN_WAVE_HALF) {
        int16_t signed_sample = phase < 128u ? scope_sine_interp(phase) : 0;
        if (signed_sample <= 0) {
            return 0;
        }
        return (uint16_t)((uint16_t)signed_sample * 255u / 64u);
    } else if (ui.gen_wave == SIGGEN_WAVE_FULL) {
        int16_t signed_sample = scope_sine_interp(phase);
        if (signed_sample < 0) {
            signed_sample = (int16_t)-signed_sample;
        }
        return (uint16_t)((uint16_t)signed_sample * 255u / 64u);
    } else if (ui.gen_wave == SIGGEN_WAVE_POS_STEP) {
        value = (uint16_t)((phase / 51u) * 64u);
        if (value > 255u) {
            value = 255u;
        }
        return value;
    } else if (ui.gen_wave == SIGGEN_WAVE_REV_STEP) {
        value = (uint16_t)(255u - (phase / 51u) * 64u);
        if (value > 255u) {
            value = 0;
        }
        return value;
    } else if (ui.gen_wave == SIGGEN_WAVE_EXP_RISE) {
        return gen_preview_exp_rise(phase);
    } else if (ui.gen_wave == SIGGEN_WAVE_EXP_FALL) {
        return (uint16_t)(255u - gen_preview_exp_rise(phase));
    } else if (ui.gen_wave == SIGGEN_WAVE_NOISE) {
        uint32_t n = (uint32_t)point * 1103515245u + (uint32_t)phase * 12345u + 0x9E37u;
        return (uint16_t)((n >> 24) & 0xFFu);
    } else if (ui.gen_wave == SIGGEN_WAVE_DC) {
        return 255u;
    } else if (ui.gen_wave == SIGGEN_WAVE_MULTI_AUDIO) {
        int16_t value = (int16_t)(scope_sine_interp(phase) +
                                  scope_sine_interp((uint16_t)(phase * 3u)) / 2 +
                                  scope_sine_interp((uint16_t)(phase * 5u)) / 3);
        if (value < -64) {
            value = -64;
        } else if (value > 64) {
            value = 64;
        }
        return (uint16_t)((uint16_t)(value + 64) * 255u / 128u);
    } else if (ui.gen_wave == SIGGEN_WAVE_SINKER_PULSE) {
        if (phase < split) {
            return (uint16_t)(255u - (uint32_t)phase * 255u / split);
        }
        return 0;
    } else if (ui.gen_wave == SIGGEN_WAVE_ARBITRARY) {
        uint16_t count = arb_sample_count;
        uint16_t idx;

        if (count == 0) {
            return 0;
        }
        idx = (uint16_t)((uint32_t)phase * count / 255u);
        if (idx >= count) {
            idx = (uint16_t)(count - 1u);
        }
        return arb_samples[idx];
    } else if (ui.gen_wave == SIGGEN_WAVE_LORENTZ) {
        return gen_preview_lorentz(phase);
    } else {
        int16_t signed_sample = scope_sine_interp(phase);
        return (uint16_t)((uint16_t)(signed_sample + 64) * 255u / 128u);
    }
}

static int16_t gen_wave_preview_y(uint16_t point, uint16_t width, int16_t center, int16_t amp) {
    uint16_t repeated_point;
    uint8_t phase;
    uint16_t sample;
    int16_t scaled_amp;

    if (!width) {
        return center;
    }

    repeated_point = (uint16_t)((uint32_t)point * 256u * gen_preview_cycles() / width);
    phase = (uint8_t)repeated_point;
    sample = gen_preview_sample(phase, repeated_point);
    scaled_amp = (int16_t)((int32_t)amp * gen_clamped_amp_tenths() / 33);
    if (scaled_amp < 1) {
        scaled_amp = 1;
    }
    return (int16_t)(center + scaled_amp - (int16_t)((uint32_t)sample * (uint16_t)(scaled_amp * 2) / 255u));
}

static const char *const gen_wave_names[] = {
    "Sine", "Square", "Sawtooth", "Half wave", "Full wave",
    "Step up", "Step down", "Exp rise", "Exp fall", "DC",
    "Multi-audio", "Sinker pulse", "Lorentz", "Triangle", "Noise", "Arbitrary",
};

// Preview: a rounded plot with a dotted centre line and the waveform drawn
// anti-aliased in the generator's violet.
static void draw_gen_wave_preview(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t bg) {
    uint16_t center_y = (uint16_t)(y + h / 2u);
    uint16_t plot_x0 = (uint16_t)(x + 8u);
    uint16_t plot_w = (uint16_t)(w - 16u);
    int16_t amp = (int16_t)(h / 2u - 12u);
    int16_t prev_x = (int16_t)plot_x0;
    int16_t prev_y = gen_wave_preview_y(0, plot_w, (int16_t)center_y, amp);

    gfx_round_rect(x, y, w, h, 10, D_PLOT, bg);
    if (!lcd_collecting()) {
        for (uint16_t px = (uint16_t)(x + 6u); px < (uint16_t)(x + w - 6u); px = (uint16_t)(px + 3u)) {
            lcd_pixel((int16_t)px, (int16_t)center_y, D_PLOT_AXIS);
        }
        for (uint8_t q = 1; q < 4u; ++q) {
            uint16_t gx = (uint16_t)(x + (uint32_t)w * q / 4u);
            for (uint16_t py = (uint16_t)(y + 5u); py < (uint16_t)(y + h - 5u); py = (uint16_t)(py + 4u)) {
                lcd_pixel((int16_t)gx, (int16_t)py, D_PLOT_DOT);
            }
        }
    }
    // One column at a time: a solid span from this point to the next, two
    // pixels thick, with a soft pixel at each end. Unlike joined line
    // segments this never paints over itself, so the trace stays even.
    (void)prev_x;
    for (uint16_t px = 0; px < plot_w; ++px) {
        int16_t y0 = px ? prev_y : gen_wave_preview_y(0, plot_w, (int16_t)center_y, amp);
        int16_t y1 = gen_wave_preview_y((uint16_t)(px + 1u), plot_w, (int16_t)center_y, amp);
        int16_t lo = y0 < y1 ? y0 : y1;
        int16_t hi = (int16_t)((y0 > y1 ? y0 : y1) + 1);
        int16_t sx = (int16_t)(plot_x0 + px);
        lcd_rect((uint16_t)sx, (uint16_t)lo, 1, (uint16_t)(hi - lo + 1), D_GEN);
        lcd_pixel(sx, (int16_t)(lo - 1), gfx_blend(D_GEN, D_PLOT, 6));
        lcd_pixel(sx, (int16_t)(hi + 1), gfx_blend(D_GEN, D_PLOT, 6));
        prev_y = y1;
    }
}


// The frequency large, waveform, amplitude and duty above it, and the
// preview in one card. DC has no frequency: its name stays the large text.
static void draw_gen_wave_card(uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
    uint8_t wave = ui.gen_wave < SIGGEN_WAVE_COUNT ? ui.gen_wave : SIGGEN_WAVE_SINE;
    uint8_t dc = wave == SIGGEN_WAVE_DC;
    char freq[16];
    char summary[32];
    format_frequency_hz(freq, ui.gen_freq_hz);
    format_gen_summary(summary, dc ? "" : gen_wave_names[wave], gen_clamped_amp_tenths(),
                       gen_wave_uses_duty() && wave != SIGGEN_WAVE_ARBITRARY ? gen_clamped_duty() : 0u);
    gfx_round_rect(x, y, w, h, 14, D_CARD, D_BG);
    gfx_text((int16_t)(x + 12u), (int16_t)(y + 6u), &font_small, summary, D_MUTED, D_CARD);
    gfx_text((int16_t)(x + 12u), (int16_t)(y + 17u), &font_large, dc ? gen_wave_names[wave] : freq, D_TEXT, D_CARD);
    draw_gen_wave_preview((uint16_t)(x + 8u), (uint16_t)(y + 54u), (uint16_t)(w - 16u), (uint16_t)(h - 62u), D_CARD);
}

// Output state: a tall card with a power icon, green when the output is on.
static void draw_gen_output_panel(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t bg) {
    uint8_t on = ui.running;
    uint16_t card = on ? D_GREEN_CARD : D_CARD;
    uint16_t accent = on ? D_GREEN : D_MUTED;
    uint16_t cx = (uint16_t)(x + w / 2u);
    uint16_t cy = (uint16_t)(y + h / 2u - 6u);

    gfx_round_rect(x, y, w, h, 14, card, bg);
    gfx_text_center((int16_t)x, (int16_t)(y + 6u), w, &font_small, "OUTPUT", on ? D_GREEN_SUB : D_MUTED, card);
    gfx_round_rect((uint16_t)(cx - 22u), (uint16_t)(cy - 22u), 44, 44, 22, on ? D_GREEN : D_TRACK, card);
    gfx_text((int16_t)(cx - 8u), (int16_t)(cy - 8u), &font_icons, ICON_START_MD, on ? D_BG : D_SUB, on ? D_GREEN : D_TRACK);
    gfx_text_center((int16_t)x, (int16_t)(cy + 28u), w, &font_large, on ? "On" : "Off", on ? D_TEXT : D_SUB, card);
    // The key that switches the output, centred under On/Off (key cap: icon + 10 px).
    ui_draw_keycap((int16_t)(cx - (gfx_text_width(&font_icons, ICON_PLAYPAUSE_SM) + 10u) / 2u), (int16_t)(y + h - 26u),
                   ICON_PLAYPAUSE_SM, 0, card);
    (void)accent;
}

static void draw_gen_cards(void) {
    enum { X = 8, Y = 26, H = 172 };
    draw_gen_wave_card(X, Y, GEN_OUTPUT_X - X - GEN_PARAM_CHIP_GAP, H);
    draw_gen_output_panel(GEN_OUTPUT_X, Y, GEN_OUTPUT_W, H, D_BG);
}

// Digit-by-digit editors: fixed-width digits; the place being edited sits
// on a solid accent block, leading zeros are dimmed.
static int16_t draw_editor_digits(int16_t x, uint16_t y, const char *digits, uint8_t count,
                                 int8_t selected, uint8_t dim, uint8_t separator_after, const char *separator,
                                 uint16_t accent, uint16_t fg, uint16_t bg) {
    uint16_t adv = gfx_text_width(&font_medium, "0");
    for (uint8_t i = 0; i < count; ++i) {
        char text[2] = {digits[i], 0};
        if ((int8_t)i == selected) {
            gfx_round_rect((uint16_t)(x - 2), (uint16_t)(y + 1u), (uint16_t)(adv + 3u), 16, 4, accent, bg);
            gfx_text(x, (int16_t)y, &font_medium, text, D_BG, accent);
        } else {
            gfx_text(x, (int16_t)y, &font_medium, text, i < dim ? D_DISABLED : fg, bg);
        }
        x = (int16_t)(x + (int16_t)adv);
        if (separator_after & (1u << i)) {
            x = gfx_text(x, (int16_t)y, &font_medium, separator, i < dim ? D_DISABLED : fg, bg);
        }
    }
    return x;
}

static void ui_draw_editor_digits(int16_t x, uint16_t y, const char *digits, uint8_t count,
                                  int8_t selected, uint8_t dim, uint16_t accent, uint16_t fg, uint16_t bg) {
    (void)draw_editor_digits(x, y, digits, count, selected, dim, 0, 0, accent, fg, bg);
}

static void draw_gen_param_chip(uint16_t x, uint16_t y, uint16_t w, uint8_t param, const char *value) {
    uint8_t enabled = gen_param_available(param);
    uint8_t active = enabled && ui.gen_param == param;
    uint8_t arbitrary = ui.gen_wave == SIGGEN_WAVE_ARBITRARY;
    uint16_t bg;
    uint16_t fg = active ? D_TEXT : D_SUB;
    uint16_t vy = (uint16_t)(y + 14u);
    int8_t sel = active ? (int8_t)gen_freq_edit_pos : -1;

    if ((param == GEN_PARAM_FREQ && !arbitrary) ||
        (param == GEN_PARAM_DUTY && enabled && !arbitrary) ||
        (param == GEN_PARAM_AMP && enabled)) {
        char digits[GEN_FREQ_EDIT_DIGITS + 1u];
        int16_t ex;
        bg = ui_chip_frame(x, y, w, D_GEN, active);
        gfx_text((int16_t)(x + 8u), (int16_t)(y + 3u), &font_small, gen_param_labels[param], active ? D_GEN : D_MUTED, bg);
        if (param == GEN_PARAM_FREQ) {
            enum { GROUPS_OF_THREE = (1u << 0) | (1u << 3) }; // 0,000,000
            format_gen_freq_digits(digits);
            ex = draw_editor_digits((int16_t)(x + 5u), vy, digits, GEN_FREQ_EDIT_DIGITS, sel,
                                    editor_dim_digits(digits, GEN_FREQ_EDIT_DIGITS), GROUPS_OF_THREE, ",", D_GEN, fg, bg);
            gfx_text((int16_t)(ex + 2), (int16_t)(vy + 3u), &font_small, "Hz", fg, bg);
        } else if (param == GEN_PARAM_DUTY) {
            format_u16_3(gen_clamped_duty(), digits);
            ex = draw_editor_digits((int16_t)(x + 12u), vy, digits, GEN_DUTY_EDIT_DIGITS, sel,
                                    editor_dim_digits(digits, GEN_DUTY_EDIT_DIGITS), 0, 0, D_GEN, fg, bg);
            gfx_text((int16_t)(ex + 2), (int16_t)vy, &font_medium, "%", fg, bg);
        } else {
            format_u8_2(gen_clamped_amp_tenths(), digits);
            ex = draw_editor_digits((int16_t)(x + 18u), vy, digits, GEN_AMP_EDIT_DIGITS, sel, 0, 1u, ".", D_GEN, fg, bg);
            gfx_text((int16_t)(ex + 2), (int16_t)vy, &font_medium, "V", fg, bg);
        }
        return;
    }
    ui_draw_chip(x, y, w, gen_param_labels[param], value, D_GEN, active, enabled);
}

static void draw_gen_param_row(uint16_t x, uint16_t y) {
    uint8_t wave = ui.gen_wave < SIGGEN_WAVE_COUNT ? ui.gen_wave : SIGGEN_WAVE_SINE;
    const char *freq_val = "";
    const char *duty_val = "";
    const char *amp_val = "";

    if (wave == SIGGEN_WAVE_ARBITRARY) {
        freq_val = arb_file_index < arb_file_count() ? arb_file_name(arb_file_index) : "NO FILE";
        {
            static char pts_buf[8];
            uint16_t cnt;
            uint16_t div;
            uint8_t pos;
            uint8_t started;

            cnt = arb_sample_count;
            if (cnt == 0) {
                cnt = 1;
            }
            pos = 0;
            started = 0;
            div = 1000;
            while (div > 0) {
                uint8_t digit = (uint8_t)(cnt / div);
                cnt %= div;
                if (digit > 0 || started || div == 1) {
                    started = 1;
                    pts_buf[pos++] = (char)('0' + digit);
                }
                div /= 10;
            }
            if (pos >= 4) {
                pts_buf[pos++] = 'p';
                pts_buf[pos++] = 't';
            } else {
                pts_buf[pos++] = 'p';
                pts_buf[pos++] = 't';
                pts_buf[pos++] = 's';
            }
            pts_buf[pos] = 0;
            duty_val = pts_buf;
        }
    }

    draw_gen_param_chip(x, y, GEN_WAVE_CHIP_W, GEN_PARAM_WAVE, gen_wave_names[wave]);
    x += GEN_WAVE_CHIP_W + GEN_PARAM_CHIP_GAP;
    draw_gen_param_chip(x, y, GEN_FREQ_CHIP_W, GEN_PARAM_FREQ, freq_val);
    x += GEN_FREQ_CHIP_W + GEN_PARAM_CHIP_GAP;
    draw_gen_param_chip(x, y, GEN_DUTY_CHIP_W, GEN_PARAM_DUTY, duty_val);
    x += GEN_DUTY_CHIP_W + GEN_PARAM_CHIP_GAP;
    draw_gen_param_chip(x, y, GEN_AMP_CHIP_W, GEN_PARAM_AMP, amp_val);
}

static void ui_draw_gen_sweep_menu(void) {
    static const char *const sweep_names[] = {"Off", "Linear", "Log"};
    static const char *const fm_names[] = {"Off", "On"};
    static const char *const fm_wave_names[] = {"Sine", "Triangle", "Square"};
    uint8_t sel = gen_sweep_row_selected;
    uint16_t y;
    uint16_t fill;

    if (!gen_sweep_menu_active) {
        return;
    }
    y = ui_list_begin("Sweep and modulation", ICON_GENERATOR_SM, D_GEN, gfx_blend(D_GEN, D_CARD, 4), 7);

    ui_list_row(y, "Sweep", sweep_names[gen_sweep_mode < 3u ? gen_sweep_mode : 0u], sel == 0u, 1, D_GEN);
    y = (uint16_t)(y + UI_LIST_ROW_H);
    fill = ui_list_row(y, "Sweep time", 0, sel == 1u, gen_sweep_mode != 0u, D_GEN);
    ui_list_digits(y, gen_sweep_ms, (uint8_t)(ui_edit_digit_active && sel == 1u), ui_edit_digit_index,
                   "ms", sel == 1u, gen_sweep_mode != 0u, D_GEN, fill);
    y = (uint16_t)(y + UI_LIST_ROW_H);
    fill = ui_list_row(y, "Start freq", 0, sel == 2u, gen_sweep_mode != 0u, D_GEN);
    ui_list_digits(y, freq_clamp_display(siggen_sweep_start_hz, sweep_start_unit),
                   (uint8_t)(ui_edit_digit_active && sel == 2u), ui_edit_digit_index,
                   freq_unit_labels[sweep_start_unit < 3u ? sweep_start_unit : 0u], sel == 2u, gen_sweep_mode != 0u, D_GEN, fill);
    y = (uint16_t)(y + UI_LIST_ROW_H);
    fill = ui_list_row(y, "Stop freq", 0, sel == 3u, gen_sweep_mode != 0u, D_GEN);
    ui_list_digits(y, freq_clamp_display(siggen_sweep_stop_hz, sweep_stop_unit),
                   (uint8_t)(ui_edit_digit_active && sel == 3u), ui_edit_digit_index,
                   freq_unit_labels[sweep_stop_unit < 3u ? sweep_stop_unit : 0u], sel == 3u, gen_sweep_mode != 0u, D_GEN, fill);
    y = (uint16_t)(y + UI_LIST_ROW_H);
    ui_list_row(y, "FM", fm_names[gen_fm_mode ? 1u : 0u], sel == 4u, 1, D_GEN);
    y = (uint16_t)(y + UI_LIST_ROW_H);
    ui_list_row(y, "FM wave", fm_wave_names[gen_fm_source < 3u ? gen_fm_source : 0u], sel == 5u, gen_fm_mode != 0u, D_GEN);
    y = (uint16_t)(y + UI_LIST_ROW_H);
    fill = ui_list_row(y, "FM freq", 0, sel == 6u, gen_fm_mode != 0u, D_GEN);
    ui_list_digits(y, freq_clamp_display(gen_fm_freq_hz, fm_freq_unit),
                   (uint8_t)(ui_edit_digit_active && sel == 6u), ui_edit_digit_index,
                   freq_unit_labels[fm_freq_unit < 3u ? fm_freq_unit : 0u], sel == 6u, gen_fm_mode != 0u, D_GEN, fill);
}

static void draw_generator_immersive(void) {
    lcd_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, D_BG);
    ui_draw_status_bar("Signal Generator", D_GEN);
    draw_gen_cards();
    lcd_rect(0, Y_SOFT, LCD_WIDTH, H_SOFT, D_BG);
    draw_gen_param_row(GEN_PARAM_ROW_X, (uint16_t)(Y_SOFT + 4u));
    ui_draw_gen_sweep_menu();
}

// ---------------------------------------------------------------------------
// Main menu: a 2x2 grid of tool cards in the multimeter screen's style.
// ---------------------------------------------------------------------------

typedef struct {
    const char *icon;
    const char *title;
    const char *subtitle;
    uint16_t accent;
    uint16_t tint;
} menu_card_t;

static const menu_card_t menu_cards[4] = {
    {ICON_MULTIMETER_MD, "Multimeter", "Volts, ohms, current", RGB565(90, 200, 250), RGB565(31, 58, 73)},
    {ICON_SCOPE_MD, "Oscilloscope", "2 channels, FFT, math", RGB565(52, 211, 153), RGB565(22, 56, 44)},
    {ICON_GENERATOR_MD, "Signal Generator", "Waves, sweep, CSV", RGB565(167, 139, 250), RGB565(49, 40, 82)},
    {ICON_SETTINGS_MD, "Settings", "Display, sound, storage", RGB565(255, 181, 71), RGB565(66, 48, 20)},
};

static void draw_mode_menu_card(uint8_t index) {
    enum { W = 148, H = 84, GAP = 8, X0 = 8, Y0 = 30 };
    const menu_card_t *card = &menu_cards[index];
    uint8_t selected = ui.menu_index == index;
    uint16_t x = (uint16_t)(X0 + (index % 2u) * (W + GAP));
    uint16_t y = (uint16_t)(Y0 + (index / 2u) * (H + GAP));
    uint16_t bg = selected ? RGB565(30, 37, 48) : D_CARD;

    if (selected) {
        gfx_round_rect(x, y, W, H, 14, card->accent, D_BG);
        gfx_round_rect((uint16_t)(x + 2u), (uint16_t)(y + 2u), W - 4u, H - 4u, 12, bg, card->accent);
    } else {
        gfx_round_rect(x, y, W, H, 14, bg, D_BG);
    }

    // Icon tile: tinted when idle, solid accent when selected.
    gfx_round_rect((uint16_t)(x + 12u), (uint16_t)(y + 11u), 36, 36, 10,
                   selected ? card->accent : card->tint, bg);
    gfx_text((int16_t)(x + 17u), (int16_t)(y + 16u), &font_icons, card->icon,
             selected ? D_BG : card->accent, selected ? card->accent : card->tint);


    gfx_text((int16_t)(x + 12u), (int16_t)(y + 48u), &font_medium, card->title, selected ? D_TEXT : D_SUB, bg);
    gfx_text((int16_t)(x + 12u), (int16_t)(y + 64u), &font_small, card->subtitle, D_MUTED, bg);
}

static void ui_draw_key_hints(uint16_t y, const char *move, const char *ok, const char *back);

static void draw_mode_menu(void) {
    enum { HINT_Y = 216 };

    lcd_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, D_BG);
    ui_draw_status_bar("Menu", D_TEXT);
    for (uint8_t i = 0; i < 4u; ++i) {
        draw_mode_menu_card(i);
    }

    ui_draw_key_hints(HINT_Y, "choose", "open", 0);
}

static const char *startup_label(void) {
    if (ui_settings.startup_screen == SETTINGS_START_MENU) {
        return startup_labels[0];
    }
    if (ui_settings.startup_screen == SETTINGS_START_DMM) {
        return startup_labels[1];
    }
    if (ui_settings.startup_screen == SETTINGS_START_SCOPE) {
        return startup_labels[2];
    }
    if (ui_settings.startup_screen == SETTINGS_START_GEN) {
        return startup_labels[3];
    }
    return startup_labels[1];
}

static const char *settings_value_text(uint8_t row, char out[12]) {
    (void)out;
    if (row == 0u) {
        return beep_level_labels[ui_settings.beep_level];
    }
    if (row == 1u) {
        return brightness_level_labels[ui_settings.brightness_level];
    }
    if (row == 2u) {
        return startup_label();
    }
    if (row == 3u) {
        uint8_t sleep = ui_settings.sleep_enabled < SETTINGS_SLEEP_COUNT ? ui_settings.sleep_enabled : 0u;
        return sleep_labels[sleep];
    }
    if (row == SETTINGS_BOOT_EXPORT_ROW) {
        return "EXPORT";
    }
    if (row == SETTINGS_ROW_RESET) {
        // Seven characters, so it is drawn at the same size as the values
        // on the tiles beside it; "DEFAULTS" was one too many and dropped
        // to half size, which made the tile look disabled.
        return "FACTORY";
    }
    return FIRMWARE_VERSION_TEXT;
}

// Also reported over CDC, because with no keypad fitted the About page is
// out of reach and there is otherwise no way to tell what is running.
const char *ui_firmware_version(void) {
    return FIRMWARE_VERSION_TEXT;
}

// The revision decides which binary may be flashed, and until now the only
// way to tell was to open the case. HW4.0 drives a Gowin FPGA, everything
// before it an AGM part, and the two builds are not interchangeable.
static const char *hardware_revision_text(void) {
#if HW_TARGET_HW40
    return "HW4.0";
#else
    return "HW3.x";
#endif
}

// Free space on the capture drive, read once when the page opens. Walking
// the FAT takes a flash read and locks the host out of the drive for its
// duration, so it is not something to do on every frame.
static void settings_refresh_storage(void) {
    uint32_t free_kb = 0;
    uint32_t total_kb = 0;

    ui.storage_known = usb_msc_storage_free_kb(&free_kb, &total_kb);
    ui.storage_free_kb = free_kb;
    ui.storage_total_kb = total_kb;
}


enum {
    BOOT_EXPORT_UI_NONE,
    BOOT_EXPORT_UI_CONFIRM,
    BOOT_EXPORT_UI_SAVING,
    BOOT_EXPORT_UI_RESULT,
};

// ---------------------------------------------------------------------------
// Key hints and dialogs shared by the menu, settings and pop-ups.
// ---------------------------------------------------------------------------


// A key cap: a small rounded chip holding an icon or a word.
static int16_t ui_draw_keycap(int16_t x, int16_t y, const char *icon, const char *word, uint16_t under) {
    uint16_t inner = icon ? gfx_text_width(&font_icons, icon) : gfx_text_width(&font_small, word);
    uint16_t w = (uint16_t)(inner + 10u);
    gfx_round_rect((uint16_t)x, (uint16_t)y, w, 15, 5, D_TRACK, under);
    if (icon) {
        gfx_text((int16_t)(x + 5), (int16_t)(y + 2), &font_icons, icon, D_TEXT, D_TRACK);
    } else {
        gfx_text((int16_t)(x + 5), (int16_t)(y + 1), &font_small, word, D_TEXT, D_TRACK);
    }
    return (int16_t)(x + (int16_t)w);
}

static uint16_t ui_key_hints_width(const char *move, const char *ok, const char *back) {
    uint16_t w = (uint16_t)(gfx_text_width(&font_icons, ICON_MOVE_SM) + 10u + 5u + gfx_text_width(&font_small, move) +
                            14u + gfx_text_width(&font_icons, ICON_PLAYPAUSE_SM) + 10u + 5u +
                            gfx_text_width(&font_small, ok));
    if (back) {
        w = (uint16_t)(w + 14u + gfx_text_width(&font_small, "MENU") + 10u + 5u + gfx_text_width(&font_small, back));
    }
    return w;
}

// [arrows] move   [‖▶] ok   [MENU] back -- centred on the screen.
static void ui_draw_key_hints(uint16_t y, const char *move, const char *ok, const char *back) {
    int16_t x = (int16_t)((LCD_WIDTH - ui_key_hints_width(move, ok, back)) / 2u);
    x = ui_draw_keycap(x, (int16_t)y, ICON_MOVE_SM, 0, D_BG);
    x = gfx_text((int16_t)(x + 5), (int16_t)(y + 1), &font_small, move, D_MUTED, D_BG);
    x = ui_draw_keycap((int16_t)(x + 14), (int16_t)y, ICON_PLAYPAUSE_SM, 0, D_BG);
    x = gfx_text((int16_t)(x + 5), (int16_t)(y + 1), &font_small, ok, D_MUTED, D_BG);
    if (back) {
        x = ui_draw_keycap((int16_t)(x + 14), (int16_t)y, 0, "MENU", D_BG);
        gfx_text((int16_t)(x + 5), (int16_t)(y + 1), &font_small, back, D_MUTED, D_BG);
    }
}

enum {
    MODAL_X = 24,
    MODAL_Y = 60,
    MODAL_W = 272,
    MODAL_H = 120,
};

// A rounded dialog: icon + title, up to two lines, an optional progress bar
// and an optional "‖▶ confirm / MENU cancel" row.
// Behind a dialog or menu: a 50 % checkerboard of the background below the
// status bar keeps the context recognisable while half-covered words no longer
// read as content, and the bottom bar (key hints, softkeys) of the screen
// behind is blanked so it cannot contradict the dialog's own keys.
static void ui_dim_behind_overlay(void) {
    enum { BOTTOM_BAR_H = 30 };

    lcd_mark_dirty(0, DMM_STATUS_H, LCD_WIDTH, LCD_HEIGHT - DMM_STATUS_H); // lcd_pixel marks nothing
    for (uint16_t y = DMM_STATUS_H; y < LCD_HEIGHT - BOTTOM_BAR_H; ++y) {
        for (uint16_t x = (uint16_t)(y & 1u); x < LCD_WIDTH; x = (uint16_t)(x + 2u)) {
            lcd_pixel((int16_t)x, (int16_t)y, D_BG);
        }
    }
    lcd_rect(0, LCD_HEIGHT - BOTTOM_BAR_H, LCD_WIDTH, BOTTOM_BAR_H, D_BG);
}

static void ui_draw_modal(const char *icon, uint16_t tone, uint16_t tint,
                          const char *title, const char *line1, const char *line2,
                          int16_t progress, const char *confirm, const char *cancel) {
    enum { X = MODAL_X, Y = MODAL_Y, W = MODAL_W, H = MODAL_H };

    ui_dim_behind_overlay();
    gfx_round_rect(X - 4u, Y - 4u, W + 8u, H + 8u, 20, D_BG, D_BG);
    gfx_round_rect(X, Y, W, H, 16, tone, D_BG);
    gfx_round_rect(X + 2u, Y + 2u, W - 4u, H - 4u, 14, D_CARD, tone);

    gfx_round_rect(X + 14u, Y + 14u, 30, 30, 9, tint, D_CARD);
    gfx_text((int16_t)(X + 14 + (30 - (int16_t)gfx_text_width(&font_icons, icon)) / 2),
             (int16_t)(Y + 14 + (30 - (int16_t)gfx_text_width(&font_icons, icon)) / 2),
             &font_icons, icon, tone, tint);
    gfx_text(X + 54, Y + 20, &font_medium, title, D_TEXT, D_CARD);

    if (line1) {
        gfx_text(X + 16, Y + 54, &font_small, line1, D_SUB, D_CARD);
    }
    if (line2) {
        gfx_text(X + 16, Y + 69, &font_small, line2, D_MUTED, D_CARD);
    }
    if (progress >= 0) {
        uint16_t len = (uint16_t)((uint32_t)(progress > 100 ? 100 : progress) * (W - 32u) / 100u);
        gfx_round_rect(X + 16u, Y + 90u, W - 32u, 6, 3, D_TRACK, D_CARD);
        if (len) {
            gfx_round_rect(X + 16u, Y + 90u, len, 6, len < 6u ? 0u : 3u, tone, D_TRACK);
        }
    }
    if (confirm) {
        int16_t x = X + 16;
        x = ui_draw_keycap(x, Y + 92, ICON_PLAYPAUSE_SM, 0, D_CARD);
        x = gfx_text((int16_t)(x + 5), Y + 93, &font_small, confirm, D_SUB, D_CARD);
        if (cancel) {
            x = ui_draw_keycap((int16_t)(x + 14), Y + 92, 0, "MENU", D_CARD);
            gfx_text((int16_t)(x + 5), Y + 93, &font_small, cancel, D_SUB, D_CARD);
        }
    }
}

static void draw_scope_calibration_overlay(void) {
    int16_t right = MODAL_X + MODAL_W - 14;

    if (!scope_auto_zero_active && !scope_cal.result_ms) {
        return;
    }
    ui_draw_modal(ICON_SCOPE_MD, D_SCOPE, gfx_blend(D_SCOPE, D_CARD, 4), "Baseline calibration",
                  scope_auto_zero_active ? "Ground inputs. MENU cancels." :
                  scope_cal.failed ? "Not saved. Check input ground." : "Baseline saved.", 0,
                  scope_auto_zero_active ? (int16_t)(scope_cal.range * 100u / SETTINGS_SCOPE_RANGE_COUNT) : -1,
                  0, 0);
    if (scope_auto_zero_mask & 0x02u) {
        dmm_draw_pill(right, MODAL_Y + 53, "CH2", gfx_blend(C_CH2, D_CARD, 4), C_CH2, D_CARD, &right);
    }
    if (scope_auto_zero_mask & 0x01u) {
        dmm_draw_pill(right, MODAL_Y + 53, "CH1", gfx_blend(C_CH1, D_CARD, 4), C_CH1, D_CARD, &right);
    }
}

static void draw_fw_update_overlay(uint16_t bg) {
    fw_update_status_t status;
    char line[32];
    char bytes[11];
    uint8_t error;

    (void)bg;
    fw_update_status(&status);
    if (status.state == FW_UPDATE_STATE_IDLE ||
        (status.state == FW_UPDATE_STATE_ERROR && !ui_fw_update_error_ms)) {
        return;
    }
    error = status.state == FW_UPDATE_STATE_ERROR;
    scope_format_u32(bytes, status.bytes / 1024u);
    ui_text_copy(line, bytes, sizeof(line));
    ui_text_append(line, " KB received", sizeof(line));
    ui_draw_modal(error ? ICON_ERROR_MD : ICON_EXPORT_MD,
                  error ? D_RED : D_ACCENT, error ? D_RED_TINT : D_ACCENT_TINT,
                  "Firmware update", fw_update_status_text(&status), line, -1, 0, 0);
}

static void draw_screenshot_overlay(uint16_t bg) {
    const char *line1 = "Saving to USB drive";
    const char *line2 = 0;
    const char *icon = ICON_EXPORT_MD;
    uint16_t tone = D_ACCENT;
    uint16_t tint = D_ACCENT_TINT;

    (void)bg;
    if (!ui.screenshot_overlay_ms) {
        return;
    }
    if (ui.screenshot_state == SCREENSHOT_STATE_OK) {
        line1 = "Saved to USB drive";
        icon = ICON_OK_MD;
        tone = D_GREEN;
        tint = D_GREEN_TINT;
    } else if (ui.screenshot_state != SCREENSHOT_STATE_SAVING) {
        icon = ICON_ERROR_MD;
        tone = D_RED;
        tint = D_RED_TINT;
        line1 = "Save error";
        if (ui.screenshot_reason == SCREENSHOT_SAVE_FULL) {
            line1 = "Drive full";
            line2 = "Delete IMG files from the PC";
        } else if (ui.screenshot_reason == SCREENSHOT_SAVE_NO_SLOT) {
            line1 = "Too many files";
            line2 = "Delete IMG files from the PC";
        } else if (ui.screenshot_reason == SCREENSHOT_SAVE_BUSY) {
            line1 = "Drive busy";
            line2 = "The PC is reading it - try again";
        } else if (ui.screenshot_reason == SCREENSHOT_SAVE_NO_VOLUME) {
            line1 = "No USB drive";
        }
    }
    ui_draw_modal(icon, tone, tint, "Screenshot", line1, line2, -1, 0, 0);
}

static void draw_boot_export_overlay(void) {
    static const char *const errors[] = {
        "Saved and verified", "Storage busy - try again", "Bootloader is read-protected",
        "Invalid bootloader vectors", "Storage write error",
        "Not enough free space", "Backup verify error",
    };
    if (ui.overlay != UI_OVERLAY_SETTINGS || ui.boot_export_state == BOOT_EXPORT_UI_NONE) {
        return;
    }
    if (ui.boot_export_state == BOOT_EXPORT_UI_CONFIRM) {
        ui_draw_modal(ICON_EXPORT_MD, D_SETTINGS, D_SETTINGS_TINT, "Export bootloader",
                      "Eject the USB drive on the PC first.", "Replaces any existing backup.",
                      -1, "Export", "Cancel");
    } else if (ui.boot_export_state == BOOT_EXPORT_UI_SAVING) {
        char line[40];
        scope_format_u32(line, ui.boot_export_percent);
        ui_text_append(line, "% - reading and verifying", sizeof(line));
        ui_draw_modal(ICON_EXPORT_MD, D_SETTINGS, D_SETTINGS_TINT, "Export bootloader",
                      line, 0, ui.boot_export_percent, 0, 0);
    } else {
        uint8_t result = ui.boot_export_result;
        uint8_t error = result != BOOT_EXPORT_OK;
        ui_draw_modal(error ? ICON_ERROR_MD : ICON_OK_MD, error ? D_RED : D_GREEN, error ? D_RED_TINT : D_GREEN_TINT,
                      "Export bootloader",
                      errors[result <= BOOT_EXPORT_VERIFY_ERROR ? result : BOOT_EXPORT_STORAGE_ERROR],
                      error ? 0 : BOOTLOADER_FILE_NAME, -1, 0, 0);
    }
}

enum { RESET_HOLD_MS = 2000 };
static hold_confirm_t reset_hold;

static void draw_settings_reset_overlay(void) {
    if (ui.overlay != UI_OVERLAY_SETTINGS || !ui.reset_confirm) {
        return;
    }
    uint8_t held = hold_confirm_percent(&reset_hold, RESET_HOLD_MS);

    ui_draw_modal(ICON_RESET_MD, D_RED, D_RED_TINT, "Factory reset",
                  "All settings and calibration will be lost.", "Screenshots and captures are kept.",
                  held ? (int16_t)held : -1, held ? 0 : "Hold 2 s to reset", "Cancel");
}

// ---------------------------------------------------------------------------
// Settings page: 3x2 tiles plus a wide info card, same navigation as before.
// ---------------------------------------------------------------------------

static const char *const settings_tile_labels[] = {
    "Beep", "Display", "Start", "Sleep", "Bootloader", "Reset",
};
static const char *const settings_tile_icons[] = {
    ICON_BEEP_MD, ICON_DISPLAY_MD, ICON_START_MD, ICON_SLEEP_MD, ICON_EXPORT_MD, ICON_RESET_MD,
};

// Sentence case for the upper-case setting values: "MEDIUM" -> "Medium".
static void settings_display_value(uint8_t row, char out[16]) {
    char scratch[12];
    const char *raw;

    if (row == 2u) {
        static const char *const starts[] = {"Menu", "Multimeter", "Scope", "Generator"};
        const char *label = startup_label();
        for (uint8_t i = 0; i < 4u; ++i) {
            if (ui_text_equal(label, startup_labels[i])) {
                ui_text_copy(out, starts[i], 16);
                return;
            }
        }
    }
    if (row == SETTINGS_BOOT_EXPORT_ROW) {
        ui_text_copy(out, "Export", 16);
        return;
    }
    if (row == SETTINGS_ROW_RESET) {
        ui_text_copy(out, "Factory", 16);
        return;
    }
    raw = settings_value_text(row, scratch);
    ui_text_copy(out, raw, 16);
    for (uint8_t i = 1; out[i]; ++i) {
        if (out[i] >= 'A' && out[i] <= 'Z') {
            out[i] = (char)(out[i] + 32);
        }
    }
}

static void draw_settings_tile(uint8_t row, uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
    char value[16];
    uint8_t selected = ui.settings_row == row;
    uint8_t danger = row == SETTINGS_ROW_RESET;
    uint16_t accent = danger ? D_RED : D_SETTINGS;
    uint16_t tint = danger ? D_RED_TINT : D_SETTINGS_TINT;
    uint16_t bg = selected ? RGB565(30, 37, 48) : D_CARD;

    if (selected) {
        gfx_round_rect(x, y, w, h, 12, accent, D_BG);
        gfx_round_rect((uint16_t)(x + 2u), (uint16_t)(y + 2u), (uint16_t)(w - 4u), (uint16_t)(h - 4u), 10, bg, accent);
    } else {
        gfx_round_rect(x, y, w, h, 12, bg, D_BG);
    }
    gfx_round_rect((uint16_t)(x + 9u), (uint16_t)(y + 9u), 24, 24, 7, selected ? accent : tint, bg);
    gfx_text((int16_t)(x + 13u), (int16_t)(y + 13u), &font_icons, settings_tile_icons[row],
             selected ? D_BG : accent, selected ? accent : tint);
    gfx_text((int16_t)(x + 39u), (int16_t)(y + 14u), &font_small, settings_tile_labels[row], D_MUTED, bg);

    settings_display_value(row, value);
    gfx_text((int16_t)(x + 10u), (int16_t)(y + 35u), &font_medium, value, selected ? accent : D_TEXT, bg);

    // Level rows get a step meter beside the value: one bar per level above
    // the lowest setting for beep (OFF has none), one per setting for
    // brightness (DIM is already one step of light).
    if (row == 0u || row == 1u) {
        uint8_t bars = row == 0u ? (uint8_t)(SETTINGS_LEVEL_COUNT - 1u) : (uint8_t)SETTINGS_LEVEL_COUNT;
        uint8_t level = row == 0u ? ui_settings.beep_level : (uint8_t)(ui_settings.brightness_level + 1u);
        for (uint8_t i = 0; i < bars; ++i) {
            uint16_t bx = (uint16_t)(x + w - 12u - (uint16_t)(bars - 1u - i) * 6u - 4u);
            uint16_t bh = (uint16_t)(4u + i * 2u);
            gfx_round_rect(bx, (uint16_t)(y + 48u - bh), 4, bh, 1, i < level ? accent : D_TRACK, bg);
        }
    }
}

// Firmware with its hardware revision on the left; battery voltage and free USB
// space as two label-over-value columns on the right. The voltage is there to
// check the battery reading (a full Li-ion cell reads about 4.20 V).
static void draw_settings_info(uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
    char storage[20];
    char volts[12];
    uint16_t tw;
    int16_t right = (int16_t)(x + w - 12u);
    int16_t tx;

    gfx_round_rect(x, y, w, h, 12, D_CARD, D_BG);
    gfx_round_rect((uint16_t)(x + 9u), (uint16_t)(y + (h - 24u) / 2u), 24, 24, 7, D_TRACK, D_CARD);
    gfx_text((int16_t)(x + 13u), (int16_t)(y + (h - 24u) / 2u + 4u), &font_icons, ICON_INFO_MD, D_SUB, D_TRACK);
    tx = gfx_text((int16_t)(x + 42u), (int16_t)(y + 8u), &font_small, "Firmware", D_MUTED, D_CARD);
    {
        int16_t left;
        uint16_t pw = (uint16_t)(gfx_text_width(&font_small, hardware_revision_text()) + 12u);
        dmm_draw_pill((int16_t)(tx + 6 + (int16_t)pw), (uint16_t)(y + 7u), hardware_revision_text(),
                      D_SETTINGS_TINT, D_SETTINGS, D_CARD, &left);
    }
    gfx_text((int16_t)(x + 42u), (int16_t)(y + 21u), &font_medium, FIRMWARE_VERSION_TEXT, D_TEXT, D_CARD);

    const char *right_label = "USB drive";
    if (!ui.storage_known || !ui.storage_total_kb) {
        ui_text_copy(storage, "Storage --", sizeof(storage));
    } else {
        char number[12];
        scope_format_u32(number, ui.storage_free_kb / 1024u);
        ui_text_copy(storage, number, sizeof(storage));
        ui_text_append(storage, ".", sizeof(storage));
        scope_format_u32(number, ((ui.storage_free_kb % 1024u) * 10u) / 1024u);
        ui_text_append(storage, number, sizeof(storage));
        ui_text_append(storage, " MB free", sizeof(storage));
    }
    gfx_text_right(right, (int16_t)(y + 21u), &font_small, storage, D_SUB, D_CARD);
    gfx_text_right(right, (int16_t)(y + 8u), &font_small, right_label, D_MUTED, D_CARD);

    format_millivolts(battery_millivolts(), volts);
    tw = gfx_text_width(&font_small, storage);
    if (tw < gfx_text_width(&font_small, right_label)) tw = gfx_text_width(&font_small, right_label);
    right = (int16_t)(right - (int16_t)tw - 12);
    gfx_text_right(right, (int16_t)(y + 21u), &font_small, volts, D_SUB, D_CARD);
    gfx_text_right(right, (int16_t)(y + 8u), &font_small, "Battery", D_MUTED, D_CARD);
}

static void draw_settings_menu(void) {
    lcd_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, D_BG);
    ui_draw_status_bar("Settings", D_SETTINGS);
    for (uint8_t row = 0; row < SETTINGS_ROW_INFO; ++row) {
        uint8_t col = (uint8_t)(row % SETTINGS_GRID_COLUMNS);
        uint8_t line = (uint8_t)(row / SETTINGS_GRID_COLUMNS);
        draw_settings_tile(row, (uint16_t)(8u + col * 103u), (uint16_t)(28u + line * 60u), 98, 54);
    }
    draw_settings_info(8, 148, 304, 50);
    ui_draw_key_hints(214, "move",
                      ui.settings_row >= SETTINGS_BOOT_EXPORT_ROW ? "open" : "change", "back");
}

typedef enum {
    UI_RENDER_FULL,
    UI_RENDER_MODE_CONTENT,
    UI_RENDER_LOCAL_CHANGE,
    UI_RENDER_DMM_READING,
    UI_RENDER_BATTERY,
    UI_RENDER_SCOPE_FRAME,
    UI_RENDER_GEN_PARAMS,
    UI_RENDER_GEN_PREVIEW_PARAMS,
} ui_render_job_t;

static ui_render_job_t current_render_job;

// The renderer only pushes to the glass the rectangles something drew
// into, which is what keeps it fast. The cost is that a screen drawing
// less than the one before it leaves the difference behind: switching
// modes could show the scope's title over the multimeter's reading over
// the scope's bottom bar, all at once. These two say when a full render
// is a different screen from the last one and so has to start from a
// clean background.
static uint8_t last_full_scene_key = 0xFF;
static uint8_t full_scene_clear;

static uint8_t full_scene_key(void) {
    // The overlays paint their own background over everything, so they
    // need no clear of their own -- but they do make the next mode screen
    // need one, which is why they take a key at all.
    if (ui.overlay != UI_OVERLAY_NONE) {
        return (uint8_t)(0x80u | (uint8_t)ui.overlay);
    }
    return (uint8_t)(((uint8_t)ui.mode << 1) | (ui.chrome_visible ? 1u : 0u));
}

// Every tool draws its own full-screen view; the old header-and-tabs
// layout only ever showed behind the menu and has been retired.
static void ui_draw_mode_screen(void) {
    if (ui.mode == UI_MODE_SCOPE) {
        draw_scope_immersive();
    } else if (ui.mode == UI_MODE_GEN) {
        draw_generator_immersive();
    } else {
        draw_dmm(&dmm_readouts[dmm_painted_slot]);
    }
}

static void ui_draw_full_scene(void) {
    if (full_scene_clear) {
        lcd_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, C_BG);
    }
    ui_draw_mode_screen();
}

static void ui_draw_mode_content_scene(void) {
    ui_draw_mode_screen();
}

static void ui_draw_local_change_scene(void) {
    if (ui.mode != UI_MODE_DMM) {
        ui_draw_mode_content_scene();
        return;
    }

    draw_dmm_immersive_panel(&dmm_readouts[dmm_painted_slot]);
    draw_dmm_softkeys();
}

static uint8_t dmm_prepare_render(ui_render_job_t job) {
    dmm_damage = 0;
    if (ui.mode != UI_MODE_DMM || ui.overlay != UI_OVERLAY_NONE) {
        dmm_painted_valid = 0;
        return 1;
    }
    if (job == UI_RENDER_BATTERY) return 1; // Only the status bar changes.

    uint8_t slot = dmm_painted_slot ^ 1u;
    dmm_readout_t *next = &dmm_readouts[slot];
    const dmm_readout_t *prev = &dmm_readouts[dmm_painted_slot];
    dmm_make_readout(next);
    if (job == UI_RENDER_DMM_READING && dmm_painted_valid && next->mode == prev->mode) {
        if (next->mode == DMM_MODE_LIVE) {
            if (next->live == prev->live) return 0;
        } else if (next->flags == prev->flags) {
            uint8_t warning = next->warning != prev->warning;
            uint8_t continuity = next->closed != prev->closed;
            uint8_t unit = !ui_text_equal(next->unit, prev->unit);
            if (warning || continuity || !ui_text_equal(next->title, prev->title)) dmm_damage |= DMM_DRAW_HEADER;
            if (warning || continuity || unit || !ui_text_equal(next->value, prev->value)) dmm_damage |= DMM_DRAW_VALUE;
            if (!dmm_is_temperature(next->mode) &&
                (warning || unit || next->bar.scale != prev->bar.scale ||
                 next->bar.length != prev->bar.length || next->bar.negative != prev->bar.negative)) {
                dmm_damage |= DMM_DRAW_BAR;
            }
            for (uint8_t i = 0; i < 3u; ++i) {
                if (ui_text_equal(next->stats[i], prev->stats[i])) continue;
                if (gfx_text_width(&font_medium, next->stats[i]) >= DMM_STAT_WIDTH - 9u ||
                    gfx_text_width(&font_medium, prev->stats[i]) >= DMM_STAT_WIDTH - 9u) {
                    dmm_damage = 0; // A long number can extend past its card.
                    dmm_painted_slot = slot;
                    return 1;
                }
                dmm_damage |= DMM_DRAW_STAT << i;
            }
            if (!dmm_damage) return 0;
        }
    }
    dmm_painted_slot = slot;
    dmm_painted_valid = 1;
    return 1;
}

static void dmm_redraw_card(void *ctx) {
    lcd_rect(0, DMM_CARD_Y, LCD_WIDTH, DMM_CARD_H, D_BG);
    dmm_draw_reading_card(&dmm_readouts[dmm_painted_slot], *(const uint8_t *)ctx);
}

static void dmm_redraw_stat(void *ctx) {
    uint8_t i = *(const uint8_t *)ctx;
    dmm_draw_stat(i, dmm_readouts[dmm_painted_slot].stats[i]);
}

static void ui_draw_dmm_reading_scene(void) {
    if (ui.mode != UI_MODE_DMM) {
        ui_draw_mode_content_scene();
        return;
    }

    if (!dmm_damage) {
        draw_dmm_immersive_panel(&dmm_readouts[dmm_painted_slot]);
        return;
    }

    // Each band is clipped to its own rows so rounded corners and old text
    // are restored without sending any of the unchanged pixels elsewhere.
    static const uint8_t y[] = {DMM_CARD_Y, DMM_VALUE_Y, DMM_BAR_Y - 3u, DMM_CARD_Y + DMM_CARD_H};
    for (uint8_t i = 0; i < 3u; ++i) {
        uint8_t part = DMM_DRAW_HEADER << i;
        if (dmm_damage & part) lcd_region(0, y[i], LCD_WIDTH - 1u, y[i + 1u] - 1u, dmm_redraw_card, &part);
        if (dmm_damage & (DMM_DRAW_STAT << i)) {
            uint16_t x = DMM_X + i * DMM_STAT_STEP;
            lcd_region(x, DMM_STATS_Y, x + DMM_STAT_WIDTH - 1u, DMM_STATS_Y + DMM_STATS_H - 1u,
                       dmm_redraw_stat, &i);
        }
    }
}

static void ui_draw_battery_status_scene(void) {
    if (ui.overlay == UI_OVERLAY_MODE_MENU) {
        ui_draw_status_bar("Menu", D_TEXT);
    } else if (ui.overlay == UI_OVERLAY_SETTINGS) {
        ui_draw_status_bar("Settings", D_SETTINGS);
    } else if (ui.mode == UI_MODE_DMM && ui.overlay == UI_OVERLAY_NONE) {
        dmm_draw_status_bar();
    } else if (ui.mode == UI_MODE_SCOPE) {
        ui_draw_status_bar(scope_title(), D_SCOPE);
    } else {
        ui_draw_status_bar("Signal Generator", D_GEN);
    }
}

static void ui_draw_scope_frame_scene(void) {
    if (ui.mode != UI_MODE_SCOPE) {
        ui_draw_mode_content_scene();
    } else {
        draw_scope_immersive();
    }
}

static void ui_draw_gen_params_scene(void) {
    if (ui.mode != UI_MODE_GEN) {
        ui_draw_local_change_scene();
        return;
    }
    draw_gen_param_row(GEN_PARAM_ROW_X, (uint16_t)(Y_SOFT + 4u));
}

static void ui_draw_gen_preview_params_scene(void) {
    if (ui.mode != UI_MODE_GEN) {
        ui_draw_local_change_scene();
        return;
    }
    draw_gen_cards();
    draw_gen_param_row(GEN_PARAM_ROW_X, (uint16_t)(Y_SOFT + 4u));
}

static void ui_render_dispatch(void *ctx) {
    (void)ctx;
    if (ui.overlay == UI_OVERLAY_MODE_MENU) {
        draw_mode_menu();
        draw_fw_update_overlay(C_BG);
        draw_screenshot_overlay(C_BG);
        return;
    }
    if (ui.overlay == UI_OVERLAY_SETTINGS) {
        draw_settings_menu();
        draw_fw_update_overlay(C_BG);
        draw_screenshot_overlay(C_BG);
        draw_boot_export_overlay();
        draw_settings_reset_overlay();
        return;
    }
    if (current_render_job == UI_RENDER_MODE_CONTENT) {
        ui_draw_mode_content_scene();
    } else if (current_render_job == UI_RENDER_LOCAL_CHANGE) {
        ui_draw_local_change_scene();
    } else if (current_render_job == UI_RENDER_DMM_READING) {
        ui_draw_dmm_reading_scene();
    } else if (current_render_job == UI_RENDER_BATTERY) {
        ui_draw_battery_status_scene();
    } else if (current_render_job == UI_RENDER_SCOPE_FRAME) {
        ui_draw_scope_frame_scene();
    } else if (current_render_job == UI_RENDER_GEN_PARAMS) {
        ui_draw_gen_params_scene();
    } else if (current_render_job == UI_RENDER_GEN_PREVIEW_PARAMS) {
        ui_draw_gen_preview_params_scene();
    } else {
        ui_draw_full_scene();
    }
    draw_scope_calibration_overlay();
    if (softkeys_visible()) {
        draw_softkeys();
    }
    draw_fw_update_overlay((!ui.chrome_visible && ui.mode == UI_MODE_SCOPE) ? RGB565(4, 8, 11) : C_BG);
    draw_screenshot_overlay((!ui.chrome_visible && ui.mode == UI_MODE_SCOPE) ? RGB565(4, 8, 11) : C_BG);
}

static void scope_draw_plot(void *ctx) {
    (void)ctx;
    lcd_rect(scope_damage.x0, scope_damage.y0, scope_damage.x1 - scope_damage.x0 + 1,
             scope_damage.y1 - scope_damage.y0 + 1, D_BG);
    draw_scope_immersive();
}

static void scope_draw_damage(void *ctx) {
    (void)ctx;
    if (scope_damage.x0 <= scope_damage.x1)
        lcd_region(scope_damage.x0, scope_damage.y0, scope_damage.x1, scope_damage.y1, scope_draw_plot, 0);
}

static uint8_t scope_can_reuse_scene(void) {
    if (SCOPE_UI_SAFE_STUB || ui.mode != UI_MODE_SCOPE ||
        !scope_frame_valid || !ui.running || ui.chrome_visible || ui.overlay != UI_OVERLAY_NONE ||
        ui.softkeys_ms || scope_any_menu_open() || ui_math_menu_visible || scope_fft_src ||
        scope_math_mode || scope_auto_channel_mask || scope_auto_time_active ||
        scope_auto_zero_active || scope_cal.result_ms || ui.screenshot_overlay_ms) return 0;
    fw_update_status_t status;
    fw_update_status(&status);
    return status.state == FW_UPDATE_STATE_IDLE ||
           (status.state == FW_UPDATE_STATE_ERROR && !ui_fw_update_error_ms);
}

static void ui_render_job(ui_render_job_t job) {
    if (!dmm_prepare_render(job)) return;
    uint32_t start = load_counter_read();
    current_render_job = job;
    if (ui.mode == UI_MODE_SCOPE && ui.overlay == UI_OVERLAY_NONE && job != UI_RENDER_BATTERY) {
        scope_prepare_fft();
        scope_refresh_readouts();
    }
    // Decided before the render and held for its duration: lcd_render()
    // runs the callback twice, once to collect the rectangles and once to
    // fill them, and the two passes have to agree on what they are drawing.
    full_scene_clear = 0;
    if (job == UI_RENDER_FULL) {
        uint8_t key = full_scene_key();
        if (key != last_full_scene_key) {
            full_scene_clear = 1;
            last_full_scene_key = key;
        }
    }
    if (job == UI_RENDER_SCOPE_FRAME && scope_can_reuse_scene()) {
        if (scope_slow_roll_active()) {
            scope_painted.yt_valid = 0;
            roll_prepare_damage();
        } else if (ui.scope_display == SCOPE_DISPLAY_YT && !ui.scope_afterglow) {
            scope_painted.valid = 0;
            scope_yt_prepare_damage();
        } else {
            scope_painted.valid = scope_painted.yt_valid = 0;
        }
    } else if (job != UI_RENDER_BATTERY) {
        scope_painted.valid = scope_painted.yt_valid = 0;
    }
    uint8_t defer = !SCOPE_UI_SAFE_STUB && ui.mode == UI_MODE_SCOPE && ui.running &&
                    ui.scope_display == SCOPE_DISPLAY_YT &&
                    ui.overlay == UI_OVERLAY_NONE && !scope_auto_zero_active && !bode_is_sweeping &&
                    (scope_live_ring() || scope_lcd_between_captures(scope_timebase_unit_ns_value())) &&
                    scope_hw_enabled() && scope_hw_ready();
    lcd_defer_panel(defer);
#if LEGACY_RING_TRIGGER
    // No READY may arrive in NORM/SINGLE. A requested UI edit can rearm an
    // unfinished capture, but background paint must never interrupt a one-shot.
    uint8_t edit_gap = defer && scope_ring_use_edge() &&
        (job == UI_RENDER_LOCAL_CHANGE || job == UI_RENDER_MODE_CONTENT || job == UI_RENDER_FULL);
    uint8_t restart = edit_gap && scope_hw_ring_hold_unfinished();
#endif
    lcd_render(scope_partial ? scope_draw_damage : ui_render_dispatch, 0);
    if (job != UI_RENDER_BATTERY) scope_paint_pending = 0;
#if LEGACY_RING_TRIGGER
    if (edit_gap) lcd_flush_pending();
    if (restart) scope_hw_arm();
#endif
    ui_last_render_ticks = load_counter_elapsed(start, load_counter_read());
    if (!scope_partial && (job == UI_RENDER_FULL || job == UI_RENDER_BATTERY ||
        (!ui.chrome_visible && (job == UI_RENDER_MODE_CONTENT || job == UI_RENDER_SCOPE_FRAME)))) {
        battery_snapshot_store();
    }
    scope_partial = 0;
}

static void ui_render(void) {
    ui_render_job(UI_RENDER_FULL);
}

static void ui_render_mode_content(void) {
    ui_render_job(UI_RENDER_MODE_CONTENT);
}

static void ui_render_local_change(void) {
    ui_render_job(UI_RENDER_LOCAL_CHANGE);
}

static void ui_render_dmm_reading(void) {
    ui_render_job(UI_RENDER_DMM_READING);
}

static void ui_redraw_battery_status(void) {
    ui_render_job(UI_RENDER_BATTERY);
}

static void ui_render_scope_frame(void) {
    ui_render_job(UI_RENDER_SCOPE_FRAME);
}

static void ui_render_gen_params(void) {
    ui_render_job(UI_RENDER_GEN_PARAMS);
}

static void ui_render_gen_preview_params(void) {
    ui_render_job(UI_RENDER_GEN_PREVIEW_PARAMS);
}

// Leaving the multimeter: gen_stop() silenced the generator on the way in,
// but the user never asked for that. Restore the output so it does not stay
// off without any indication. The stock firmware keeps it running throughout.
static void gen_resume_after_dmm(ui_mode_t old_mode) {
    if (old_mode != UI_MODE_DMM || !gen_user_enabled || gen_running) {
        return;
    }
    gen_running = 1;
    gen_apply();
}

static void ui_switch_mode(ui_mode_t mode) {
    ui_mode_t old_mode = ui.mode;

    if (ui.mode != mode) {
        dmm_stats_reset();
    }
    if (old_mode == UI_MODE_GEN && mode != UI_MODE_GEN) {
        gen_running = ui.running ? 1u : 0u;
        gen_user_enabled = gen_running;
        if (gen_running || gen_output_applied || gen_deferred_apply) {
            gen_apply();
        } else {
            gen_deferred_apply = 0;
            gen_deferred_apply_ms = 0;
        }
    }
    if (old_mode == UI_MODE_SCOPE && mode != UI_MODE_SCOPE) {
        scope_hw_slow_stop();
        if (scope_fft_src == 4u) {
            bode_shutdown(0);
        }
    }
    if (mode != UI_MODE_DMM) {
        dmm_live_wire_alert = 0;
        dmm_pause();
        dmm_hw4_set_mode_gate(0);
    }
        if (mode == UI_MODE_SCOPE) {
        usb_cdc_send_bytes((const uint8_t *)"$MODE,SCOPE\r\n", 13);
    } else if (mode == UI_MODE_DMM) {
        usb_cdc_send_bytes((const uint8_t *)"$MODE,DMM\r\n", 11);
    } else if (mode == UI_MODE_GEN) {
        usb_cdc_send_bytes((const uint8_t *)"$MODE,GEN\r\n", 11);
    }
    ui.mode = mode;
    ui.overlay = UI_OVERLAY_NONE;
    ui.chrome_visible = 0;
    ui.idle_ms = 0;
    ui.softkeys_ms = 0;
    ui.scope_move_menu_ms = 0;
    scope_clear_menus();
    ui.scope_measure_menu_sel = SCOPE_MEASURE_MENU_VALUE;
    ui.scope_cursor_menu_sel = SCOPE_CURSOR_MENU_MODE;
    if (mode == UI_MODE_SCOPE) {
        ui.scope_param = SCOPE_PARAM_POSITION;
        scope_auto_cancel();
        scope_sanitize_state();
        gen_resume_after_dmm(old_mode);
        ui.running = 1;
        ui.scope_ms = 0;
        scope_frame_valid = 0;
#if !SCOPE_UI_SAFE_STUB
        scope_apply_settings();
        if (scope_fft_src == 4u) {
            bode_begin_sweep();
        }
#else
        scope_trace_cache[0].valid = 0;
        scope_trace_cache[1].valid = 0;
#endif
    } else if (mode == UI_MODE_GEN) {
        gen_resume_after_dmm(old_mode);
        ui.running = gen_running;
        gen_freq_edit_pos = 0;
        gen_prepare_state();
        gen_deferred_apply = 0;
        gen_deferred_apply_ms = 0;
    } else {
        ui.dmm_mode = DMM_MODE_AUTO;
        ui.auto_range = 1;
        dmm_hold_active = 0;
        dmm_rel_active = 0;
        dmm_stats_reset();
        if (old_mode == UI_MODE_DMM) {
            dmm_set_mode(DMM_MODE_AUTO);
        } else {
            gen_stop();
            dmm_reenter(DMM_MODE_AUTO);
        }
        ui_settings.dmm_mode = DMM_MODE_AUTO;
    }
    ui_settings.last_screen = (uint8_t)mode;
    settings_note(&ui_settings);
}

void ui_init(void) {
    settings_state_t saved;
    ui_mode_t start_mode = UI_MODE_DMM;
    uint8_t start_in_menu;

    battery_update();
    (void)settings_load(&saved);
    ui_settings_copy(&ui_settings, &saved);
#if HW_TARGET_HW40
    scope_load_gain_scale();
#endif

    start_in_menu = ui_settings.startup_screen == SETTINGS_START_MENU ? 1u : 0u;

    if (ui_settings.startup_screen == SETTINGS_START_SCOPE) {
        start_mode = UI_MODE_SCOPE;
    } else if (ui_settings.startup_screen == SETTINGS_START_GEN) {
        start_mode = UI_MODE_GEN;
    }

    ui.gen_duty_percent = GEN_DEFAULT_DUTY_PERCENT;
    ui.gen_amp_tenths_v = GEN_DEFAULT_AMP_TENTHS;
    ui.gen_freq_hz = GEN_DEFAULT_FREQ_HZ;
    gen_freq_edit_pos = 0;

    ui.mode = UI_MODE_DMM;
    ui.overlay = UI_OVERLAY_NONE;
    ui.chrome_visible = 1;
    ui.sleep_ms = 0;
    ui.sleep_due = 0;
    ui.scope_timebase = SCOPE_TIMEBASE_DEFAULT;
    ui.scope_vdiv = 3;
    scope_ch_enabled[0] = 1;
    scope_ch_enabled[1] = 1;
    scope_probe_x10[0] = 0;
    scope_probe_x10[1] = 0;
    scope_vdiv_ch[0] = 3;
    scope_vdiv_ch[1] = 3;
    scope_coupling_dc[0] = 1;
    scope_coupling_dc[1] = 1;
    scope_zero_offset[0] = 0;
    scope_zero_offset[1] = 0;
    scope_auto_zero_active = 0;
    scope_auto_zero_mask = 0;
    scope_cal.result_ms = 0;
    scope_auto_cancel();
    ui.scope_display = SCOPE_DISPLAY_YT;
    ui.scope_cursor_mode = SCOPE_CURSOR_OFF;
    ui.scope_cursor_sel = 0;
    ui.scope_param = SCOPE_PARAM_POSITION;
    scope_clear_menus();
    ui.scope_measure_menu_sel = SCOPE_MEASURE_MENU_VALUE;
    ui.scope_cursor_menu_sel = SCOPE_CURSOR_MENU_MODE;
    ui.scope_move_menu_ms = 0;
    ui.scope_trigger_source = 1;
    ui.scope_trigger_mode = SCOPE_TRIGGER_AUTO;
    ui.scope_trigger_edge = 0;
    ui.scope_trigger_level = 128;
    scope_measure_param = SCOPE_MEASURE_VPP;
    scope_measure_gate = MEAS_RECORD;
    scope_measure_mask[0] = scope_measure_bit(SCOPE_MEASURE_VPP);
    scope_measure_mask[1] = scope_measure_bit(SCOPE_MEASURE_VPP);
    scope_measure_visible = 1;
    scope_ch_pos[0] = 0;
    scope_ch_pos[1] = 0;
    scope_h_pos = 0;
    scope_h_value_pos = 0;
    scope_h_value_timebase = scope_safe_timebase();
    scope_cursor_x[0] = 80;
    scope_cursor_x[1] = 176;
    scope_cursor_y[0] = 86;
    scope_cursor_y[1] = 170;
    for (uint8_t i = 0; i < 2u; ++i) {
        scope_cursor_store_time_from_raw(i);
        scope_cursor_store_level_from_raw(i);
    }
    ui_apply_saved_runtime_settings();
    scope_math_mode = ui_settings.scope_math_mode;
    scope_math_op = ui_settings.scope_math_op;
    scope_fft_src = ui_settings.scope_fft_src;
    scope_math_selected = ui_settings.scope_math_selected;
    scope_fft_window = ui_settings.scope_fft_window;
    scope_fft_display = ui_settings.scope_fft_display;
    scope_hide_traces = ui_settings.scope_hide_traces;
    bode_start_hz = ui_settings.bode_start_hz;
    bode_stop_hz = ui_settings.bode_stop_hz;
    // Bode units are not stored; pick the smallest unit that fits.
    freq_sync_display_unit(&bode_start_unit, bode_start_hz);
    freq_sync_display_unit(&bode_stop_unit, bode_stop_hz);
    bode_steps = bode_clamp_steps(ui_settings.bode_steps);
    ui.dmm_mode = dmm_sanitize_mode(ui_settings.dmm_mode);
    if (start_mode == UI_MODE_DMM) {
        ui.dmm_mode = DMM_MODE_AUTO;
    }
    ui.auto_range = ui.dmm_mode == DMM_MODE_AUTO ? 1u : 0u;
    ui_settings.dmm_mode = dmm_wire_mode_for_ui(ui.dmm_mode);
    board_buzzer_set_volume(beep_level_percent[ui_settings.beep_level]);
    board_backlight_set_level(brightness_level_percent[ui_settings.brightness_level]);
    dmm_set_mode(dmm_wire_mode_for_ui(ui.dmm_mode));
    dmm_stats_reset();
    ui_switch_mode(start_mode);
    if (start_in_menu) {
        dmm_pause_for_menu_overlay();
        ui.overlay = UI_OVERLAY_MODE_MENU;
        ui.menu_index = (uint8_t)start_mode;
        if (ui.menu_index >= 4u) {
            ui.menu_index = 0;
        }
        ui.chrome_visible = 1;
    }
    battery_snapshot_store();
    ui_render();
}

static void cycle_u8(uint8_t *value, uint8_t count, int8_t dir) {
    if (dir > 0) {
        *value = (uint8_t)((*value + 1u) % count);
    } else {
        *value = *value == 0 ? (uint8_t)(count - 1u) : (uint8_t)(*value - 1u);
    }
}

static uint8_t scope_any_menu_open(void) {
    return (uint8_t)(ui.scope_move_mode || ui.scope_channel_menu || ui.scope_trigger_menu ||
                     ui.scope_measure_menu || ui.scope_cursor_menu);
}

static uint8_t scope_softkey_menu_open(void) {
    return (uint8_t)(ui.scope_channel_menu || ui.scope_trigger_menu ||
                     ui.scope_measure_menu || ui.scope_cursor_menu);
}

static void scope_clear_menus(void) {
    ui.scope_channel_menu = 0;
    ui.scope_trigger_menu = 0;
    ui.scope_measure_menu = 0;
    ui.scope_cursor_menu = 0;
    ui.scope_move_mode = 0;
}

static void gen_step_param(int8_t dir) {
    do {
        cycle_u8(&ui.gen_param, GEN_PARAM_COUNT, dir);
    } while (!gen_param_available(ui.gen_param));
    gen_freq_edit_pos = 0;
}

static void gen_select_param(uint8_t param) {
    if (param < GEN_PARAM_COUNT && gen_param_available(param)) {
        ui.gen_param = param;
    }
    gen_freq_edit_pos = 0;
}

static uint8_t gen_param_edit_last_pos(uint8_t param) {
    if (ui.gen_wave == SIGGEN_WAVE_ARBITRARY) {
        return 0;
    }
    if (param == GEN_PARAM_FREQ) {
        return GEN_FREQ_EDIT_DIGITS - 1u;
    }
    if (param == GEN_PARAM_DUTY) {
        return (uint8_t)(GEN_DUTY_EDIT_DIGITS - 1u);
    }
    if (param == GEN_PARAM_AMP) {
        return (uint8_t)(GEN_AMP_EDIT_DIGITS - 1u);
    }
    return 0;
}

static uint8_t gen_param_has_editor(uint8_t param) {
    if (ui.gen_wave == SIGGEN_WAVE_ARBITRARY) {
        return 0;
    }
    return param == GEN_PARAM_FREQ || param == GEN_PARAM_DUTY || param == GEN_PARAM_AMP;
}

static void gen_advance_editor_or_param(int8_t dir) {
    uint8_t last = gen_param_edit_last_pos(ui.gen_param);

    if (!gen_param_has_editor(ui.gen_param)) {
        gen_step_param(dir);
    } else if (dir > 0) {
        if (gen_freq_edit_pos < last) {
            ++gen_freq_edit_pos;
        } else {
            gen_step_param(1);
        }
    } else {
        if (gen_freq_edit_pos > 0u) {
            --gen_freq_edit_pos;
        } else {
            gen_step_param(-1);
        }
    }
}

static void gen_select_or_advance_param(uint8_t param) {
    if (ui.gen_param == param && gen_param_has_editor(param)) {
        gen_advance_editor_or_param(1);
    } else {
        gen_select_param(param);
    }
}

static void gen_adjust_frequency(int8_t dir) {
    static const int32_t place_hz[GEN_FREQ_EDIT_DIGITS] = {1000000, 100000, 10000, 1000, 100, 10, 1};
    uint8_t pos = gen_freq_edit_pos < GEN_FREQ_EDIT_DIGITS ? gen_freq_edit_pos : GEN_FREQ_EDIT_DIGITS - 1u;
    int32_t hz = (int32_t)ui.gen_freq_hz + (dir > 0 ? place_hz[pos] : -place_hz[pos]);
    if (hz < (int32_t)GEN_MIN_FREQ_HZ) hz = GEN_MIN_FREQ_HZ;
    if (hz > (int32_t)GEN_MAX_FREQ_HZ) hz = GEN_MAX_FREQ_HZ;
    ui.gen_freq_hz = (uint32_t)hz;
}

static void gen_adjust_duty(int8_t dir) {
    static const uint8_t place_values[GEN_DUTY_EDIT_DIGITS] = {100u, 10u, 1u};
    int16_t value = ui.gen_duty_percent;
    uint8_t pos = gen_freq_edit_pos >= GEN_DUTY_EDIT_DIGITS ? (GEN_DUTY_EDIT_DIGITS - 1u) : gen_freq_edit_pos;

    if (dir > 0) {
        value = (int16_t)(value + place_values[pos]);
    } else {
        value = (int16_t)(value - place_values[pos]);
    }
    if (value < 1) {
        value = 1;
    } else if (value > 100) {
        value = 100;
    }
    ui.gen_duty_percent = (uint8_t)value;
}

static void gen_adjust_amp(int8_t dir) {
    static const uint8_t place_values[GEN_AMP_EDIT_DIGITS] = {10u, 1u};
    int16_t value = ui.gen_amp_tenths_v;
    uint8_t pos = gen_freq_edit_pos >= GEN_AMP_EDIT_DIGITS ? (GEN_AMP_EDIT_DIGITS - 1u) : gen_freq_edit_pos;

    if (dir > 0) {
        value = (int16_t)(value + place_values[pos]);
    } else {
        value = (int16_t)(value - place_values[pos]);
    }
    if (value < 1) {
        value = 1;
    } else if (value > 33) {
        value = 33;
    }
    ui.gen_amp_tenths_v = (uint8_t)value;
}

static void softkeys_flash_for(uint16_t ms) {
    if (!ui.chrome_visible) {
        ui.softkeys_ms = ms;
    }
}

static void softkeys_flash(void) {
    softkeys_flash_for(SOFTKEY_FLASH_MS);
}

// Set from the USB command handler, acted on in ui_tick(). The handler
// already runs in the main loop, but it runs *inside* usb_msc_poll(), and
// a capture re-enters usb_msc to take the storage and walk the FAT. Doing
// that from within the poll would nest the storage state machine inside
// itself; ui_tick() is the next moment where nothing else holds it.
static uint8_t screenshot_requested;

// Same reasoning for injected key events: ui_handle_keys() can reach the
// capture too, by way of a long press on SAVE.
static uint32_t keys_injected;

static void capture_screenshot_now(void) {
    ui.screenshot_state = SCREENSHOT_STATE_SAVING;
    ui.screenshot_overlay_ms = SCREENSHOT_OVERLAY_MS;
    draw_screenshot_overlay(C_BG);

    screenshot_save_t saved = usb_msc_save_screenshot();

    ui.screenshot_reason = (uint8_t)saved;
    ui.screenshot_state = saved == SCREENSHOT_SAVE_OK ? SCREENSHOT_STATE_OK : SCREENSHOT_STATE_ERROR;
    ui.screenshot_overlay_ms = SCREENSHOT_OVERLAY_MS;
    // The drive just changed. The settings page caches what it last read,
    // so re-read it now rather than leave it showing "--" until the page
    // is closed and opened again.
    ui.storage_known = 0;
    if (ui.overlay == UI_OVERLAY_SETTINGS) {
        settings_refresh_storage();
    }
    ui_render();

    // A host that asked for the capture has no other way of knowing the file
    // was written: the drive is not mounted while the device owns it.
    if (usb_cdc_is_configured()) {
        // The reason is appended after ERR rather than replacing it, so a
        // host that only looks for "$SHOT,ERR" keeps working.
        if (saved == SCREENSHOT_SAVE_OK) {
            usb_cdc_send_bytes((const uint8_t *)"$SHOT,OK\r\n", 10);
        } else if (saved == SCREENSHOT_SAVE_FULL) {
            usb_cdc_send_bytes((const uint8_t *)"$SHOT,ERR,FULL\r\n", 16);
        } else if (saved == SCREENSHOT_SAVE_NO_SLOT) {
            usb_cdc_send_bytes((const uint8_t *)"$SHOT,ERR,DIRFULL\r\n", 19);
        } else if (saved == SCREENSHOT_SAVE_BUSY) {
            usb_cdc_send_bytes((const uint8_t *)"$SHOT,ERR,BUSY\r\n", 16);
        } else if (saved == SCREENSHOT_SAVE_NO_VOLUME) {
            usb_cdc_send_bytes((const uint8_t *)"$SHOT,ERR,NOFS\r\n", 16);
        } else {
            usb_cdc_send_bytes((const uint8_t *)"$SHOT,ERR\r\n", 11);
        }
    }
}

static void dmm_pause_for_menu_overlay(void) {
    if (ui.mode != UI_MODE_DMM) {
        return;
    }

    dmm_live_wire_alert = 0;
    dmm_pause();
}

void ui_dmm_send_usb_telemetry(void) {
    if (dmm_is_temperature(ui.dmm_mode)) {
        uint8_t fahrenheit = ui.dmm_mode == DMM_MODE_TEMP_F;
        uint8_t real = dmm_reading_is_real();
        usb_cdc_send_dmm(fahrenheit ? "TEMPF" : "TEMP", real ? dmm_live_display_value() : "",
                         fahrenheit ? "DEGF" : "DEGC", real);
    } else if (ui.dmm_mode == DMM_MODE_LIVE) {
        uint8_t real = dmm_reading_is_real();
        usb_cdc_send_dmm("LIVE", real ? (dmm_live_wire_active() ? "LIVE" : "IDLE") : "", "", real);
    } else {
        // A mode change leaves a placeholder reading behind; only a decoded
        // frame is a measurement. Until one arrives report HOLD, as above.
        uint8_t real = dmm_reading_is_real();
        usb_cdc_send_dmm(dmm_mode_name(), real ? dmm_value_text() : "", real ? dmm_unit_text() : "", real);
    }
}

static void dmm_apply_selected_mode(uint8_t mode) {
    uint8_t choice;
    uint8_t group = dmm_mode_group(mode, &choice);
    uint8_t scale_only = ui.mode == UI_MODE_DMM && ui.overlay == UI_OVERLAY_NONE &&
                         mode != ui.dmm_mode && dmm_is_temperature(mode) && dmm_is_temperature(ui.dmm_mode);
    // Stock always enters the current group at DC high; the other keys recall their choice.
    if (group < DMM_GROUP_COUNT && group != DMM_GROUP_CURRENT) dmm_group_choice[group] = choice;
    ui.dmm_mode = mode;
    ui.auto_range = mode == DMM_MODE_AUTO;
    dmm_hold_active = 0;
    dmm_rel_active = 0;
    dmm_live_wire_alert = 0;
    dmm_stats_reset();
    ui_settings.dmm_mode = dmm_wire_mode_for_ui(mode);
    settings_note(&ui_settings);
    if (scale_only) {
        dmm_stats_update();
    } else {
        dmm_set_mode(ui_settings.dmm_mode);
    }
    ui_dmm_send_usb_telemetry();
}

void ui_note_runtime_settings(void) {
    scope_sanitize_state();
    gen_prepare_state();

    ui_settings.dmm_mode = dmm_wire_mode_for_ui(ui.dmm_mode);
    ui_settings.scope_timebase = scope_safe_timebase();
    ui_settings.scope_display = scope_safe_display();
    ui_settings.scope_cursor_mode = scope_safe_cursor();
    ui_settings.scope_trigger_source = ui.scope_trigger_source;
    ui_settings.scope_trigger_mode = ui.scope_trigger_mode;
    ui_settings.scope_trigger_edge = ui.scope_trigger_edge ? 1u : 0u;
    ui_settings.scope_trigger_level = ui.scope_trigger_level;
    ui_settings.scope_afterglow = ui.scope_afterglow ? 1u : 0u;
    ui_settings.scope_active_ch = ui.active_ch;
    ui_settings.scope_measure_param = scope_measure_param;
    ui_settings.scope_measure_visible = scope_measure_visible ? 1u : 0u;
    ui_settings.scope_h_value_pos = scope_h_value_pos;
    ui_settings.scope_h_value_timebase = scope_h_value_timebase;
    ui_settings.scope_math_mode = scope_math_mode;
    ui_settings.scope_math_op = scope_math_op;
    ui_settings.scope_fft_src = scope_fft_src;
    ui_settings.scope_math_selected = scope_math_selected;
    ui_settings.scope_fft_window = scope_fft_window;
    ui_settings.scope_fft_display = scope_fft_display;
    ui_settings.scope_hide_traces = scope_hide_traces;
    ui_settings.bode_start_hz = bode_start_hz;
    ui_settings.bode_stop_hz = bode_stop_hz;
    ui_settings.bode_steps = bode_steps;

    for (uint8_t ch = 0; ch < 2u; ++ch) {
        ui_settings.scope_ch_enabled[ch] = scope_ch_enabled[ch] ? 1u : 0u;
        ui_settings.scope_probe_x10[ch] = scope_probe_x10[ch] ? 1u : 0u;
        ui_settings.scope_vdiv[ch] = scope_vdiv_ch[ch];
        ui_settings.scope_coupling_dc[ch] = scope_coupling_dc[ch] ? 1u : 0u;
        ui_settings.scope_ch_pos[ch] = scope_ch_pos[ch];
        ui_settings.scope_measure_mask[ch] = scope_measure_mask[ch] & scope_measure_valid_mask();
    }

    ui_settings.siggen_wave = ui.gen_wave;
    ui_settings.siggen_param = ui.gen_param;
    ui_settings.siggen_duty_percent = ui.gen_duty_percent;
    ui_settings.siggen_amp_tenths_v = ui.gen_amp_tenths_v;
    ui_settings.siggen_running = 0;
    ui_settings.siggen_freq_hz = ui.gen_freq_hz;
    ui_settings.siggen_sweep_mode = gen_sweep_mode;
    ui_settings.siggen_sweep_ms = gen_sweep_ms;
    ui_settings.siggen_sweep_start_hz = siggen_sweep_start_hz;
    ui_settings.siggen_sweep_stop_hz = siggen_sweep_stop_hz;
    ui_settings.siggen_fm_mode = gen_fm_mode;
    ui_settings.siggen_fm_source = gen_fm_source;
    ui_settings.siggen_fm_freq_hz = gen_fm_freq_hz;
    settings_note(&ui_settings);
}

static void gen_schedule_deferred_apply(void) {
    gen_deferred_apply = 1;
    gen_deferred_apply_ms = GEN_DEFERRED_APPLY_MS;
}

static void gen_prepare_state(void) {
    if (ui.gen_wave >= SIGGEN_WAVE_COUNT) {
        ui.gen_wave = SIGGEN_WAVE_SINE;
    }
    if (ui.gen_freq_hz < GEN_MIN_FREQ_HZ) {
        ui.gen_freq_hz = GEN_MIN_FREQ_HZ;
    } else if (ui.gen_freq_hz > GEN_MAX_FREQ_HZ) {
        ui.gen_freq_hz = GEN_MAX_FREQ_HZ;
    }
    if (ui.gen_param >= GEN_PARAM_COUNT) {
        ui.gen_param = GEN_PARAM_FREQ;
    }
    gen_normalize_param();
    if (ui.gen_duty_percent < 1u) {
        ui.gen_duty_percent = GEN_DEFAULT_DUTY_PERCENT;
    } else if (ui.gen_duty_percent > 100u) {
        ui.gen_duty_percent = 100;
    }
    if (ui.gen_amp_tenths_v < 1u) {
        ui.gen_amp_tenths_v = GEN_DEFAULT_AMP_TENTHS;
    } else if (ui.gen_amp_tenths_v > 33u) {
        ui.gen_amp_tenths_v = 33;
    }
}

static uint32_t gen_get_current_sweep_freq(void) {
    if (gen_sweep_mode != 0 && gen_sweep_ms != 0) {
        uint32_t start = siggen_sweep_start_hz;
        uint32_t stop = siggen_sweep_stop_hz;
        uint32_t duration = gen_sweep_ms;
        float progress;

        if (gen_sweep_elapsed_ms >= duration) {
            return stop;
        }
        progress = (float)gen_sweep_elapsed_ms / (float)duration;

        if (gen_sweep_mode == 1) {
            float value = (float)start + ((float)stop - (float)start) * progress;
            return (uint32_t)(value + 0.5f);
        }
        if (gen_sweep_mode == 2) {
            return log_interpolate_u32(start, stop, progress);
        }
    }

    if (gen_fm_mode != 0 && gen_fm_freq_hz != 0) {
        uint32_t carrier = ui.gen_freq_hz;
        uint32_t deviation = carrier >> 2;
        if (deviation > 1000u) deviation = 1000u;
        if (deviation == 0)    deviation = 1u;
        int32_t offset = 0;

        if (gen_fm_source == 0) {
            uint8_t index = (uint8_t)(gen_fm_phase >> 10);
            uint8_t next = (uint8_t)((index + 1u) & 63u);
            uint16_t frac = (uint16_t)(gen_fm_phase & 1023u);
            int32_t sine = (int32_t)scope_sine_lut[index] * (1024 - frac) +
                           (int32_t)scope_sine_lut[next] * frac;
            sine = (sine + (sine >= 0 ? 512 : -512)) / 1024;
            offset = sine * (int32_t)deviation / 64;
        } else if (gen_fm_source == 1) {
            int32_t triangle = gen_fm_phase < 32768u ?
                (int32_t)gen_fm_phase * 2 - 32768 :
                98303 - (int32_t)gen_fm_phase * 2;
            offset = triangle * (int32_t)deviation / 32768;
        } else if (gen_fm_source == 2) {
            offset = gen_fm_phase < 32768u ?
                (int32_t)deviation : -(int32_t)deviation;
        }

        int32_t final_freq = (int32_t)carrier + offset;
        if (final_freq < 1)    return 1u;
        if (final_freq > (int32_t)GEN_MAX_FREQ_HZ) return GEN_MAX_FREQ_HZ;
        return (uint32_t)final_freq;
    }

    return ui.gen_freq_hz;
}

static void gen_apply(void) {
    gen_prepare_state();
    if (bode_siggen_active) {
        return;
    }
    if (!gen_running && !gen_output_applied) {
        gen_deferred_apply = 0;
        gen_deferred_apply_ms = 0;
        return;
    }
    uint32_t target_freq = (gen_running && (gen_sweep_mode != 0 || gen_fm_mode != 0)) ? 
                           gen_get_current_sweep_freq() : ui.gen_freq_hz;
    siggen_configure(gen_running,
                     ui.gen_wave,
                     target_freq,
                     ui.gen_duty_percent,
                     ui.gen_amp_tenths_v);
    gen_output_applied = gen_running ? 1u : 0u;
    gen_deferred_apply = 0;
    gen_deferred_apply_ms = 0;
}

static void gen_stop(void) {
    gen_running = 0;
    gen_output_applied = 0;
    gen_deferred_apply = 0;
    gen_deferred_apply_ms = 0;
    gen_sweep_elapsed_ms = 0;
    gen_fm_phase = 0;
    siggen_shutdown();
}

static uint8_t dmm_hold_supported(void) {
    return ui.dmm_mode != DMM_MODE_DIODE &&
           ui.dmm_mode != DMM_MODE_LIVE &&
           ui.dmm_mode != DMM_MODE_CONT;
}

static uint8_t dmm_relative_supported(void) {
    return ui.dmm_mode != DMM_MODE_AUTO &&
           ui.dmm_mode != DMM_MODE_DIODE &&
           ui.dmm_mode != DMM_MODE_LIVE &&
           ui.dmm_mode != DMM_MODE_CONT;
}

static uint8_t dmm_has_real_numeric_reading(void) {
    return dmm_reading_is_real() && dmm_has_reading() && dmm_value_is_numeric();
}

// HOLD pauses MIN/AVG/MAX updates. CH1 can still clear them while held.
static void dmm_toggle_hold(void) {
    if (dmm_hold_active) {
        dmm_hold_active = 0;
        return;
    }
    if (!dmm_hold_supported() || !dmm_has_real_numeric_reading() || !dmm_text_is_number(dmm_display_value())) {
        return; // also not "RANGE" or "OVER" in REL
    }

    ui_text_copy(dmm_hold_value, dmm_display_value(), sizeof(dmm_hold_value)); // as shown, REL included
    dmm_hold_range_decimals = dmm_text_decimals(dmm_value_text());
    ui_text_copy(dmm_hold_unit, dmm_display_unit(), sizeof(dmm_hold_unit));
    dmm_hold_title = dmm_card_title();
    dmm_hold_active = 1;
}

static void dmm_toggle_relative(void) {
    if (dmm_rel_active) {
        dmm_rel_active = dmm_hold_active = 0; // a value held in REL is a difference
        dmm_stats_reset();
        return;
    }
    if (!dmm_relative_supported() || !dmm_has_real_numeric_reading()) {
        return;
    }

    dmm_hold_active = 0;
    dmm_rel_ref_fixed = dmm_display_fixed_value();
    ui_text_copy(dmm_rel_ref_value, dmm_live_display_value(), sizeof(dmm_rel_ref_value));
    ui_text_copy(dmm_rel_unit, dmm_live_display_unit(), sizeof(dmm_rel_unit));
    format_signed_fixed(0, dmm_rel_value);
    dmm_rel_active = 1;
    dmm_stats_reset();
}

static void dmm_step_group(uint8_t group, int8_t dir) {
    uint8_t choice;
    if (dmm_mode_group(ui.dmm_mode, &choice) == group) {
        cycle_u8(&choice, dmm_groups[group].count, dir);
    } else {
        choice = dmm_group_choice[group];
    }
    dmm_apply_selected_mode(dmm_groups[group].modes[choice]);
}

static void scope_cycle_display(int8_t dir) {
    scope_clear_hold_zoom();
    cycle_u8(&ui.scope_display, SCOPE_DISPLAY_COUNT, dir);
    scope_trigger_reset();
    scope_trace_invalidate();
}

static void scope_cycle_cursor(int8_t dir) {
    if (scope_fft_src == 4u) {
        uint8_t item = ui.scope_cursor_mode == SCOPE_CURSOR_BODE ? (uint8_t)(bode_cursor_sub + 1u) : 0;
        cycle_u8(&item, 4, dir);
        ui.scope_cursor_mode = item ? SCOPE_CURSOR_BODE : SCOPE_CURSOR_OFF;
        bode_cursor_sub = item ? (uint8_t)(item - 1u) : 0;
    } else if (scope_fft_src == 1u || scope_fft_src == 2u) {
        if (ui.scope_cursor_mode == SCOPE_CURSOR_OFF) {
            ui.scope_cursor_mode = SCOPE_CURSOR_TIME;
        } else {
            ui.scope_cursor_mode = SCOPE_CURSOR_OFF;
        }
    } else {
        cycle_u8(&ui.scope_cursor_mode, SCOPE_CURSOR_BODE, dir); // OFF, T, Y
    }
    if (ui.scope_cursor_mode == SCOPE_CURSOR_TIME) {
        scope_cursor_time_sync_screen();
    } else if (ui.scope_cursor_mode == SCOPE_CURSOR_LEVEL) {
        scope_cursor_level_sync_screen();
    }
    scope_trace_invalidate();
}

static void scope_step_cursor_menu(int8_t dir) {
    if (ui.scope_cursor_menu_sel < SCOPE_CURSOR_MENU_MODE ||
        ui.scope_cursor_menu_sel > SCOPE_CURSOR_MENU_SECOND) {
        ui.scope_cursor_menu_sel = SCOPE_CURSOR_MENU_MODE;
    } else if (dir > 0) {
        ui.scope_cursor_menu_sel = ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_SECOND ?
            SCOPE_CURSOR_MENU_MODE :
            (uint8_t)(ui.scope_cursor_menu_sel + 1u);
    } else {
        ui.scope_cursor_menu_sel = ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_MODE ?
            SCOPE_CURSOR_MENU_SECOND :
            (uint8_t)(ui.scope_cursor_menu_sel - 1u);
    }
    if (ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_FIRST) {
        ui.scope_cursor_sel = 0;
    } else if (ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_SECOND) {
        ui.scope_cursor_sel = 1;
    }
}

static void scope_step_measure_menu(int8_t dir) {
    if (ui.scope_measure_menu_sel >= SCOPE_MEASURE_MENU_COUNT) {
        ui.scope_measure_menu_sel = SCOPE_MEASURE_MENU_VALUE;
    } else if (dir > 0) {
        ui.scope_measure_menu_sel = (uint8_t)((ui.scope_measure_menu_sel + 1u) % SCOPE_MEASURE_MENU_COUNT);
    } else {
        ui.scope_measure_menu_sel = ui.scope_measure_menu_sel == 0u ?
            (uint8_t)(SCOPE_MEASURE_MENU_COUNT - 1u) :
            (uint8_t)(ui.scope_measure_menu_sel - 1u);
    }
}

static void scope_select_measure_menu_item(uint8_t item) {
    if (item >= SCOPE_MEASURE_MENU_COUNT) {
        item = SCOPE_MEASURE_MENU_VALUE;
    }
    ui.scope_measure_menu_sel = item;
}

static void scope_adjust_measure_menu_item(int8_t dir) {
    if (ui.scope_measure_menu_sel == SCOPE_MEASURE_MENU_CH1) {
        scope_toggle_measure_for_channel(0);
    } else if (ui.scope_measure_menu_sel == SCOPE_MEASURE_MENU_CH2) {
        scope_toggle_measure_for_channel(1);
    } else if (ui.scope_measure_menu_sel == SCOPE_MEASURE_MENU_VISIBLE) {
        uint8_t item = scope_measure_visible ? scope_measure_gate + 1u : 0u;
        cycle_u8(&item, ui.scope_display == SCOPE_DISPLAY_YT && !scope_fft_src ? 4u : 3u, dir);
        scope_measure_visible = item != 0;
        scope_measure_gate = item ? item - 1u : MEAS_RECORD;
        if (scope_measure_gate == MEAS_CURSORS) {
            ui.scope_cursor_mode = SCOPE_CURSOR_TIME;
            scope_cursor_time_sync_screen();
        }
    } else {
        scope_step_measure_param(dir);
    }
}

static void scope_select_cursor_menu_item(uint8_t item) {
    if (item < SCOPE_CURSOR_MENU_MODE || item > SCOPE_CURSOR_MENU_SECOND) {
        item = SCOPE_CURSOR_MENU_MODE;
    }
    ui.scope_cursor_menu_sel = item;
    if (item == SCOPE_CURSOR_MENU_FIRST) {
        ui.scope_cursor_sel = 0;
    } else if (item == SCOPE_CURSOR_MENU_SECOND) {
        ui.scope_cursor_sel = 1;
    }
}

static void scope_step_param_order(const uint8_t *order, uint8_t count, int8_t dir) {
    uint8_t idx = 0;
    uint8_t found = 0;

    for (uint8_t i = 0; i < count; ++i) {
        if (order[i] == ui.scope_param) {
            idx = i;
            found = 1;
            break;
        }
    }
    if (!found) {
        idx = 0;
    } else if (dir > 0) {
        idx = (uint8_t)((idx + 1u) % count);
    } else {
        idx = idx == 0 ? (uint8_t)(count - 1u) : (uint8_t)(idx - 1u);
    }
    ui.scope_param = order[idx];
}

static void scope_step_param(int8_t dir) {
    scope_sanitize_state();
    if (ui.scope_channel_menu) {
        scope_step_param_order(scope_channel_param_order,
                               (uint8_t)sizeof(scope_channel_param_order),
                               dir);
    } else if (ui.scope_trigger_menu) {
        if (ui.scope_trigger_mode == SCOPE_TRIGGER_FREE) return;
        scope_step_param_order(scope_trigger_param_order,
                               (uint8_t)sizeof(scope_trigger_param_order),
                               dir);
    } else {
        scope_step_param_order(scope_global_param_order,
                               (uint8_t)sizeof(scope_global_param_order),
                               dir);
    }
}

static int8_t scope_rescale_h_pos_for_timebase(int8_t pos, uint32_t old_unit_ns, uint32_t new_unit_ns) {
    uint8_t negative = 0;
    uint8_t mag;
    uint32_t whole;
    uint32_t rem_step;
    uint32_t rem = 0;

    if (!pos || !old_unit_ns || !new_unit_ns) {
        return 0;
    }
    if (pos < 0) {
        negative = 1;
        mag = (uint8_t)(-pos);
    } else {
        mag = (uint8_t)pos;
    }

    whole = old_unit_ns / new_unit_ns;
    rem_step = old_unit_ns % new_unit_ns;
    if (whole > (uint32_t)SCOPE_H_POS_LIMIT / mag) {
        return negative ? (int8_t)-SCOPE_H_POS_LIMIT : (int8_t)SCOPE_H_POS_LIMIT;
    }

    whole *= mag;
    for (uint8_t i = 0; i < mag; ++i) {
        rem += rem_step;
        if (rem >= new_unit_ns) {
            rem -= new_unit_ns;
            ++whole;
            if (whole >= SCOPE_H_POS_LIMIT) {
                return negative ? (int8_t)-SCOPE_H_POS_LIMIT : (int8_t)SCOPE_H_POS_LIMIT;
            }
        }
    }
    if (rem >= (new_unit_ns + 1u) / 2u) {
        ++whole;
    }
    if (whole > SCOPE_H_POS_LIMIT) {
        whole = SCOPE_H_POS_LIMIT;
    }
    return negative ? (int8_t)-(int8_t)whole : (int8_t)whole;
}

static int8_t scope_h_pos_from_value(void) {
    uint8_t value_timebase = scope_h_value_timebase < SCOPE_TIMEBASE_COUNT ?
        scope_h_value_timebase :
        scope_safe_timebase();

    return scope_rescale_h_pos_for_timebase(scope_h_value_pos,
                                            scope_timebase_unit_ns[value_timebase],
                                            scope_timebase_unit_ns[scope_view_timebase()]);
}

static void scope_sync_hold_view(void) {
    scope_h_pos = scope_h_pos_from_value();
    scope_cursor_time_sync_screen();
    // Persistence from another scale would look like a second signal.
    scope_trace_cache[0].valid = scope_trace_cache[1].valid = 0;
    scope_after_valid[0] = scope_after_valid[1] = 0;
}

static void scope_clear_hold_zoom(void) {
    if (!scope_hold_view.count) return;
    scope_hold_view.count = 0;
    scope_sync_hold_view();
}

static void scope_step_hold_zoom(int8_t dir) {
    if (ui.scope_display != SCOPE_DISPLAY_YT || scope_slow_roll_active() || scope_fft_src == 4u) return;
    int next = (int)scope_view_timebase() + dir;
    if (next < 0 || next >= SCOPE_SLOW_ROLL_TIMEBASE_START) return;
    if (next == scope_safe_timebase()) {
        scope_clear_hold_zoom();
        return;
    }
    uint32_t span = scope_timebase_unit_ns[next] * SCOPE_X_DIVS * 10u;
    uint32_t intervals = scope_intervals_across(span);
    if (intervals < 2u || intervals + 1u > scope_record_count() - 2u * scope_yt_capture_guard()) return;

    if (!scope_hold_view.count) {
        scope_hold_view.anchor = scope_trigger_anchor();
    }
    scope_hold_view.timebase = (uint8_t)next;
    // Interpolation uses intervals, min/max aggregation counts both endpoints.
    scope_hold_view.count = (uint16_t)(scope_frame_peak ? intervals & ~1u :
                                       intervals + (intervals > SCOPE_VISIBLE_SAMPLE_COUNT));
    scope_sync_hold_view();
}

static void ui_apply_saved_runtime_settings(void) {
    scope_trigger_target_valid = 0;
    ui.scope_timebase = ui_settings.scope_timebase;
    ui.scope_display = ui_settings.scope_display;
    ui.scope_cursor_mode = ui_settings.scope_cursor_mode;
    ui.scope_trigger_source = ui_settings.scope_trigger_source;
    ui.scope_trigger_mode = ui_settings.scope_trigger_mode;
    ui.scope_trigger_edge = ui_settings.scope_trigger_edge;
    ui.scope_trigger_level = ui_settings.scope_trigger_level;
    ui.scope_afterglow = ui_settings.scope_afterglow;
    ui.active_ch = ui_settings.scope_active_ch;
    scope_measure_param = ui_settings.scope_measure_param;
    scope_measure_visible = ui_settings.scope_measure_visible;
    scope_h_value_pos = ui_settings.scope_h_value_pos;
    scope_h_value_timebase = ui_settings.scope_h_value_timebase;

    for (uint8_t ch = 0; ch < 2u; ++ch) {
        scope_ch_enabled[ch] = ui_settings.scope_ch_enabled[ch];
        scope_probe_x10[ch] = ui_settings.scope_probe_x10[ch];
        scope_vdiv_ch[ch] = ui_settings.scope_vdiv[ch];
        scope_coupling_dc[ch] = ui_settings.scope_coupling_dc[ch];
        scope_ch_pos[ch] = ui_settings.scope_ch_pos[ch];
        scope_measure_mask[ch] = ui_settings.scope_measure_mask[ch];
    }

    ui.gen_wave = ui_settings.siggen_wave;
    ui.gen_param = ui_settings.siggen_param;
    ui.gen_duty_percent = ui_settings.siggen_duty_percent;
    ui.gen_amp_tenths_v = ui_settings.siggen_amp_tenths_v;
    ui.gen_freq_hz = ui_settings.siggen_freq_hz;
    gen_sweep_mode = ui_settings.siggen_sweep_mode;
    gen_sweep_ms = (uint16_t)ui_settings.siggen_sweep_ms;
    siggen_sweep_start_hz = ui_settings.siggen_sweep_start_hz;
    siggen_sweep_stop_hz = ui_settings.siggen_sweep_stop_hz;
    // Sweep units are not stored; pick the smallest unit that fits.
    sweep_start_unit = 0;
    sweep_stop_unit = 0;
    freq_sync_display_unit(&sweep_start_unit, siggen_sweep_start_hz);
    freq_sync_display_unit(&sweep_stop_unit, siggen_sweep_stop_hz);
    gen_fm_mode = ui_settings.siggen_fm_mode;
    gen_fm_source = ui_settings.siggen_fm_source;
    gen_fm_freq_hz = ui_settings.siggen_fm_freq_hz;
    if (gen_sweep_mode && gen_fm_mode) {
        gen_fm_mode = 0;
    }
    if (gen_fm_freq_hz < 1u || gen_fm_freq_hz > SETTINGS_SIGGEN_FM_MAX_HZ) {
        gen_fm_freq_hz = 5u;
    }
    fm_freq_unit = 0;
    gen_running = 0;
    gen_prepare_state();
    if (ui.gen_wave == SIGGEN_WAVE_ARBITRARY) {
        ui.gen_param = GEN_PARAM_FREQ;
        arb_scan_files();
        if (arb_file_index >= arb_file_count() && arb_file_count() > 0) {
            arb_file_index = 0;
        }
        arb_load_waveform();
    }

    scope_sanitize_state();
    scope_h_pos = scope_h_pos_from_value();
    scope_cursor_time_sync_screen();
    scope_cursor_level_sync_screen();
}

static void scope_step_timebase(int8_t dir) {
    scope_auto_cancel();
    if (scope_frame_held()) {
        scope_step_hold_zoom(dir);
        return;
    }
    cycle_u8(&ui.scope_timebase, SCOPE_TIMEBASE_COUNT, dir);
    scope_h_pos = scope_h_pos_from_value();
    scope_cursor_time_sync_screen();
    scope_apply_settings();
}

static void scope_adjust_cursor_steps(int8_t dir, uint8_t step) {
    uint8_t *value;
    if (scope_fft_src == 4u && ui.scope_cursor_mode == SCOPE_CURSOR_BODE) {
        value = (bode_cursor_sub == 0u) ?
            &scope_cursor_x[ui.scope_cursor_sel] :
            &scope_cursor_y[ui.scope_cursor_sel];
    } else {
        value = ui.scope_cursor_mode == SCOPE_CURSOR_LEVEL ?
            &scope_cursor_y[ui.scope_cursor_sel] :
            &scope_cursor_x[ui.scope_cursor_sel];
    }
    int16_t next = (int16_t)*value + (int16_t)(dir * (int8_t)step);

    if (next < 0) {
        next = 0;
    } else if (next > 255) {
        next = 255;
    }
    *value = (uint8_t)next;
    if (ui.scope_cursor_mode == SCOPE_CURSOR_LEVEL) {
        scope_cursor_store_level_from_raw(ui.scope_cursor_sel);
    } else if (ui.scope_cursor_mode != SCOPE_CURSOR_BODE || scope_fft_src != 4u) {
        scope_cursor_store_time_from_raw(ui.scope_cursor_sel);
    }
    scope_trace_invalidate();
}

static void scope_adjust_cursor(int8_t dir) {
    scope_adjust_cursor_steps(dir, 5);
}

static void scope_adjust_cursor_menu_value(int8_t dir, uint8_t repeat) {
    uint8_t step = repeat ? 6u : 2u;

    if (ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_MODE) {
        scope_cycle_cursor((int8_t)-dir);
        return;
    }
    if (scope_fft_src == 4u && ui.scope_cursor_mode == SCOPE_CURSOR_BODE) {
        if (ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_FIRST) {
            ui.scope_cursor_sel = 0;
        } else if (ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_SECOND) {
            ui.scope_cursor_sel = 1;
        }
        if (bode_cursor_sub != 0u) {
            dir = (int8_t)-dir;
        }
        scope_adjust_cursor_steps(dir, step);
        return;
    }

    if (ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_FIRST) {
        ui.scope_cursor_sel = 0;
    } else if (ui.scope_cursor_menu_sel == SCOPE_CURSOR_MENU_SECOND) {
        ui.scope_cursor_sel = 1;
    } else {
        return;
    }
    if (ui.scope_cursor_mode == SCOPE_CURSOR_OFF) {
        ui.scope_cursor_mode = SCOPE_CURSOR_TIME;
    }
    if (ui.scope_cursor_mode == SCOPE_CURSOR_LEVEL) {
        dir = (int8_t)-dir;
    }
    scope_adjust_cursor_steps(dir, step);
}

static void scope_adjust_active_channel_zero(int8_t dir) {
    if (scope_frame_held()) return;
    uint8_t idx = ui.active_ch == 2u ? 1u : 0u;
    int16_t next = (int16_t)(scope_zero_offset[idx] + dir * SCOPE_ZERO_STEP);

    scope_auto_zero_active = 0;
    if (next < -100) {
        next = -100;
    } else if (next > 100) {
        next = 100;
    }
    scope_zero_offset[idx] = next;
    scope_apply_settings();
}

static void scope_adjust_active_channel_pos(int8_t dir) {
    uint8_t idx = ui.active_ch == 2u ? 1u : 0u;
    int16_t next = (int16_t)scope_ch_pos[idx] - dir;

    scope_ch_pos[idx] = scope_clamp_channel_pos(idx, next);
    ui.scope_move_sel = SCOPE_MOVE_SEL_Y;
    scope_trace_invalidate();
}

#if LEGACY_RING_TRIGGER
static void scope_sync_ring_density(void) {
    if (!ui.running || scope_slow_roll_active()) return;
    scope_sampling_t plan = scope_record_plan();
    uint16_t next = scope_ring_target();
    if (next == scope_record_target) return;
    scope_record_target = next;
    if (scope_sampling_span(plan) != scope_sampling_span(scope_record_plan()))
        scope_apply_settings();
}
#endif

static void scope_adjust_h_pos(int8_t dir) {
    int16_t next = (int16_t)scope_h_pos + dir;

    if (next < -SCOPE_H_POS_LIMIT) {
        next = -SCOPE_H_POS_LIMIT;
    } else if (next > SCOPE_H_POS_LIMIT) {
        next = SCOPE_H_POS_LIMIT;
    }
    scope_h_pos = (int8_t)next;
    scope_h_value_pos = scope_h_pos;
    scope_h_value_timebase = scope_view_timebase();
    ui.scope_move_sel = SCOPE_MOVE_SEL_X;
#if LEGACY_RING_TRIGGER
    scope_sync_ring_density();
#endif
    if (!LEGACY_RING_TRIGGER || !scope_trigger_locked) scope_trigger_reset();
    scope_trace_invalidate();
}

static void scope_transient_menu_touch(void) {
    ui.scope_move_menu_ms = ui.scope_move_mode ? SCOPE_MOVE_MENU_MS : SCOPE_CHANNEL_MENU_MS;
}

static void scope_reset_move_positions(void) {
    uint8_t idx = ui.active_ch == 2u ? 1u : 0u;

    scope_center_channel_zero(idx);
    scope_h_pos = 0;
    scope_h_value_pos = 0;
    scope_h_value_timebase = scope_safe_timebase();
    ui.scope_move_sel = SCOPE_MOVE_SEL_ZERO;
#if LEGACY_RING_TRIGGER
    scope_sync_ring_density();
#endif
    if (!LEGACY_RING_TRIGGER || !scope_trigger_locked) scope_trigger_reset();
    scope_trace_invalidate();
}

static void scope_select_or_reset_move_zero(void) {
    if (ui.scope_move_sel == SCOPE_MOVE_SEL_ZERO) {
        scope_reset_move_positions();
    } else {
        ui.scope_move_sel = SCOPE_MOVE_SEL_ZERO;
    }
}

static void scope_close_move_mode(void) {
    ui.scope_move_mode = 0;
    ui.scope_move_menu_ms = 0;
    ui.softkeys_ms = 0;
    ui.scope_move_sel = SCOPE_MOVE_SEL_CHANNEL;
}

static void scope_move_key_in_menu(void) {
    scope_close_move_mode();
}

static void scope_open_move_mode(void) {
    uint8_t ch = scope_enabled_channel();
    if (ch >= SETTINGS_SCOPE_CHANNEL_COUNT) return;
    ui.active_ch = ch + 1u;
    ui.scope_vdiv = scope_safe_vdiv();
    scope_cursor_level_sync_screen();
    scope_clear_menus();
    ui.scope_move_mode = 1u;
    ui.scope_param = SCOPE_PARAM_POSITION;
    ui.scope_move_sel = SCOPE_MOVE_SEL_CHANNEL;
    scope_transient_menu_touch();
    softkeys_flash_for(SCOPE_MOVE_MENU_MS);
}

static void scope_close_cursor_menu(void) {
    ui.scope_cursor_menu = 0;
    ui.scope_move_menu_ms = 0;
    ui.softkeys_ms = 0;
    ui.scope_cursor_menu_sel = SCOPE_CURSOR_MENU_MODE;
}

static void scope_open_cursor_menu(void) {
    scope_clear_menus();
    ui.scope_cursor_menu = 1u;
    ui.scope_cursor_menu_sel = SCOPE_CURSOR_MENU_MODE;
    ui.scope_param = SCOPE_PARAM_CURSOR;
    scope_transient_menu_touch();
    softkeys_flash_for(SCOPE_CHANNEL_MENU_MS);
}

static void scope_toggle_active_channel_enabled(void) {
    uint8_t idx = ui.active_ch == 2u ? 1u : 0u;

    if (scope_record_channel && scope_frame_held()) return;
    scope_ch_enabled[idx] ^= 1u;
#if LEGACY_RING_TRIGGER
    if (!scope_frame_held() && scope_record_channel != scope_desired_channel()) scope_apply_settings();
#endif
    scope_trace_invalidate();
}

static void scope_toggle_active_channel_probe(void) {
    uint8_t idx = ui.active_ch == 2u ? 1u : 0u;

    scope_probe_x10[idx] ^= 1u;
    if (idx == scope_trigger_source_index()) scope_trigger_target_valid = 0;
    scope_cursor_level_sync_screen();
    scope_trace_invalidate();
}

static uint8_t scope_trigger_raw_for_mv(uint8_t ch, int32_t target_mv) {
    if (!target_mv) return 128;
    if (target_mv <= scope_raw_delta_mv(ch, SCOPE_TRIGGER_RAW_MIN)) return SCOPE_TRIGGER_RAW_MIN;
    if (target_mv >= scope_raw_delta_mv(ch, SCOPE_TRIGGER_RAW_MAX)) return SCOPE_TRIGGER_RAW_MAX;
#if HW_TARGET_HW40
    float scale = scope_cal_probe_mv_per_code(ch);
    if (scale) return (uint8_t)(128 + scope_round_mv((float)target_mv / scale));
#endif
    return (uint8_t)(128 + scope_signed_round_div(target_mv * scope_range_code_for_channel(ch),
                            SCOPE_ADC_MV_NUMERATOR * (scope_probe_x10[ch] ? 10 : 1)));
}

static void scope_set_channel_vdiv(uint8_t ch, uint8_t range) {
    if (scope_frame_held()) return;
    if (scope_vdiv_ch[ch] == range) return;
    uint8_t source = ch == scope_trigger_source_index();
    if (source && !scope_trigger_target_valid) {
        // Keep a tenth-volt setpoint if it maps to this code; AUTO can choose finer levels.
        int32_t displayed = scope_trigger_tenths(ch) * 100;
        scope_trigger_target_mv = scope_trigger_raw_for_mv(ch, displayed) == ui.scope_trigger_level
            ? displayed : scope_raw_delta_mv(ch, ui.scope_trigger_level);
        scope_trigger_target_valid = 1;
    }
    scope_vdiv_ch[ch] = range;
    if (source) ui.scope_trigger_level = scope_trigger_raw_for_mv(ch, scope_trigger_target_mv);
    scope_auto_cancel();
    ui.scope_vdiv = scope_safe_vdiv();
    scope_cursor_level_sync_screen();
#if !SCOPE_UI_SAFE_STUB
    if (ui.running && scope_slow_roll_active() && scope_hw_ready() &&
        scope_slow_roll_timebase == scope_safe_timebase()) {
        scope_hw_configure_channels(scope_record_plan(), scope_vdiv_ch[0], scope_vdiv_ch[1],
                                    scope_coupling_dc[0], scope_coupling_dc[1],
                                    scope_bias_dac_for_channel(0), scope_bias_dac_for_channel(1), 1);
        scope_roll_trigger_reset();
        scope_measure_hist_ready = 0;
        if (scope_frame_valid) scope_slow_roll_update_stats();
        scope_trace_invalidate();
        return;
    }
#endif
    scope_apply_settings();
}

static void scope_cycle_active_channel_vdiv(int8_t dir) {
    if (scope_frame_held()) return;
    uint8_t ch = ui.active_ch == 2u;
    uint8_t range = scope_vdiv_ch[ch];

    cycle_u8(&range, SCOPE_VDIV_COUNT, dir);
    scope_set_channel_vdiv(ch, range);
    if (!scope_slow_roll_active()) scope_hw_arm();
}

static void scope_toggle_active_channel_coupling(void) {
    if (scope_frame_held()) return;
    uint8_t idx = ui.active_ch == 2u ? 1u : 0u;

    scope_coupling_dc[idx] ^= 1u;
    scope_apply_settings();
}

static void scope_cycle_trigger_source(int8_t dir) {
    (void)dir;
    if (scope_record_channel && scope_frame_held()) return;
    scope_trigger_target_valid = 0;
    ui.scope_trigger_source = ui.scope_trigger_source == 2u ? 1u : 2u;
    scope_ch_enabled[scope_trigger_source_index()] = 1u;
    if (scope_record_channel) scope_apply_settings();
    scope_trigger_reset();
    scope_trace_invalidate();
}

static void scope_adjust_trigger_level(int8_t dir) {
    uint8_t ch = scope_trigger_source_index();
    int32_t current = ui.scope_trigger_level;
    int32_t target_mv = (scope_trigger_tenths(ch) + dir) * 100;
    int32_t next = scope_trigger_raw_for_mv(ch, target_mv);
    // At a coarse range a single ADC code can already exceed one tenth of a volt.
    if ((dir > 0 && next <= current) || (dir < 0 && next >= current)) next = current + dir;
    if (next < SCOPE_TRIGGER_RAW_MIN) next = SCOPE_TRIGGER_RAW_MIN;
    if (next > SCOPE_TRIGGER_RAW_MAX) next = SCOPE_TRIGGER_RAW_MAX;
    if (next == current) return;
    scope_trigger_target_valid = 0;
    ui.scope_trigger_level = (uint8_t)next;
    scope_trigger_reset();
    scope_trace_invalidate();
}

static void scope_cycle_trigger_mode(int8_t dir) {
    cycle_u8(&ui.scope_trigger_mode, SCOPE_TRIGGER_COUNT, dir);
    scope_trigger_reset();
    scope_trace_invalidate();
}

static void scope_toggle_trigger_edge(void) {
    ui.scope_trigger_edge ^= 1u;
    scope_trigger_reset();
    scope_trace_invalidate();
}

static void scope_step_measure_param(int8_t dir) {
    cycle_u8(&scope_measure_param, SCOPE_MEASURE_COUNT, dir);
}

static void scope_toggle_measure_for_channel(uint8_t idx) {
    if (idx >= 2u) {
        idx = 0;
    }
    if (!scope_measure_enabled_for(idx, scope_measure_param) &&
        scope_measure_enabled_count(idx) >= SETTINGS_SCOPE_MAX_READOUTS) return;
    scope_measure_mask[idx] ^= scope_measure_bit(scope_measure_param);
}

static void scope_open_measure_menu(void) {
    scope_clear_menus();
    ui.scope_measure_menu = 1;
    ui.scope_measure_menu_sel = SCOPE_MEASURE_MENU_VISIBLE;
    ui.scope_param = SCOPE_PARAM_MEASURE;
    scope_transient_menu_touch();
    softkeys_flash_for(SCOPE_CHANNEL_MENU_MS);
}

static void scope_close_measure_menu(void) {
    ui.scope_measure_menu = 0;
    ui.scope_move_menu_ms = 0;
    ui.softkeys_ms = 0;
    ui.scope_param = SCOPE_PARAM_MEASURE;
}

static void scope_open_trigger_menu(uint8_t param) {
    scope_clear_menus();
    ui.scope_trigger_menu = 1;
    if (!scope_param_is_trigger(param) || !scope_trigger_param_enabled(param)) {
        param = SCOPE_PARAM_TRIG_TYPE;
    }
    ui.scope_param = param;
    if (ui.scope_trigger_mode != SCOPE_TRIGGER_FREE) scope_ch_enabled[scope_trigger_source_index()] = 1u;
    scope_transient_menu_touch();
    softkeys_flash_for(SCOPE_CHANNEL_MENU_MS);
}

static void scope_close_trigger_menu(void) {
    ui.scope_trigger_menu = 0;
    ui.scope_move_menu_ms = 0;
    ui.softkeys_ms = 0;
    ui.scope_param = SCOPE_PARAM_TRIGGER;
}

static uint8_t scope_auto_zero_long_mask(void) {
    if (ui.scope_channel_menu) {
        return (uint8_t)(ui.active_ch == 2u ? 0x02u : 0x01u);
    }
    return 0x03u;
}

enum { SCOPE_CAL_TIMEBASE = 10, SCOPE_CAL_RADIUS = 192 };

static void scope_cal_start_range(void) {
#if LEGACY_RING_TRIGGER
    scope_hw_ring_select(0, 0, 0, 1, 0, 0);
#endif
    uint8_t range[2];
    uint16_t dac[2];
    scope_cal.done = (uint8_t)(3u ^ scope_auto_zero_mask);
    for (unsigned ch = 0; ch < 2; ++ch) {
        range[ch] = (scope_auto_zero_mask & (1u << ch)) ? scope_cal.range : scope_channel_range_index(ch);
        int bias = scope_cal.bias[ch][range[ch]];
        dac[ch] = (uint16_t)bias;
        scope_cal.search[ch].lo = bias > SCOPE_CAL_RADIUS ? bias - SCOPE_CAL_RADIUS : 0;
        scope_cal.search[ch].hi = bias < 4095 - SCOPE_CAL_RADIUS ? bias + SCOPE_CAL_RADIUS : 4095;
        scope_cal.search[ch].best = dac[ch];
        scope_cal.search[ch].error = UINT16_MAX;
    }
    scope_hw_configure_channels((scope_sampling_t){.timebase = SCOPE_CAL_TIMEBASE},
                                range[0], range[1], 1, 1, dac[0], dac[1], 0);
    scope_cal.delay_ms = 100;
    scope_cal.arm = 1;
    scope_cal.age_ms = 0;
}

static void scope_auto_zero_begin(uint8_t mask) {
    if (SCOPE_UI_SAFE_STUB || !scope_hw_enabled() || scope_auto_zero_active) return;
    scope_auto_cancel();
    scope_hw_slow_stop();
    scope_clear_menus();
    ui.scope_move_menu_ms = 0;
    ui.chrome_visible = 0;
    scope_cal.range = 0;
    scope_cal.result_ms = 0;
    scope_auto_zero_mask = (mask & 3u) ? (mask & 3u) : 3u;
    scope_auto_zero_active = 1;
    for (unsigned ch = 0; ch < 2; ++ch)
        for (unsigned r = 0; r < SETTINGS_SCOPE_RANGE_COUNT; ++r)
            scope_cal.bias[ch][r] = ui_settings.scope_bias[ch][r];
    scope_cal_start_range();
}

static void scope_cal_finish(uint8_t ok) {
    if (ok) {
        for (unsigned ch = 0; ch < 2; ++ch) {
            if (!(scope_auto_zero_mask & (1u << ch))) continue;
            for (unsigned r = 0; r < SETTINGS_SCOPE_RANGE_COUNT; ++r)
                ui_settings.scope_bias[ch][r] = scope_cal.bias[ch][r];
            ui_settings.scope_bias_source[ch] = SETTINGS_BIAS_CALIBRATED;
        }
        settings_note(&ui_settings);
        settings_flush();
    }
    scope_cal.failed = !ok;
    scope_cal.result_ms = 1800;
    scope_apply_settings_keep_frame(!ui.running && scope_frame_valid);
}

// Return -1 for a noisy/unreachable zero, 0 to try another DAC code, 1 when done.
static int scope_cal_measure(unsigned ch) {
    uint32_t sum = 0;
    uint8_t low = 255, high = 0;
    enum { N = SCOPE_SAMPLE_COUNT - 4 };
    for (unsigned i = 2; i < SCOPE_SAMPLE_COUNT - 2; ++i) {
        uint8_t s = scope_capture_samples[2*i + ch];
        sum += s;
        if (s < low) low = s;
        if (s > high) high = s;
    }
    if (high - low > 24) return -1;
    int32_t err = (int32_t)((sum * 256u + N/2) / N) - 128*256;
    uint16_t mag = (uint16_t)(err < 0 ? -err : err);
    uint16_t *bias = &scope_cal.bias[ch][scope_cal.range];
    if (mag < scope_cal.search[ch].error) {
        scope_cal.search[ch].error = mag;
        scope_cal.search[ch].best = *bias;
    }
    if (err > 0) scope_cal.search[ch].hi = (int16_t)*bias - 1;
    else scope_cal.search[ch].lo = (int16_t)*bias + 1;
    if (mag <= 32u || scope_cal.search[ch].lo > scope_cal.search[ch].hi) {
        *bias = scope_cal.search[ch].best;
        return scope_cal.search[ch].error <= 256u ? 1 : -1;
    }
    *bias = (uint16_t)((scope_cal.search[ch].lo + scope_cal.search[ch].hi) / 2);
    return 0;
}

static uint8_t scope_auto_zero_tick(uint32_t elapsed_ms) {
    if (elapsed_ms >= (uint32_t)(4000 - scope_cal.age_ms)) {
        scope_cal_finish(0);
        return 1;
    }
    scope_cal.age_ms += (uint16_t)elapsed_ms;
    if (elapsed_ms < scope_cal.delay_ms) {
        scope_cal.delay_ms -= (uint16_t)elapsed_ms;
        return 0;
    }
    // Start a fresh acquisition after the relays and new DAC code have settled.
    scope_cal.delay_ms = 10;
    if (scope_cal.arm) {
        scope_cal.arm = 0;
        scope_hw_arm();
        return 0;
    }
    if (!scope_hw_read_capture(scope_capture_samples, SCOPE_SAMPLE_BYTES, SCOPE_CAL_TIMEBASE)) return 0;
    for (unsigned ch = 0; ch < 2; ++ch) {
        if (scope_cal.done & (1u << ch)) continue;
        int result = scope_cal_measure(ch);
        if (result < 0) { scope_cal_finish(0); return 1; }
        if (result > 0) scope_cal.done |= (uint8_t)(1u << ch);
    }
    if (scope_cal.done == 3) {
        if (++scope_cal.range == SETTINGS_SCOPE_RANGE_COUNT) scope_cal_finish(1);
        else scope_cal_start_range();
        return 1;
    }
    uint16_t dac[2];
    for (unsigned ch = 0; ch < 2; ++ch)
        dac[ch] = scope_cal.bias[ch][scope_auto_zero_mask & (1u << ch) ?
                                    scope_cal.range : scope_channel_range_index(ch)];
    scope_hw_set_offsets(dac[0], dac[1]);
    scope_cal.arm = 1;
    scope_cal.delay_ms = 20;
    return 0;
}

static void scope_auto_cancel(void) {
    scope_auto_time_active = 0;
    scope_auto_time_mask = 0;
    scope_auto_time_steps_left = 0;
    scope_auto_channel_mask = 0;
    scope_auto_last_frame = scope_frame_id;
    for (uint8_t ch = 0; ch < 2u; ++ch) {
        scope_auto_channel_steps_left[ch] = 0;
        scope_auto_channel_stable_count[ch] = 0;
    }
}

static uint32_t scope_auto_frame_timeout_ms(void) {
    uint32_t points = scope_slow_roll_active() ? 1u : scope_record_count();
    uint32_t period_ns = scope_sample_period_ns();
    // Split before multiplying: at most 4096 samples, no 64-bit division runtime.
    uint32_t capture_ms = (period_ns / 1000000u) * points +
        ((period_ns % 1000000u) * points + 999999u) / 1000000u;
    uint32_t timeout_ms = capture_ms * 3u + 1000u;

    return timeout_ms < 60000u ? timeout_ms : 60000u;
}

static void scope_auto_timeout_service(void) {
    // Frame age uses UI elapsed ticks, not a wall clock; allow several captures.
    if ((scope_auto_time_active || scope_auto_channel_mask) &&
        scope_frame_age_ms >= scope_auto_frame_timeout_ms()) {
        scope_auto_cancel();
    }
}

static uint8_t scope_auto_enabled_mask(uint8_t mask) {
    return (uint8_t)(mask & ((scope_ch_enabled[0] ? 0x01u : 0u) |
                             (scope_ch_enabled[1] ? 0x02u : 0u)));
}

static void scope_auto_seed_ranges(uint8_t mask) {
    if (mask & (1u << scope_trigger_source_index())) scope_trigger_target_valid = 0;
    // Stock 2.0.2 starts at 50 mV/div, then only widens the input range.
    for (uint8_t ch = 0; ch < 2u; ++ch) {
        if (mask & (uint8_t)(1u << ch)) {
            scope_vdiv_ch[ch] = SCOPE_AUTO_VDIV_START;
            scope_auto_channel_steps_left[ch] = SCOPE_VDIV_COUNT - 1u - SCOPE_AUTO_VDIV_START;
        }
    }
    ui.scope_vdiv = scope_safe_vdiv();
    scope_cursor_level_sync_screen();
}

static uint8_t scope_channel_pp_raw(uint8_t idx) {
    return (uint8_t)(scope_max_raw[idx] - scope_min_raw[idx]);
}

static uint8_t scope_channel_mid_raw(uint8_t idx) {
    if (idx >= 2u) {
        idx = 0;
    }
    return (uint8_t)(((uint16_t)scope_min_raw[idx] + (uint16_t)scope_max_raw[idx]) / 2u);
}

static uint8_t scope_raw_crossed_level(uint8_t prev, uint8_t cur, uint8_t level, uint8_t falling) {
    if (falling) {
        return prev >= level && cur < level;
    }
    return prev <= level && cur > level;
}

static uint8_t scope_auto_find_edge(uint8_t idx,
                                    uint16_t start,
                                    uint16_t end,
                                    uint8_t level,
                                    uint8_t falling,
                                    uint16_t *pos) {
    if (!pos || idx >= 2u || start < 1u) {
        return 0;
    }
    if (end > SCOPE_SAMPLE_COUNT) {
        end = SCOPE_SAMPLE_COUNT;
    }
    for (uint16_t i = start; i < end; ++i) {
        uint8_t prev = scope_samples[(uint16_t)((i - 1u) * 2u + idx)];
        uint8_t cur = scope_samples[(uint16_t)(i * 2u + idx)];
        if (scope_raw_crossed_level(prev, cur, level, falling)) {
            *pos = i;
            return 1;
        }
    }
    return 0;
}

static uint8_t scope_auto_measure_half_period(uint8_t idx, uint16_t *half_period) {
    uint16_t first = 0;
    uint16_t opposite = 0;
    uint16_t next = 0;
    uint8_t pp;
    uint8_t level;
    uint8_t falling;

    if (!half_period || idx >= 2u || !scope_ch_enabled[idx]) {
        return 0;
    }
    pp = scope_channel_pp_raw(idx);
    if (pp < 10u) {
        return 0;
    }
    level = scope_channel_mid_raw(idx);
    falling = ui.scope_trigger_edge ? 1u : 0u;
    uint16_t first_pair = SCOPE_CAPTURE_GUARD + (scope_yt_capture_guard() != 0u);
    if (!scope_auto_find_edge(idx, first_pair, SCOPE_CAPTURE_VALID_END, level, falling, &first)) {
        return 0;
    }
    if (!scope_auto_find_edge(idx, (uint16_t)(first + 3u), SCOPE_CAPTURE_VALID_END, level, (uint8_t)!falling, &opposite)) {
        return 0;
    }
    if (!scope_auto_find_edge(idx, (uint16_t)(first + 3u), SCOPE_CAPTURE_VALID_END, level, falling, &next) ||
        next <= opposite) {
        return 0;
    }
    *half_period = (uint16_t)(opposite - first);
    return 1;
}

static uint8_t scope_auto_target_channel(void) {
    uint8_t idx = scope_trigger_source_index();

    if (idx < 2u && (scope_auto_time_mask & (uint8_t)(1u << idx)) && scope_ch_enabled[idx]) {
        return idx;
    }
    if ((scope_auto_time_mask & 0x01u) && scope_ch_enabled[0]) {
        return 0;
    }
    if ((scope_auto_time_mask & 0x02u) && scope_ch_enabled[1]) {
        return 1;
    }
    return ui.active_ch == 2u ? 1u : 0u;
}

static uint8_t scope_auto_time_finish(uint8_t final_slow_step) {
    uint8_t changed = 0;

    scope_auto_time_active = 0;
    scope_auto_channel_mask = scope_auto_enabled_mask(scope_auto_time_mask);
    if (final_slow_step && ui.scope_timebase < SCOPE_AUTO_TIMEBASE_MAX) {
        ++ui.scope_timebase;
        changed = 1;
    }
    if (changed) {
        ui.running = 1;
        scope_h_pos = 0;
        scope_h_value_pos = 0;
        scope_h_value_timebase = scope_safe_timebase();
        scope_cursor_time_sync_screen();
        scope_trigger_reset();
        scope_apply_settings();
        scope_hw_arm();
    }
    return changed;
}

static uint8_t scope_auto_time_service(void) {
    uint16_t half_period = 0;
    uint8_t idx;
    uint8_t valid;

    if (!scope_auto_time_active || !scope_frame_valid || scope_auto_last_frame == scope_frame_id) {
        return 0;
    }
    scope_auto_last_frame = scope_frame_id;
    scope_auto_time_mask = scope_auto_enabled_mask(scope_auto_time_mask);
    if (!scope_auto_time_mask) {
        scope_auto_cancel();
        return 0;
    }
    // Resolve overrange before looking for edges, including fully clipped DC.
    uint8_t changed = 0;
    for (uint8_t ch = 0; ch < 2u; ++ch) {
        if (scope_auto_time_mask & (uint8_t)(1u << ch)) {
            changed |= scope_auto_channel_tune_vdiv(ch);
        }
    }
    if (changed) {
        scope_apply_settings();
        scope_hw_arm();
        return 1;
    }
    idx = scope_auto_target_channel();
    valid = scope_auto_measure_half_period(idx, &half_period);
    if (!valid) {
        for (uint8_t ch = 0; ch < 2u; ++ch) {
            if (ch != idx && (scope_auto_time_mask & (uint8_t)(1u << ch)) &&
                scope_auto_measure_half_period(ch, &half_period)) {
                ui.scope_trigger_source = (uint8_t)(ch + 1u);
                ui.scope_trigger_level = scope_channel_mid_raw(ch);
                valid = 1;
                break;
            }
        }
    }
#if LEGACY_RING_TRIGGER
    // Autoset thresholds refer to screen width, not the raw sample density.
    uint16_t width = scope_visible_sample_count();
    if (width > SCOPE_VISIBLE_SAMPLE_COUNT)
        half_period = ((uint32_t)half_period * SCOPE_VISIBLE_SAMPLE_COUNT + width / 2u) / width;
#endif
    if (valid &&
        half_period >= SCOPE_AUTO_HALFPERIOD_MIN &&
        half_period <= SCOPE_AUTO_HALFPERIOD_MAX) {
        return scope_auto_time_finish(1);
    }
    if ((!valid || half_period > SCOPE_AUTO_HALFPERIOD_MAX) &&
        ui.scope_timebase < SCOPE_AUTO_TIMEBASE_MAX &&
        scope_auto_time_steps_left) {
        --scope_auto_time_steps_left;
        ++ui.scope_timebase;
        scope_h_pos = 0;
        scope_h_value_pos = 0;
        scope_h_value_timebase = scope_safe_timebase();
        scope_cursor_time_sync_screen();
        scope_trigger_reset();
        scope_apply_settings();
        scope_hw_arm();
        return 1;
    }
    return scope_auto_time_finish(0);
}

static void scope_auto_setup_request(uint8_t mask) {
    mask &= 0x03u;
    if (!mask) {
        mask = (uint8_t)(ui.active_ch == 2u ? 0x02u : 0x01u);
    }
    mask = scope_auto_enabled_mask(mask);
    scope_auto_cancel();
    if (!mask) {
        return;
    }
    scope_auto_zero_active = 0;
    scope_auto_seed_ranges(mask);
    scope_auto_time_mask = mask;
    scope_auto_time_steps_left = SCOPE_AUTO_TIMEBASE_MAX;
    scope_auto_time_active = 1;
    ui.running = 1;
    ui.scope_display = SCOPE_DISPLAY_YT;
    ui.scope_trigger_mode = SCOPE_TRIGGER_AUTO;
    if ((ui.active_ch == 2u && (mask & 0x02u)) ||
        !(mask & 0x01u)) {
        ui.scope_trigger_source = 2u;
    } else {
        ui.scope_trigger_source = 1u;
    }
    scope_trigger_target_valid = 0;
    ui.scope_trigger_level = 128;
    ui.scope_timebase = 0;
    if ((mask & 0x03u) == 0x03u) {
        scope_ch_pos[0] = scope_clamp_channel_pos(0, 50);
        scope_ch_pos[1] = scope_clamp_channel_pos(1, -50);
    } else {
        scope_center_channel_zero(mask == 0x02u);
    }
    scope_h_pos = 0;
    scope_h_value_pos = 0;
    scope_h_value_timebase = scope_safe_timebase();
    scope_cursor_time_sync_screen();
    scope_trigger_reset();
    scope_apply_settings();
    scope_hw_arm();
}

// Find the interval of zero-marker positions that keeps both extremes on the grid.
// A single channel keeps 0 V centered; two channels prefer their separate lanes.
static uint8_t scope_auto_fit_channel(uint8_t idx) {
    int16_t height = (int16_t)scope_visible_grid_height();
    int16_t top = scope_visible_grid_top_y();
    int16_t base = scope_channel_base_center_for(idx);
    int32_t vdiv = (int32_t)scope_vdiv_mv_for_channel(idx);
    int32_t first = top + 2 + scope_mv_to_pixels(scope_raw_delta_mv(idx, scope_max_raw[idx]), vdiv, height);
    int32_t last = top + height - 3 + scope_mv_to_pixels(scope_raw_delta_mv(idx, scope_min_raw[idx]), vdiv, height);
    int32_t center = scope_visible_grid_mid_y();
    if (scope_ch_enabled[idx ^ 1u]) {
        int16_t delta = (int16_t)scope_avg_raw[idx] - 128;
        center = base + (delta * 7 + (delta >= 0 ? 6 : -6)) / 12;
        if (first <= last) {
            if (center < first) center = first;
            if (center > last) center = last;
        }
    }
    scope_ch_pos[idx] = scope_clamp_channel_pos(idx, (int16_t)(center - base));
    center = base + scope_ch_pos[idx];
    return center >= first && center <= last;
}

static uint8_t scope_auto_channel_tune_vdiv(uint8_t idx) {
    // Widen-only tuning cannot oscillate at gain boundaries or amplify noise.
    if (idx >= 2u || !scope_ch_enabled[idx]) {
        return 0;
    }
    uint8_t fits = scope_auto_fit_channel(idx);
    uint8_t pp = scope_channel_pp_raw(idx);
    uint8_t vdiv = scope_vdiv_ch[idx];
    uint8_t clipped = (uint8_t)(scope_min_raw[idx] <= SCOPE_AUTO_Y_CLIP_LOW ||
                                scope_max_raw[idx] >= SCOPE_AUTO_Y_CLIP_HIGH);

    if ((fits && !clipped && pp <= SCOPE_AUTO_Y_TARGET_MAX) ||
        !scope_auto_channel_steps_left[idx] || vdiv + 1u >= SCOPE_VDIV_COUNT) {
        return 0;
    }
    --scope_auto_channel_steps_left[idx];
    scope_auto_channel_stable_count[idx] = 0;
    scope_vdiv_ch[idx] = (uint8_t)(vdiv + 1u);
    if (idx == (ui.active_ch == 2u ? 1u : 0u)) {
        ui.scope_vdiv = scope_safe_vdiv();
        scope_cursor_level_sync_screen();
    }
    return 1;
}

static uint8_t scope_auto_channel_tune(uint8_t idx) {
    uint8_t changed = 0;

    if (idx >= 2u) {
        return 0;
    }
    changed = scope_auto_channel_tune_vdiv(idx);
    if (idx == scope_trigger_source_index()) {
        ui.scope_trigger_level = scope_channel_mid_raw(idx);
    }
    return changed;
}

static void scope_auto_channel_request(uint8_t mask) {
    mask = scope_auto_enabled_mask((uint8_t)(mask & 0x03u));
    scope_auto_cancel();
    if (!mask) {
        return;
    }
    scope_auto_zero_active = 0;
    ui.running = 1;
    scope_auto_seed_ranges(mask);
    scope_auto_channel_mask = mask;
    scope_apply_settings();
    scope_hw_arm();
}

static void scope_auto_channel_service(void) {
    uint8_t changed = 0;

    if (!scope_auto_channel_mask || !scope_frame_valid || scope_auto_last_frame == scope_frame_id) {
        return;
    }
    scope_auto_last_frame = scope_frame_id;
    scope_auto_channel_mask = scope_auto_enabled_mask(scope_auto_channel_mask);
    for (uint8_t ch = 0; ch < 2u; ++ch) {
        uint8_t bit = (uint8_t)(1u << ch);
        if (!(scope_auto_channel_mask & bit)) {
            continue;
        }
        if (scope_auto_channel_tune(ch)) {
            changed = 1;
        } else if (++scope_auto_channel_stable_count[ch] >= SCOPE_AUTO_STABLE_FRAMES) {
            scope_auto_channel_mask &= (uint8_t)~bit;
        }
    }
    scope_trace_invalidate();
    if (changed) {
        scope_apply_settings();
        scope_hw_arm();
    }
    if (!scope_auto_channel_mask) {
        scope_auto_cancel();
    }
}

static void scope_adjust_selected_param(int8_t dir) {
    scope_sanitize_state();

    if (ui.scope_param == SCOPE_PARAM_VIEW) {
        scope_cycle_display(dir);
    } else if (ui.scope_param == SCOPE_PARAM_ENABLE) {
        scope_toggle_active_channel_enabled();
    } else if (ui.scope_param == SCOPE_PARAM_PROBE) {
        scope_toggle_active_channel_probe();
    } else if (ui.scope_param == SCOPE_PARAM_GAIN) {
        scope_cycle_active_channel_vdiv(dir);
    } else if (ui.scope_param == SCOPE_PARAM_COUPLING) {
        scope_toggle_active_channel_coupling();
    } else if (ui.scope_param == SCOPE_PARAM_ZERO) {
        scope_adjust_active_channel_zero(dir);
    } else if (ui.scope_param == SCOPE_PARAM_POSITION) {
        scope_adjust_active_channel_pos(dir);
    } else if (ui.scope_param == SCOPE_PARAM_TIME) {
        scope_step_timebase(dir);
    } else if (ui.scope_param == SCOPE_PARAM_TRIGGER) {
        scope_cycle_trigger_mode(dir);
    } else if (ui.scope_param == SCOPE_PARAM_TRIG_SOURCE) {
        scope_cycle_trigger_source(dir);
    } else if (ui.scope_param == SCOPE_PARAM_TRIG_LEVEL) {
        scope_adjust_trigger_level(dir);
    } else if (ui.scope_param == SCOPE_PARAM_TRIG_TYPE) {
        scope_cycle_trigger_mode(dir);
    } else if (ui.scope_param == SCOPE_PARAM_TRIG_EDGE) {
        scope_toggle_trigger_edge();
    } else if (ui.scope_param == SCOPE_PARAM_MEASURE) {
        scope_step_measure_param(dir);
    } else if (ui.scope_cursor_mode == SCOPE_CURSOR_LEVEL) {
        scope_adjust_cursor(dir);
    } else {
        cycle_u8(&ui.scope_cursor_mode, SCOPE_CURSOR_COUNT, dir);
    }
}

static void scope_select_or_advance_param(uint8_t param) {
    if (ui.scope_trigger_menu && scope_param_is_trigger(param) && !scope_trigger_param_enabled(param)) return;
    if (param >= SCOPE_PARAM_COUNT) {
        param = SCOPE_PARAM_POSITION;
    }
    if (ui.scope_channel_menu && !scope_param_is_channel(param)) {
        ui.scope_channel_menu = 0;
    }
    if (ui.scope_trigger_menu && !scope_param_is_trigger(param)) {
        ui.scope_trigger_menu = 0;
    }
    if (ui.scope_param == param) {
        if (param == SCOPE_PARAM_CURSOR) {
            scope_cycle_cursor(1);
        } else if (param == SCOPE_PARAM_TRIGGER) {
            scope_open_trigger_menu(SCOPE_PARAM_TRIG_TYPE);
        } else if (param == SCOPE_PARAM_ENABLE) {
            scope_toggle_active_channel_enabled();
        } else if (param == SCOPE_PARAM_PROBE) {
            scope_toggle_active_channel_probe();
        } else if (param == SCOPE_PARAM_GAIN) {
            scope_cycle_active_channel_vdiv(1);
        } else if (param == SCOPE_PARAM_COUPLING) {
            scope_toggle_active_channel_coupling();
        } else if (param == SCOPE_PARAM_ZERO) {
            scope_adjust_active_channel_zero(1);
        } else if (param == SCOPE_PARAM_POSITION) {
            scope_adjust_active_channel_pos(1);
        } else if (param == SCOPE_PARAM_TIME) {
            scope_step_timebase(1);
        } else if (param == SCOPE_PARAM_TRIG_SOURCE) {
            scope_cycle_trigger_source(1);
        } else if (param == SCOPE_PARAM_TRIG_LEVEL) {
            scope_adjust_trigger_level(1);
        } else if (param == SCOPE_PARAM_TRIG_TYPE) {
            scope_cycle_trigger_mode(1);
        } else if (param == SCOPE_PARAM_TRIG_EDGE) {
            scope_toggle_trigger_edge();
        } else if (param == SCOPE_PARAM_MEASURE) {
            if (ui.scope_measure_menu) {
                scope_step_measure_param(1);
            } else {
                scope_open_measure_menu();
            }
        } else {
            scope_adjust_selected_param(1);
        }
    } else {
        ui.scope_param = param;
    }
}

static void primary_action(void) {
    if (ui.mode == UI_MODE_DMM) {
        dmm_step_group(DMM_GROUP_VOLTAGE, 1);
    } else if (ui.mode == UI_MODE_SCOPE) {
        scope_open_move_mode();
    } else {
        gen_cycle_wave(1);
        gen_apply();
    }
}

static void dmm_step_all_modes(int8_t dir) {
    uint8_t choice;
    uint8_t group = dmm_mode_group(ui.dmm_mode, &choice);
    if (group == DMM_GROUP_COUNT) {
        group = DMM_GROUP_VOLTAGE;
        choice = 0;
    } else if (dir > 0 && choice + 1u == dmm_groups[group].count) {
        cycle_u8(&group, DMM_GROUP_COUNT, dir);
        choice = 0;
    } else if (dir < 0 && choice == 0) {
        cycle_u8(&group, DMM_GROUP_COUNT, dir);
        choice = dmm_groups[group].count - 1u;
    } else {
        choice = (uint8_t)(choice + dir);
    }
    dmm_apply_selected_mode(dmm_groups[group].modes[choice]);
}

static void arb_load_waveform(void) {
    if (arb_file_index < arb_file_count()) {
        if (arb_load_file(arb_file_index, arb_samples, 2048)) {
            arb_sample_count = arb_file_sample_count(arb_file_index);
            if (arb_sample_count == 0) {
                arb_sample_count = 1;
            }
            siggen_set_arb_waveform(arb_samples, arb_sample_count);
            arb_loaded = 1;
            return;
        }
    }
    arb_sample_count = 0;
    arb_loaded = 0;
    siggen_set_arb_waveform(0, 0);
}

static uint8_t gen_adjust_current_value(int8_t dir, uint8_t repeat) {
    if (ui.gen_wave == SIGGEN_WAVE_ARBITRARY) {
        if (ui.gen_param == GEN_PARAM_WAVE) {
            gen_cycle_wave((int8_t)-dir);
            gen_apply();
            return 2;
        }
        if (repeat) {
            return 0;
        }
        if (ui.gen_param == GEN_PARAM_FREQ) {
            uint8_t count = arb_file_count();
            if (count > 0) {
                if (dir > 0) {
                    arb_file_index = (uint8_t)((arb_file_index + 1u) % count);
                } else {
                    arb_file_index = arb_file_index == 0 ? (uint8_t)(count - 1u) : (uint8_t)(arb_file_index - 1u);
                }
                arb_load_waveform();
                gen_apply();
            }
            return 2;
        }
        if (ui.gen_param == GEN_PARAM_DUTY) {
            return 0;
        }
    }
    if (ui.gen_param == GEN_PARAM_WAVE) {
        gen_cycle_wave((int8_t)-dir);
        gen_apply();
        return 2;
    }
    if (repeat) {
        return 0;
    }
    if (ui.gen_param == GEN_PARAM_DUTY) {
        gen_adjust_duty(dir);
        gen_schedule_deferred_apply();
        return 2;
    }
    if (ui.gen_param == GEN_PARAM_AMP) {
        gen_adjust_amp(dir);
        gen_schedule_deferred_apply();
        return 2;
    }

    gen_adjust_frequency(dir);
    gen_apply();
    return 2u; // the card shows the frequency, so it is redrawn with the row
}

static void adjust_current(int8_t dir, uint8_t repeat) {
    if (ui.mode == UI_MODE_DMM) {
        uint8_t group = dmm_mode_group(ui.dmm_mode, 0);
        if (repeat) return; // see ui_handle_horizontal_key
        dmm_step_group(group < DMM_GROUP_COUNT ? group : DMM_GROUP_VOLTAGE, dir);
    } else if (ui.mode == UI_MODE_SCOPE) {
        (void)repeat;
        scope_adjust_selected_param(dir);
    } else {
        (void)gen_adjust_current_value(dir, repeat);
    }
}

static void secondary_action(void) {
    if (ui.mode == UI_MODE_SCOPE) {
        scope_select_or_advance_param(SCOPE_PARAM_TIME);
    } else if (ui.mode == UI_MODE_DMM) {
        dmm_step_group(DMM_GROUP_TEST, 1);
    } else {
        gen_step_param(1);
    }
}

static void scope_channel_key(uint8_t channel) {
    uint8_t idx;

    if (channel < 1u || channel > 2u) {
        channel = 1;
    }
    idx = (uint8_t)(channel - 1u);
    if (ui.scope_channel_menu && ui.active_ch == channel) {
        ui.scope_channel_menu = 0;
        ui.softkeys_ms = 0;
        ui.scope_move_menu_ms = 0;
        return;
    }
    ui.active_ch = channel;
    ui.scope_cursor_sel = idx;
    scope_cursor_level_sync_screen();
    scope_clear_menus();
    ui.scope_channel_menu = 1;
    scope_transient_menu_touch();
    ui.scope_param = SCOPE_PARAM_ENABLE;
    softkeys_flash_for(SCOPE_CHANNEL_MENU_MS);
}

static void settings_cycle_startup(int8_t dir) {
    uint8_t value = ui_settings.startup_screen;

    if (value >= SETTINGS_START_COUNT) {
        value = SETTINGS_START_DMM;
    } else if (dir > 0) {
        value = value == SETTINGS_START_GEN ? SETTINGS_START_MENU : (uint8_t)(value + 1u);
    } else {
        value = value == SETTINGS_START_MENU ? SETTINGS_START_GEN : (uint8_t)(value - 1u);
    }

    ui_settings.startup_screen = value;
}

static void boot_export_progress(uint8_t percent) {
    if (percent < 100u && percent < ui.boot_export_percent + 5u) {
        return;
    }
    ui.boot_export_percent = percent;
    ui_render();
}

static void settings_adjust_current(int8_t dir) {
    uint8_t changed = 1;

    if (ui.settings_row == 0u) {
        cycle_u8(&ui_settings.beep_level, SETTINGS_LEVEL_COUNT, dir);
        board_buzzer_set_volume(beep_level_percent[ui_settings.beep_level]);
        if (ui_settings.beep_level) {
            beep_preview_requested = 1;
        }
    } else if (ui.settings_row == 1u) {
        cycle_u8(&ui_settings.brightness_level, SETTINGS_LEVEL_COUNT, dir);
        board_backlight_set_level(brightness_level_percent[ui_settings.brightness_level]);
    } else if (ui.settings_row == 2u) {
        settings_cycle_startup(dir);
    } else if (ui.settings_row == SETTINGS_ROW_SLEEP) {
        cycle_u8(&ui_settings.sleep_enabled, SETTINGS_SLEEP_COUNT, dir);
        ui.sleep_ms = 0;
        ui.sleep_due = 0;
    } else {
        (void)dir;
        changed = 0;
    }
    if (changed) {
        settings_note(&ui_settings);
    }
}

static void settings_move_vertical(int8_t dir) {
    uint8_t row = ui.settings_row;
    uint8_t col;
    uint8_t next;

    if (row >= SETTINGS_SELECTABLE_COUNT) {
        row = 0;
    }
    col = (uint8_t)(row % SETTINGS_GRID_COLUMNS);
    if (dir > 0) {
        next = (uint8_t)(row + SETTINGS_GRID_COLUMNS);
        if (next >= SETTINGS_SELECTABLE_COUNT) {
            next = col;
        }
        ui.settings_row = next;
    } else {
        if (row >= SETTINGS_GRID_COLUMNS) {
            ui.settings_row = (uint8_t)(row - SETTINGS_GRID_COLUMNS);
        } else {
            next = col;
            while ((uint8_t)(next + SETTINGS_GRID_COLUMNS) < SETTINGS_SELECTABLE_COUNT) {
                next = (uint8_t)(next + SETTINGS_GRID_COLUMNS);
            }
            ui.settings_row = next;
        }
    }
}

static void ui_render_gen_adjust_result(uint8_t render) {
    if (render == 2u) {
        ui_render_gen_preview_params();
    } else if (render == 1u) {
        ui_render_gen_params();
    }
}

static void ui_handle_horizontal_key(int8_t dir, uint8_t repeat) {
    if (ui.mode == UI_MODE_DMM) {
        if (repeat) return; // a held arrow must not race through the meter modes
        dmm_step_all_modes(dir);
        ui_render_local_change();
    } else if (ui.mode == UI_MODE_SCOPE) {
        if (ui.scope_move_mode) {
            scope_adjust_h_pos(dir);
        } else if (ui.scope_cursor_menu) {
            softkeys_flash();
            scope_step_cursor_menu(dir);
        } else if (ui.scope_measure_menu) {
            softkeys_flash();
            scope_step_measure_menu(dir);
        } else if (ui.scope_channel_menu || ui.scope_trigger_menu) {
            softkeys_flash();
            scope_step_param(dir);
        } else {
            scope_step_timebase(dir);
        }
        ui_render_mode_content();
    } else if (ui.mode == UI_MODE_GEN) {
        gen_advance_editor_or_param(dir);
        ui_render_gen_params();
    }
}

static void ui_handle_vertical_key(int8_t screen_dir, uint8_t repeat) {
    if (ui.mode == UI_MODE_SCOPE && !scope_any_menu_open()) {
        uint8_t ch = scope_direct_vdiv_channel();
        if (!repeat && ch < SETTINGS_SCOPE_CHANNEL_COUNT) {
            int range = (int)scope_vdiv_ch[ch] - screen_dir;
            if (range >= 0 && range < SCOPE_VDIV_COUNT) {
                scope_set_channel_vdiv(ch, (uint8_t)range);
                ui_render_mode_content();
            }
        }
        return;
    }
    if (ui.mode == UI_MODE_GEN) {
        ui_render_gen_adjust_result(gen_adjust_current_value(screen_dir, repeat));
        return;
    }

    if (ui.mode == UI_MODE_SCOPE && scope_softkey_menu_open()) {
        softkeys_flash();
    }
    if (ui.mode == UI_MODE_SCOPE && ui.scope_move_mode) {
        scope_adjust_active_channel_pos((int8_t)-screen_dir);
    } else if (ui.mode == UI_MODE_SCOPE && ui.scope_cursor_menu) {
        scope_adjust_cursor_menu_value(screen_dir, repeat);
    } else if (ui.mode == UI_MODE_SCOPE && ui.scope_measure_menu) {
        scope_adjust_measure_menu_item(screen_dir);
    } else {
        adjust_current((int8_t)-screen_dir, repeat);
    }
    ui_render_local_change();
}

static void ui_open_mode_menu_item(uint8_t index) {
    ui.boot_export_state = BOOT_EXPORT_UI_NONE;
    ui.boot_export_overlay_ms = 0;
    if (index > 3u) {
        index = 0;
    }
    ui.menu_index = index;
    if (index < 3u && index == (uint8_t)ui.mode) { // back to the running tool: keep its state
        ui.overlay = UI_OVERLAY_NONE;
        ui.chrome_visible = 0;
        if (ui.mode == UI_MODE_DMM) dmm_set_mode(dmm_wire_mode_for_ui(ui.dmm_mode)); // paused by the menu
    } else if (index < 3u) {
        ui_switch_mode((ui_mode_t)index);
    } else {
        ui.overlay = UI_OVERLAY_SETTINGS;
        ui.settings_row = 0;
        ui.reset_confirm = 0;
        settings_refresh_storage();
    }
}

static void ui_direct_mode(uint8_t index) {
    scope_clear_menus();
    ui.scope_move_menu_ms = 0;
    ui.scope_move_sel = SCOPE_MOVE_SEL_CHANNEL;
    dmm_pause_for_menu_overlay();
    ui.overlay = UI_OVERLAY_NONE;
    ui.chrome_visible = 0;
    ui_open_mode_menu_item(index);
}

static void ui_handle_menu_keys(uint32_t events) {
    if (ui.overlay == UI_OVERLAY_MODE_MENU) {
        if (events & KEY_MENU) {
            cycle_u8(&ui.menu_index, 4, 1);
            ui_render();
            return;
        }
        if (events & KEY_MOVE) {
            ui_open_mode_menu_item(0);
            ui_render();
            return;
        }
        if (events & KEY_F2) {
            ui_open_mode_menu_item(1);
            ui_render();
            return;
        }
        if (events & KEY_F3) {
            ui_open_mode_menu_item(2);
            ui_render();
            return;
        }
        if (events & KEY_F4) {
            ui_open_mode_menu_item(3);
            ui_render();
            return;
        }
        if (events & KEY_OK) {
            ui_open_mode_menu_item(ui.menu_index);
            ui_render();
            return;
        }
        if (events & KEY_RIGHT) {
            cycle_u8(&ui.menu_index, 4, 1);
            ui_render();
            return;
        }
        if (events & KEY_LEFT) {
            cycle_u8(&ui.menu_index, 4, -1);
            ui_render();
            return;
        }
        if (events & (KEY_UP | KEY_DOWN)) {
            // Two rows of two: up and down swap rows in the same column.
            ui.menu_index = (uint8_t)((ui.menu_index & 3u) ^ 2u);
            ui_render();
            return;
        }
        return;
    }

    if (ui.boot_export_state == BOOT_EXPORT_UI_CONFIRM) {
        if (events & KEY_REPEAT) {
            return;
        }
        if (events & KEY_MENU) {
            ui.boot_export_state = BOOT_EXPORT_UI_NONE;
        } else if (events & KEY_OK) {
            ui.boot_export_state = BOOT_EXPORT_UI_SAVING;
            ui.boot_export_percent = 0;
            ui_render();
            ui.boot_export_result = usb_msc_export_bootloader(FIRMWARE_VERSION_TEXT, boot_export_progress);
            ui.boot_export_state = BOOT_EXPORT_UI_RESULT;
            ui.boot_export_overlay_ms = 6000;
        }
        ui_render();
        return;
    }
    if (ui.reset_confirm) {
        if (events & KEY_REPEAT) {
            return;
        }
        if (events & KEY_MENU) {
            ui.reset_confirm = 0;
            ui_render();
        }
        return; // OK only counts when held: see ui_reset_hold_tick()
    }
    ui.boot_export_state = BOOT_EXPORT_UI_NONE;
    ui.boot_export_overlay_ms = 0;

    if (events & KEY_MENU) {
        dmm_pause_for_menu_overlay();
        ui.overlay = UI_OVERLAY_MODE_MENU;
        ui.menu_index = 3;
        ui_render();
        return;
    }

    if (events & KEY_RIGHT) {
        cycle_u8(&ui.settings_row, SETTINGS_SELECTABLE_COUNT, 1);
        ui_render();
        return;
    }
    if (events & KEY_LEFT) {
        cycle_u8(&ui.settings_row, SETTINGS_SELECTABLE_COUNT, -1);
        ui_render();
        return;
    }
    if (events & KEY_UP) {
        settings_move_vertical(-1);
        ui_render();
        return;
    }
    if (events & KEY_DOWN) {
        settings_move_vertical(1);
        ui_render();
        return;
    }
    if (events & (KEY_OK | KEY_AUTO)) {
        if (ui.settings_row == SETTINGS_BOOT_EXPORT_ROW) {
            if (events & KEY_OK) {
                ui.boot_export_state = BOOT_EXPORT_UI_CONFIRM;
            }
        } else if (ui.settings_row == SETTINGS_ROW_RESET) {
            if (events & KEY_OK) {
                ui.reset_confirm = 1;
                hold_confirm_start(&reset_hold);
            }
        } else {
            settings_adjust_current(1);
        }
        ui_render();
        return;
    }
}

// LEFT/RIGHT on the choice rows of the sweep/FM menu. Sweep and FM exclude each
// other, and a mode change is applied at once: switching off returns the output
// to the carrier instead of leaving it on the last swept frequency.
static void gen_sweep_menu_step_choice(int8_t step) {
    switch (gen_sweep_row_selected) {
        case 0:
            gen_sweep_mode = (uint8_t)((gen_sweep_mode + step + 3) % 3);
            if (gen_sweep_mode) {
                gen_fm_mode = 0;
                gen_fm_phase = 0;
            }
            break;
        case 4:
            gen_fm_mode = (uint8_t)((gen_fm_mode + step + 2) % 2);
            if (gen_fm_mode) {
                gen_sweep_mode = 0;
                gen_sweep_elapsed_ms = 0;
            }
            break;
        case 5:
            gen_fm_source = (uint8_t)((gen_fm_source + step + 3) % 3);
            return;
        default:
            return;
    }
    gen_apply();
}

static uint8_t ui_handle_keys_gen_sweep_menu(uint32_t events) {
    if (!gen_sweep_menu_active) {
        return 0;
    }

    if (events & KEY_SAVE_LONG) {
        capture_screenshot_now();
        return 1; 
    }

    if (events & KEY_OK) {
        if ((gen_sweep_row_selected == 1 || gen_sweep_row_selected == 2 || gen_sweep_row_selected == 3) && gen_sweep_mode == 0) {
            return 1;
        }
        if ((gen_sweep_row_selected == 5 || gen_sweep_row_selected == 6) && gen_fm_mode == 0) {
            return 1;
        }

        if (gen_sweep_row_selected == 1 || gen_sweep_row_selected == 2 || 
            gen_sweep_row_selected == 3 || gen_sweep_row_selected == 6) {
            ui_edit_digit_active = !ui_edit_digit_active;
            ui_edit_digit_index = 0;
        } else {
            ui_edit_digit_active = 0;
        }

        ui_render_local_change();
        return 1;
    }

    if (ui_edit_digit_active) {
        if (((gen_sweep_row_selected == 1 || gen_sweep_row_selected == 2 || gen_sweep_row_selected == 3) && gen_sweep_mode == 0) ||
            (gen_sweep_row_selected == 6 && gen_fm_mode == 0)) {
            ui_edit_digit_active = 0;
            ui_render_local_change();
            return 1;
        }

        uint32_t current_val;
        uint32_t multiplier = 1u;
        uint8_t *unit_ptr = 0;
        if (gen_sweep_row_selected == 1) {
            current_val = gen_sweep_ms;
        } else if (gen_sweep_row_selected == 2) {
            multiplier = gen_freq_unit_multiplier(sweep_start_unit);
            current_val = freq_clamp_display(siggen_sweep_start_hz, sweep_start_unit);
            unit_ptr = &sweep_start_unit;
        } else if (gen_sweep_row_selected == 3) {
            multiplier = gen_freq_unit_multiplier(sweep_stop_unit);
            current_val = freq_clamp_display(siggen_sweep_stop_hz, sweep_stop_unit);
            unit_ptr = &sweep_stop_unit;
        } else {
            current_val = gen_fm_freq_hz;
        }

        uint8_t max_edit_index = gen_sweep_row_selected == 6 ? 3u : 4u;
        uint32_t thousands = (current_val / 1000) % 10;
        uint32_t hundreds = (current_val / 100) % 10;
        uint32_t tens = (current_val / 10) % 10;
        uint32_t ones = current_val % 10;

        if (events & KEY_LEFT) {
            if (ui_edit_digit_index > 0) {
                ui_edit_digit_index--;
            } else {
                ui_edit_digit_index = max_edit_index;
            }
        } 
        else if (events & KEY_RIGHT) {
            if (ui_edit_digit_index < max_edit_index) {
                ui_edit_digit_index++;
            } else {
                ui_edit_digit_index = 0;
            }
        } 
        else if (events & (KEY_UP | KEY_DOWN)) {
            int8_t delta = (events & KEY_DOWN) ? 1 : -1;
            
            if (ui_edit_digit_index < 4) {
                if (ui_edit_digit_index == 0) thousands = (thousands + delta + 10) % 10;
                else if (ui_edit_digit_index == 1) hundreds = (hundreds + delta + 10) % 10;
                else if (ui_edit_digit_index == 2) tens = (tens + delta + 10) % 10;
                else if (ui_edit_digit_index == 3) ones = (ones + delta + 10) % 10;

                uint32_t new_val = (thousands * 1000) + (hundreds * 100) + (tens * 10) + ones;

                if (gen_sweep_row_selected == 1) {
                    if (new_val < 100) new_val = 100;
                    if (new_val > 9999) new_val = 9999;
                    gen_sweep_ms = (uint16_t)new_val;
                }
                else if (gen_sweep_row_selected == 2) {
                    if (new_val < 1) new_val = 1;
                    new_val *= multiplier;
                    if (new_val > GEN_MAX_FREQ_HZ) new_val = GEN_MAX_FREQ_HZ;
                    siggen_sweep_start_hz = new_val;
                }
                else if (gen_sweep_row_selected == 3) {
                    if (new_val < 1) new_val = 1;
                    new_val *= multiplier;
                    if (new_val > GEN_MAX_FREQ_HZ) new_val = GEN_MAX_FREQ_HZ;
                    siggen_sweep_stop_hz = new_val;
                }
                else if (gen_sweep_row_selected == 6) {
                    if (new_val < 1) new_val = 1;
                    if (new_val > SETTINGS_SIGGEN_FM_MAX_HZ) new_val = SETTINGS_SIGGEN_FM_MAX_HZ;
                    gen_fm_freq_hz = new_val;
                }
            } else if (unit_ptr) {
                int8_t new_unit = (int8_t)(*unit_ptr) + delta;
                if (new_unit < 0) new_unit = 0;
                if (new_unit > 2) new_unit = 2;
                *unit_ptr = (uint8_t)new_unit;
            }
        }
        ui_render_local_change();
        return 1;
    }

    if (events & KEY_DOWN) {
        if (gen_sweep_row_selected > 0) {
            gen_sweep_row_selected--;
        } else {
            gen_sweep_row_selected = 6;
        }
        ui_render_local_change();
        return 1;
    } 
    else if (events & KEY_UP) {
        if (gen_sweep_row_selected < 6) {
            gen_sweep_row_selected++;
        } else {
            gen_sweep_row_selected = 0;
        }
        ui_render_local_change();
        return 1;
    } 
    else if (events & (KEY_LEFT | KEY_RIGHT)) {
        gen_sweep_menu_step_choice((events & KEY_RIGHT) ? 1 : -1);
        ui_render_local_change();
        return 1;
    }

    if (events & KEY_MENU) {
        gen_sweep_menu_active = 0;
        ui_edit_digit_active = 0;
        ui_render(); 
        return 1;
    }

    return 1;
}

static uint8_t ui_handle_keys_math_menu(uint32_t events) {
    if (!ui_math_menu_visible) {
        return 0;
    }

    if (events & KEY_SAVE_LONG) {
        capture_screenshot_now();
        return 1;
    }

    uint8_t current_item;
    if (scope_fft_src == 4u) {
        current_item = bode_menu_order[scope_math_selected];
    } else {
        current_item = math_menu_order[scope_math_selected];
    }


    if (events & KEY_OK) {
        if (current_item == MENU_ITEM_BODE_START || 
            current_item == MENU_ITEM_BODE_STOP || 
            current_item == MENU_ITEM_BODE_STEPS) {
            ui_edit_digit_active = !ui_edit_digit_active;
            ui_edit_digit_index = 0;
        } else if (current_item == MENU_ITEM_BODE_SWEEP) {
            ui_edit_digit_active = 0;
            bode_begin_sweep();
        } else {
            ui_edit_digit_active = 0;
        }

        ui_render_local_change();
        return 1;
    }

    if (ui_edit_digit_active) {
        if (current_item != MENU_ITEM_BODE_START && 
            current_item != MENU_ITEM_BODE_STOP && 
            current_item != MENU_ITEM_BODE_STEPS) {
            ui_edit_digit_active = 0;
            ui_render_local_change();
            return 1;
        }

        uint32_t current_val;
        uint32_t multiplier = 1u;
        uint8_t *unit_ptr = 0;
        if (current_item == MENU_ITEM_BODE_START) {
            multiplier = gen_freq_unit_multiplier(bode_start_unit);
            current_val = freq_clamp_display(bode_start_hz, bode_start_unit);
            unit_ptr = &bode_start_unit;
        } else if (current_item == MENU_ITEM_BODE_STOP) {
            multiplier = gen_freq_unit_multiplier(bode_stop_unit);
            current_val = freq_clamp_display(bode_stop_hz, bode_stop_unit);
            unit_ptr = &bode_stop_unit;
        } else {
            current_val = bode_steps;
        }
        
        uint32_t thousands = (current_val / 1000) % 10;
        uint32_t hundreds  = (current_val / 100) % 10;
        uint32_t tens      = (current_val / 10) % 10;
        uint32_t ones      = current_val % 10;

        if (events & KEY_LEFT) {
            if (ui_edit_digit_index > 0) {
                ui_edit_digit_index--;
            } else {
                ui_edit_digit_index = (current_item == MENU_ITEM_BODE_STEPS) ? 3 : 4;
            }
        } 
        else if (events & KEY_RIGHT) {
            uint8_t max_idx = (current_item == MENU_ITEM_BODE_STEPS) ? 3 : 4;
            if (ui_edit_digit_index < max_idx) {
                ui_edit_digit_index++;
            } else {
                ui_edit_digit_index = 0;
            }
        } 
        else if (events & (KEY_UP | KEY_DOWN)) {
            int8_t delta = (events & KEY_DOWN) ? 1 : -1;
            
            if (ui_edit_digit_index < 4) {
                if (ui_edit_digit_index == 0) thousands = (thousands + delta + 10) % 10;
                else if (ui_edit_digit_index == 1) hundreds = (hundreds + delta + 10) % 10;
                else if (ui_edit_digit_index == 2) tens = (tens + delta + 10) % 10;
                else if (ui_edit_digit_index == 3) ones = (ones + delta + 10) % 10;

                uint32_t new_val = (thousands * 1000) + (hundreds * 100) + (tens * 10) + ones;

                if (current_item == MENU_ITEM_BODE_START) {
                    if (new_val < 1) new_val = 1;
                    new_val *= multiplier;
                    if (new_val > GEN_MAX_FREQ_HZ) new_val = GEN_MAX_FREQ_HZ;
                    bode_start_hz = new_val;
                } else if (current_item == MENU_ITEM_BODE_STOP) {
                    if (new_val < 1) new_val = 1;
                    new_val *= multiplier;
                    if (new_val > GEN_MAX_FREQ_HZ) new_val = GEN_MAX_FREQ_HZ;
                    bode_stop_hz = new_val;
                } else {
                    bode_steps = bode_clamp_steps(new_val);
                }
            } else if (unit_ptr) {
                int8_t new_unit = (int8_t)(*unit_ptr) + delta;
                if (new_unit < 0) new_unit = 0;
                if (new_unit > 2) new_unit = 2;
                *unit_ptr = (uint8_t)new_unit;
            }
        }
        ui_render_local_change();
        return 1;
    }

    if (events & KEY_UP) {
        math_menu_step_selected(1); 
        ui_render_local_change();
        return 1;
    }
    else if (events & KEY_DOWN) {
        math_menu_step_selected(-1);
        ui_render_local_change();
        return 1;
    }
    else if (events & (KEY_LEFT | KEY_RIGHT)) {
        int8_t step = (events & KEY_RIGHT) ? 1 : -1;

#if LEGACY_RING_TRIGGER
        uint8_t was_peak = scope_peak_active();
        if (scope_frame_held() && ((scope_frame_peak && current_item == MENU_ITEM_PLOT) ||
            ((scope_frame_peak || scope_record_channel) && current_item == MENU_ITEM_MATH_MODE))) return 1;
#endif
        switch (current_item) {
            case MENU_ITEM_PLOT:
                if (scope_record_channel && scope_frame_held()) {
                    // A frozen single-channel bank can still be inspected in FFT.
                    scope_fft_src = scope_fft_src == scope_record_channel ? 0 : scope_record_channel;
                } else if (step > 0) {
                    if (scope_fft_src < 4) ++scope_fft_src; else scope_fft_src = 0;
                } else {
                    if (scope_fft_src > 0) --scope_fft_src; else scope_fft_src = 4;
                }
                ui.scope_display = (scope_fft_src == 3) ? SCOPE_DISPLAY_XY : SCOPE_DISPLAY_YT;
                break;

            case MENU_ITEM_MATH_MODE:
                scope_math_mode = !scope_math_mode;
                break;

            case MENU_ITEM_MATH_OP:
                if (scope_math_mode) {
                    scope_math_op = (uint8_t)((scope_math_op + step + 3) % 3);
                }
                break;

            case MENU_ITEM_FFT_WINDOW:
                if (scope_fft_src == 1 || scope_fft_src == 2) {
                    scope_fft_window = (uint8_t)((scope_fft_window + step + 4) % 4);
                }
                break;

            case MENU_ITEM_FFT_DISPLAY:
                if (scope_fft_src == 1 || scope_fft_src == 2) {
                    scope_fft_display = (uint8_t)((scope_fft_display + step + 3) % 3);
                }
                break;

            case MENU_ITEM_HIDE_TRACES:
                scope_hide_traces = (uint8_t)((scope_hide_traces + step + 4) % 4);
                break;
#if LEGACY_RING_TRIGGER
            case MENU_ITEM_ACQUISITION:
                if (!scope_frame_held()) scope_peak_requested ^= 1u;
                break;
#endif

            case MENU_ITEM_BODE_STEPS:
                break;
        }
#if LEGACY_RING_TRIGGER
        if (!scope_frame_held() && scope_record_channel != scope_desired_channel()) {
            scope_apply_settings();
        } else if (was_peak != scope_peak_active() && !scope_frame_held()) {
            scope_frame_valid = scope_frame_peak = 0;
            scope_trigger_reset();
            scope_trace_invalidate();
        }
#endif
        ui_render_local_change();
        return 1;
    }
    else if (events & KEY_MENU) {
        ui_math_menu_visible = 0;
        ui_edit_digit_active = 0;

        ui_settings.scope_math_mode = scope_math_mode; 
        ui_settings.scope_math_op = scope_math_op;
        ui_settings.scope_fft_window = scope_fft_window;
        ui_settings.scope_fft_display = scope_fft_display;
        ui_settings.scope_math_selected = scope_math_selected;
        ui_settings.bode_start_hz = bode_start_hz;
        ui_settings.bode_stop_hz = bode_stop_hz;
        ui_settings.bode_steps = bode_steps;

        if (scope_fft_src == 4u && bode_is_sweeping) {
            scope_fft_src_menu_saved = scope_fft_src;
            ui_settings.scope_fft_src = scope_fft_src;
            ui_settings.scope_hide_traces = scope_hide_traces;
            settings_note(&ui_settings);
            settings_flush();
            
            ui_render_local_change(); 
        } else {
            scope_fft_src_apply_from(scope_fft_src_menu_saved, scope_fft_src);
            scope_fft_src_menu_saved = scope_fft_src;
            ui_settings.scope_fft_src = scope_fft_src;
            ui_settings.scope_hide_traces = scope_hide_traces;

            settings_note(&ui_settings);
            settings_flush();
        }
    }

    return 1;
}

static void ui_dispatch_keys(uint32_t events, uint8_t from_panel) {
    ui.idle_ms = 0;
    ui.sleep_ms = 0;
    ui.sleep_due = 0;

    if (events == 0) return;
    if (scope_auto_zero_active && ui.mode == UI_MODE_SCOPE) {
        if (events & KEY_MENU) {
            scope_cal_finish(0);
            scope_cal.result_ms = 0;
            ui_render();
        }
        return;
    }

    if (ui.overlay == UI_OVERLAY_SETTINGS && ui.boot_export_state == BOOT_EXPORT_UI_CONFIRM) {
        ui_handle_menu_keys(events);
        return;
    }

    if (gen_sweep_menu_active && ui_handle_keys_gen_sweep_menu(events)) {
        return;
    }
    if (ui_math_menu_visible && ui_handle_keys_math_menu(events)) {
        return;
    }

    if (ui_math_menu_visible && (ui.mode != UI_MODE_SCOPE || ui.overlay != UI_OVERLAY_NONE)) {
        ui_math_menu_visible = 0;
    }

    if ((events & KEY_CH1_LONG) &&
        ui.mode == UI_MODE_SCOPE &&
        ui.overlay == UI_OVERLAY_NONE &&
        (!scope_any_menu_open() || ui_math_menu_visible)) {
        ui_math_menu_visible = !ui_math_menu_visible;
        if (ui_math_menu_visible) {
            scope_math_mode = ui_settings.scope_math_mode;
            scope_math_op = ui_settings.scope_math_op;
            scope_fft_src = ui_settings.scope_fft_src;
            scope_fft_src_menu_saved = scope_fft_src;
            scope_math_selected = ui_settings.scope_math_selected;
            scope_fft_window = ui_settings.scope_fft_window;
            scope_fft_display = ui_settings.scope_fft_display;
            scope_hide_traces = ui_settings.scope_hide_traces;
            bode_start_hz = ui_settings.bode_start_hz;
            bode_stop_hz = ui_settings.bode_stop_hz;
            freq_sync_display_unit(&bode_start_unit, bode_start_hz);
            freq_sync_display_unit(&bode_stop_unit, bode_stop_hz);
            bode_steps = bode_clamp_steps(ui_settings.bode_steps);
            if (scope_fft_src == 3) {
                ui.scope_display = SCOPE_DISPLAY_XY; 
            } else {
                ui.scope_display = SCOPE_DISPLAY_YT;
            }
        }
        ui_render_local_change();
        return; 
    }

    if (gen_sweep_menu_active && (ui.mode != UI_MODE_GEN || ui.overlay != UI_OVERLAY_NONE)) {
        gen_sweep_menu_active = 0;
        ui_edit_digit_active = 0;
        gen_sweep_row_selected = 0;
    }

    if ((events & KEY_CH1_LONG) && ui.mode == UI_MODE_GEN && !gen_sweep_menu_active) {
        gen_sweep_menu_active = 1;
        gen_sweep_row_selected = 0;
        ui_edit_digit_active = 0;
        ui_edit_digit_index = 0;

        ui_render_local_change();
        return;
    }

    if (events & KEY_SAVE_LONG) {
        capture_screenshot_now();
        return;
    }

    if (events & KEY_MOVE_LONG) {
        ui_direct_mode(0);
        ui_render();
        return;
    }
    if (events & KEY_F2_LONG) {
        ui_direct_mode(1);
        ui_render();
        return;
    }
    if (events & KEY_F3_LONG) {
        ui_direct_mode(2);
        ui_render();
        return;
    }
    if (events & KEY_F4_LONG) {
        ui_direct_mode(3);
        ui_render();
        return;
    }

    if (ui.overlay != UI_OVERLAY_NONE) {
        ui_handle_menu_keys(events);
        return;
    }

    if ((events & KEY_AUTO_LONG) && ui.mode == UI_MODE_SCOPE) {
        scope_auto_zero_begin(scope_auto_zero_long_mask());
        ui_render();
        return;
    }

    if (ui.mode == UI_MODE_SCOPE && scope_any_menu_open()) {
        scope_transient_menu_touch();
    }

    if (events & KEY_MENU) {
        scope_clear_menus();
        ui.scope_move_menu_ms = 0;
        ui.scope_move_sel = SCOPE_MOVE_SEL_CHANNEL;
        dmm_pause_for_menu_overlay();
        ui.overlay = UI_OVERLAY_MODE_MENU;
        ui.menu_index = (uint8_t)ui.mode;
        if (ui.menu_index >= 4u) {
            ui.menu_index = 0;
        }
        ui.chrome_visible = 1;
        ui_render();
        return;
    }

    if (events & KEY_RIGHT) {
        ui_handle_horizontal_key(1, (events & KEY_REPEAT) != 0);
        return;
    }
    if (events & KEY_LEFT) {
        ui_handle_horizontal_key(-1, (events & KEY_REPEAT) != 0);
        return;
    }
    if (events & KEY_MOVE) {
        softkeys_flash();
        if (ui.mode == UI_MODE_GEN) {
            gen_select_param(GEN_PARAM_WAVE);
            ui_render_gen_params();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_cursor_menu) {
            scope_select_cursor_menu_item(SCOPE_CURSOR_MENU_MODE);
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_measure_menu) {
            scope_select_measure_menu_item(SCOPE_MEASURE_MENU_CH1);
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_move_mode) {
            scope_move_key_in_menu();
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && !ui.scope_channel_menu && !ui.scope_trigger_menu &&
                   !ui.scope_cursor_menu) {
            scope_open_move_mode();
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_channel_menu) {
            scope_select_or_advance_param(SCOPE_PARAM_ENABLE);
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_trigger_menu) {
            scope_select_or_advance_param(SCOPE_PARAM_TRIG_SOURCE);
            ui_render_local_change();
        } else {
            primary_action();
            ui_render_local_change();
        }
        return;
    }
    if (events & KEY_F2) {
        softkeys_flash();
        if (ui.mode == UI_MODE_GEN) {
            gen_select_or_advance_param(GEN_PARAM_FREQ);
            ui_render_gen_params();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_measure_menu) {
            scope_select_measure_menu_item(SCOPE_MEASURE_MENU_VALUE);
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_move_mode) {
            ui.scope_move_sel = SCOPE_MOVE_SEL_Y;
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_channel_menu) {
            scope_select_or_advance_param(SCOPE_PARAM_PROBE);
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_trigger_menu) {
            scope_select_or_advance_param(SCOPE_PARAM_TRIG_EDGE);
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_cursor_menu) {
            scope_close_cursor_menu();
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE) {
            scope_open_cursor_menu();
            ui_render_local_change();
        } else {
            secondary_action();
            ui_render_local_change();
        }
        return;
    }
    if (events & KEY_AUTO) {
        if (ui.mode == UI_MODE_DMM) {
            dmm_apply_selected_mode(DMM_MODE_AUTO);
        } else if (ui.mode == UI_MODE_SCOPE) {
            if (ui.scope_param == SCOPE_PARAM_ZERO) {
                scope_auto_zero_begin((uint8_t)(ui.active_ch == 2u ? 0x02u : 0x01u));
            } else if (ui.scope_trigger_menu) {
                uint8_t idx = scope_trigger_source_index();
                if (scope_frame_valid && ui.scope_trigger_mode != SCOPE_TRIGGER_FREE) {
                    scope_trigger_target_valid = 0;
                    ui.scope_trigger_level = scope_channel_mid_raw(idx);
                }
            } else if (ui.scope_channel_menu) {
                scope_auto_channel_request((uint8_t)(ui.active_ch == 2u ? 0x02u : 0x01u));
            } else {
                uint8_t mask = (uint8_t)((scope_ch_enabled[0] ? 0x01u : 0u) |
                                         (scope_ch_enabled[1] ? 0x02u : 0u));
                if (!mask) {
                    mask = (uint8_t)(ui.active_ch == 2u ? 0x02u : 0x01u);
                }
                scope_auto_setup_request(mask);
            }
        } else {
            gen_select_or_advance_param(GEN_PARAM_DUTY);
        }
        if (ui.mode == UI_MODE_GEN) {
            ui_render_gen_params();
        } else {
            ui_render_local_change();
        }
        return;
    }
    if (events & KEY_F3) {
        softkeys_flash();
        if (ui.mode == UI_MODE_DMM) {
            dmm_step_group(DMM_GROUP_SENSE, 1);
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_GEN) {
            gen_select_or_advance_param(GEN_PARAM_DUTY);
            ui_render_gen_params();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_move_mode) {
            ui.scope_move_sel = SCOPE_MOVE_SEL_X;
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_cursor_menu) {
            scope_select_cursor_menu_item(SCOPE_CURSOR_MENU_FIRST);
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_measure_menu) {
            scope_select_measure_menu_item(SCOPE_MEASURE_MENU_CH2);
            ui_render_local_change();
        } else if (ui.scope_channel_menu) {
            scope_select_or_advance_param(SCOPE_PARAM_COUPLING);
            ui_render_local_change();
        } else if (ui.scope_trigger_menu) {
            scope_close_trigger_menu();
            ui_render_local_change();
        } else {
            scope_open_trigger_menu(SCOPE_PARAM_TRIG_TYPE);
            ui_render_local_change();
        }
        return;
    }
    if (events & KEY_OK) {
        if (ui.mode == UI_MODE_DMM) {
            dmm_toggle_hold();
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE) {
            ui_scope_set_running(!ui.running);
        } else {
            ui.running ^= 1u;
            if (ui.mode == UI_MODE_GEN) {
                gen_running = ui.running ? 1u : 0u;
                gen_user_enabled = gen_running;
                gen_apply();
            }
            ui_render_mode_content();
        }
        return;
    }
    if (events & (KEY_UP | KEY_DOWN)) {
        int8_t screen_dir = events & KEY_UP ? -1 : 1;
        // The common board map reports the upper panel arrow as KEY_DOWN.
        // CDC directions are logical. Correct the panel's voltage-axis edits
        // without changing menu navigation or the horizontal time position.
        if (from_panel && ui.mode == UI_MODE_SCOPE &&
            (!scope_any_menu_open() || ui.scope_move_mode ||
             (ui.scope_channel_menu && ui.scope_param == SCOPE_PARAM_GAIN) ||
             (ui.scope_trigger_menu && ui.scope_param == SCOPE_PARAM_TRIG_LEVEL)))
            screen_dir = -screen_dir;
        ui_handle_vertical_key(screen_dir, (events & KEY_REPEAT) != 0);
        return;
    }
    if (events & KEY_CH1) {
        if (ui.mode == UI_MODE_SCOPE) {
            scope_channel_key(1);
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_DMM) {
            dmm_reset_statistics();
            ui_render_dmm_reading();
        }
        return;
    }
    if (events & KEY_CH2) {
        if (ui.mode == UI_MODE_SCOPE) {
            scope_channel_key(2);
            ui_render_local_change();
        }
        return;
    }
    if (events & KEY_F4) {
        softkeys_flash();
        if (ui.mode == UI_MODE_DMM) {
            dmm_step_group(DMM_GROUP_CURRENT, 1);
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_GEN) {
            gen_select_or_advance_param(GEN_PARAM_AMP);
            ui_render_gen_params();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_move_mode) {
            scope_select_or_reset_move_zero();
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_measure_menu) {
            scope_close_measure_menu();
            ui_render_local_change();
        } else if (ui.mode == UI_MODE_SCOPE && ui.scope_cursor_menu) {
            scope_select_cursor_menu_item(SCOPE_CURSOR_MENU_SECOND);
            ui_render_local_change();
        } else if (ui.scope_channel_menu) {
            scope_select_or_advance_param(SCOPE_PARAM_GAIN);
            ui_render_local_change();
        } else if (ui.scope_trigger_menu) {
            scope_select_or_advance_param(SCOPE_PARAM_TRIG_LEVEL);
            ui_render_local_change();
        } else {
            scope_open_measure_menu();
            ui_render_local_change();
        }
        return;
    }
    if (events & KEY_SAVE) {
        if (ui.mode == UI_MODE_DMM) {
            dmm_toggle_relative();
            ui_render_local_change();
        } else {
            if (ui.mode == UI_MODE_SCOPE) {
                ui.scope_afterglow ^= 1u;
                if (!ui.scope_afterglow) {
                    scope_after_valid[0] = 0;
                    scope_after_valid[1] = 0;
                }
            }
            ui_render_local_change();
        }
    }
}

void ui_handle_keys(uint32_t events) {
    ui_dispatch_keys(events, 1);
}

static uint8_t dmm_accumulate_reading(uint8_t changed) {
    uint8_t valid = dmm_stats.valid;
    int32_t min = dmm_stats.run.min, max = dmm_stats.run.max;
    int32_t avg = dmm_running_mean(&dmm_stats.run);
    dmm_stats_update();
    return changed || valid != dmm_stats.valid || (dmm_stats.valid &&
        (min != dmm_stats.run.min || max != dmm_stats.run.max || avg != dmm_running_mean(&dmm_stats.run)));
}

void ui_dmm_measurement_updated(uint8_t changed) {
    if (ui.mode == UI_MODE_DMM && dmm_accumulate_reading(changed) && ui.overlay == UI_OVERLAY_NONE) {
        ui_render_dmm_reading();
    }
}

uint8_t ui_consume_beep_preview(void) {
    uint8_t requested = beep_preview_requested;
    beep_preview_requested = 0;
    return requested;
}

uint8_t ui_auto_sleep_due(void) {
    return ui.sleep_due;
}

static uint32_t settings_sleep_timeout_ms(void) {
    static const uint32_t timeouts_ms[SETTINGS_SLEEP_COUNT] = {
        0u,
        10u * 60u * 1000u,
        20u * 60u * 1000u,
        30u * 60u * 1000u,
    };
    uint8_t sleep = ui_settings.sleep_enabled;
    if (sleep >= SETTINGS_SLEEP_COUNT) {
        return 0;
    }
    return timeouts_ms[sleep];
}

uint8_t ui_diode_beep_enabled(void) {
    return ui.mode == UI_MODE_DMM && ui.overlay == UI_OVERLAY_NONE && ui.dmm_mode == DMM_MODE_DIODE;
}

uint8_t ui_live_beep_enabled(void) {
    return ui.mode == UI_MODE_DMM && ui.overlay == UI_OVERLAY_NONE && ui.dmm_mode == DMM_MODE_LIVE;
}

void ui_set_live_wire_detected(uint8_t detected) {
    detected = detected ? 1u : 0u;
    if (dmm_live_wire_alert == detected) {
        return;
    }
    dmm_live_wire_alert = detected;
    if (ui.mode == UI_MODE_DMM && ui.overlay == UI_OVERLAY_NONE) {
        ui_render_dmm_reading();
    }
}

void ui_set_load_sample(uint32_t active_ticks, uint32_t idle_ticks) {
    uint32_t total = active_ticks + idle_ticks;
    if (!total) {
        return;
    }

    uint8_t load = (uint8_t)((active_ticks * 100u + total / 2u) / total);
    if (load > 100u) {
        load = 100;
    }
    ui_load_pct = (uint8_t)(((uint16_t)ui_load_pct * 3u + load + 2u) / 4u);
    if (idle_ticks && ui_last_render_ticks) {
        uint32_t render_x10 = (ui_last_render_ticks * 200u + idle_ticks / 2u) / idle_ticks;
        ui_render_ms_x10 = render_x10 > 999u ? 999u : (uint16_t)render_x10;
    }
    if (load > ui_load_peak_pct) {
        ui_load_peak_pct = load;
    } else if (ui_load_peak_pct > ui_load_pct + 1u) {
        ui_load_peak_pct--;
    } else {
        ui_load_peak_pct = ui_load_pct;
    }
}

static void scope_stream_telemetry(uint32_t elapsed_ms) {
    enum { STREAM_INTERVAL_MS = 66, STREAM_INACTIVE_MS = 250 };
    static uint16_t scope_stream_acc_ms;
    if (ui.mode != UI_MODE_SCOPE || !usb_cdc_is_configured()) {
        scope_stream_acc_ms = 0;
        scope_stream_active = 0;
        return;
    }

    scope_stream_acc_ms += elapsed_ms < STREAM_INACTIVE_MS ? elapsed_ms : STREAM_INACTIVE_MS;
    if (scope_stream_acc_ms < STREAM_INTERVAL_MS) {
        return;
    }
    usb_cdc_stream_t stream = usb_cdc_stream_state();
    if (stream == USB_CDC_STREAM_BLOCKED) {
        if (scope_stream_acc_ms >= STREAM_INACTIVE_MS) {
            scope_stream_acc_ms = STREAM_INACTIVE_MS;
            scope_stream_active = 0;
        }
        return;
    }
    scope_stream_active = stream == USB_CDC_STREAM_READY;
    scope_stream_acc_ms = 0;

    // 1. Meta packet: $SCOPE,<tb>,<v1>,<v2>,<f1>,<vpp1>,<f2>,<vpp2>,<run>,<ch1_en>,<ch2_en>\r\n
    char meta[128];
    uint16_t mpos = 0;
    const char *p = "$SCOPE,";
    while (*p) meta[mpos++] = *p++;

    const char *tb = scope_timebase_chip_label();
    while (*tb) meta[mpos++] = *tb++;
    meta[mpos++] = ',';

    const char *v1 = scope_vdiv_chip_label_for_channel(0);
    while (*v1) meta[mpos++] = *v1++;
    meta[mpos++] = ',';

    const char *v2 = scope_vdiv_chip_label_for_channel(1);
    while (*v2) meta[mpos++] = *v2++;
    meta[mpos++] = ',';

    char num_buf[16];
    uint8_t ch1_ok = scope_frame_valid && scope_ch_enabled[0];
    uint32_t f1 = ch1_ok ? (uint32_t)(scope_readout_frequency(0) + 0.5f) : 0;
    uint32_t vpp1 = ch1_ok ? scope_readout_vpp(0) : 0;

    scope_format_u32(num_buf, f1);
    p = num_buf;
    while (*p) meta[mpos++] = *p++;
    meta[mpos++] = ',';

    scope_format_u32(num_buf, vpp1);
    p = num_buf;
    while (*p) meta[mpos++] = *p++;
    meta[mpos++] = ',';

    uint8_t ch2_ok = scope_frame_valid && scope_ch_enabled[1];
    uint32_t f2 = ch2_ok ? (uint32_t)(scope_readout_frequency(1) + 0.5f) : 0;
    uint32_t vpp2 = ch2_ok ? scope_readout_vpp(1) : 0;

    scope_format_u32(num_buf, f2);
    p = num_buf;
    while (*p) meta[mpos++] = *p++;
    meta[mpos++] = ',';

    scope_format_u32(num_buf, vpp2);
    p = num_buf;
    while (*p) meta[mpos++] = *p++;
    meta[mpos++] = ',';

    meta[mpos++] = ui.running ? '1' : '0';
    meta[mpos++] = ',';
    meta[mpos++] = scope_ch_enabled[0] ? '1' : '0';
    meta[mpos++] = ',';
    meta[mpos++] = scope_ch_enabled[1] ? '1' : '0';
    meta[mpos++] = '\r';
    meta[mpos++] = '\n';

    usb_cdc_send_bytes((const uint8_t *)meta, mpos);
    if (!scope_stream_active || !scope_frame_valid) return;

    // 2. Waveforms
    static const char hex_digits[] = "0123456789ABCDEF";
    // The 300-point trace is a viewport, not the acquisition buffer. In
    // triggered zoom, match the LCD's fractional origin on both channels.
    // Cost: 610 bytes per channel per frame, ~19 kB/s with both channels at
    // 15 frames/s -- about a third of what USB CDC carries.
    enum { SCOPE_STREAM_POINTS = SCOPE_VISIBLE_SAMPLE_COUNT };
    static char wave_buf[8 + SCOPE_STREAM_POINTS * 2 + 3];
    uint8_t slow_roll = scope_slow_roll_active();
    uint16_t r_count = scope_slow_roll_count;
    scope_plot_window_t window;
    if (!slow_roll) window = scope_plot_window();

    for (uint8_t ch = 0; ch < 2u; ++ch) {
        if (!scope_ch_enabled[ch]) continue;

        uint16_t wpos = 0;
        wave_buf[wpos++] = '$';
        wave_buf[wpos++] = 'W';
        wave_buf[wpos++] = 'A';
        wave_buf[wpos++] = 'V';
        wave_buf[wpos++] = 'E';
        wave_buf[wpos++] = ',';
        wave_buf[wpos++] = (char)('1' + ch);
        wave_buf[wpos++] = ',';

#if LEGACY_RING_TRIGGER
        scope_peak_t pair = {0};
#endif
        for (uint16_t i = 0; i < SCOPE_STREAM_POINTS; ++i) {
            uint8_t sample;
            if (slow_roll) {
                // Keep the time axis and trigger column intact. The fixed-size
                // byte protocol has no gap marker, so pad empty columns at zero.
                int pos = (int)i - scope_roll_display_offset;
                sample = pos >= 0 && pos < r_count ? scope_slow_roll_raw_at(ch, (uint16_t)pos) : 128;
#if LEGACY_RING_TRIGGER
            } else if (scope_frame_peak) {
                if (!(i & 1u)) pair = scope_peak_bin(window, ch, i / 2u, SCOPE_STREAM_POINTS / 2u);
                sample = (i & 1u) ? pair.hi : pair.lo;
#endif
            } else {
                sample = scope_plot_raw(window, i, ch, SCOPE_STREAM_POINTS - 1u,
                                        scope_trigger_locked && scope_crossing_q12 >= 0);
            }
            wave_buf[wpos++] = hex_digits[(sample >> 4) & 0x0F];
            wave_buf[wpos++] = hex_digits[sample & 0x0F];
        }

        wave_buf[wpos++] = '\r';
        wave_buf[wpos++] = '\n';

        usb_cdc_send_bytes((const uint8_t *)wave_buf, wpos);
    }
}

// Factory reset waits for OK to be held for RESET_HOLD_MS; a double press must
// not erase settings and calibration. The bar in the dialog shows the hold.
static void ui_reset_hold_tick(uint32_t elapsed_ms) {
    uint8_t before = hold_confirm_percent(&reset_hold, RESET_HOLD_MS);

    if (ui.overlay != UI_OVERLAY_SETTINGS || !ui.reset_confirm) {
        return;
    }
    if (hold_confirm_tick(&reset_hold, (input_read_keys() & KEY_OK) != 0, elapsed_ms, RESET_HOLD_MS)) {
        gen_stop();
        settings_factory_reset();
        // Reboot rather than try to unwind the live state by hand:
        // ui_init() reads the settings once into static variables that
        // nothing else re-reads, so only a restart is honest here.
        board_reboot();
    } else if (hold_confirm_percent(&reset_hold, RESET_HOLD_MS) != before) {
        ui_render();
    }
}

void ui_tick(uint32_t elapsed_ms) {
    uint8_t rendered = 0;
    if (scope_readouts.delay_ms) scope_elapse_readouts(elapsed_ms);
    if (fft_result.label_ms)
        fft_result.label_ms = elapsed_ms < fft_result.label_ms ? fft_result.label_ms - elapsed_ms : 0;

    if (keys_injected) {
        uint32_t events = keys_injected;
        keys_injected = 0;
        ui_dispatch_keys(events, 0);
    }

    if (screenshot_requested) {
        screenshot_requested = 0;
        capture_screenshot_now();
    }

    uint8_t battery_changed = 0;
    fw_update_status_t fw_status;
    uint32_t sleep_timeout_ms = settings_sleep_timeout_ms();

    if (sleep_timeout_ms) {
        uint32_t sleep_next = ui.sleep_ms + elapsed_ms;
        if (sleep_next >= sleep_timeout_ms) {
            ui.sleep_ms = sleep_timeout_ms;
            ui.sleep_due = 1;
        } else {
            ui.sleep_ms = sleep_next;
        }
    } else {
        ui.sleep_ms = 0;
        ui.sleep_due = 0;
    }

    uint32_t charger_next = (uint32_t)ui.charger_ms + elapsed_ms;
    if (charger_next >= CHARGER_POLL_MS) {
        ui.charger_ms = 0;
        battery_update_charging_status();
        battery_changed = battery_snapshot_changed();
    } else {
        ui.charger_ms = (uint16_t)charger_next;
    }

    uint32_t battery_next = (uint32_t)ui.battery_ms + elapsed_ms;
    if (battery_next >= BATTERY_MEASURE_MS) {
        ui.battery_ms = 0;
        battery_update();
        battery_changed = (uint8_t)(battery_snapshot_changed() || battery_changed);
    } else {
        ui.battery_ms = (uint16_t)battery_next;
    }


    fw_update_status(&fw_status);
    uint8_t fw_update_changed = ui_fw_update_overlay_tick(&fw_status, elapsed_ms);

    if (ui.screenshot_overlay_ms) {
        if (elapsed_ms >= ui.screenshot_overlay_ms) {
            ui.screenshot_overlay_ms = 0;
            ui_render();
            rendered = 1;
        } else {
            ui.screenshot_overlay_ms = (uint16_t)(ui.screenshot_overlay_ms - elapsed_ms);
        }
    }

    if (ui.boot_export_overlay_ms) {
        if (elapsed_ms >= ui.boot_export_overlay_ms) {
            ui.boot_export_overlay_ms = 0;
            ui.boot_export_state = BOOT_EXPORT_UI_NONE;
            ui_render();
            rendered = 1;
        } else {
            ui.boot_export_overlay_ms = (uint16_t)(ui.boot_export_overlay_ms - elapsed_ms);
        }
    }

    if (gen_deferred_apply && !bode_siggen_active) {
        if (elapsed_ms >= gen_deferred_apply_ms) {
            gen_apply();
        } else {
            gen_deferred_apply_ms = (uint16_t)(gen_deferred_apply_ms - elapsed_ms);
        }
    }

    if (gen_running && !bode_siggen_active && (gen_sweep_mode != 0 || gen_fm_mode != 0)) {

        if (gen_sweep_mode != 0) {
            gen_sweep_elapsed_ms += elapsed_ms;
            if (gen_sweep_ms && gen_sweep_elapsed_ms >= gen_sweep_ms) {
                gen_sweep_elapsed_ms %= gen_sweep_ms;
            }
        } else {
            gen_sweep_elapsed_ms = 0;
        }

        if (gen_fm_mode != 0) {
            uint32_t advance = (gen_fm_freq_hz * (elapsed_ms % 1000u)) * 65536u / 1000u;
            gen_fm_phase = (uint16_t)(gen_fm_phase + advance);
        } else {
            gen_fm_phase = 0;
        }

        siggen_set_frequency(gen_get_current_sweep_freq());
    } else {
        gen_sweep_elapsed_ms = 0;
        gen_fm_phase = 0;
    }

    if (ui.overlay != UI_OVERLAY_NONE) {
        ui_reset_hold_tick(elapsed_ms);
        if (battery_changed || fw_update_changed) {
            ui_render();
        }
        return;
    }

    if (fw_update_changed) {
        ui_render();
        rendered = 1;
    }

    if (battery_changed) {
        ui_redraw_battery_status();
        rendered = 1;
    }

    if (ui.mode == UI_MODE_SCOPE && scope_any_menu_open() && ui.scope_move_menu_ms) {
        if (elapsed_ms >= ui.scope_move_menu_ms) {
            scope_clear_menus();
            ui.scope_move_menu_ms = 0;
            ui.softkeys_ms = 0;
            ui.scope_move_sel = SCOPE_MOVE_SEL_CHANNEL;
            if (!rendered) {
                ui_render();
                rendered = 1;
            }
        } else {
            ui.scope_move_menu_ms = (uint16_t)(ui.scope_move_menu_ms - elapsed_ms);
        }
    }

    if (ui.chrome_visible) {
        ui.softkeys_ms = 0;
    } else if (ui.softkeys_ms) {
        if (elapsed_ms >= ui.softkeys_ms) {
            ui.softkeys_ms = 0;
            ui_render();
            rendered = 1;
        } else {
            ui.softkeys_ms = (uint16_t)(ui.softkeys_ms - elapsed_ms);
        }
    }

    if (scope_cal.result_ms) {
        if (elapsed_ms >= scope_cal.result_ms) {
            scope_cal.result_ms = 0;
            if (ui.mode == UI_MODE_SCOPE) { ui_render(); rendered = 1; }
        } else scope_cal.result_ms -= (uint16_t)elapsed_ms;
    }
    if (scope_auto_zero_active && ui.mode == UI_MODE_SCOPE) {
        if (scope_auto_zero_tick(elapsed_ms)) ui_render();
        return;
    }
    if (SCOPE_UI_SAFE_STUB && ui.mode == UI_MODE_SCOPE && ui.running) {
        uint32_t scope_next = (uint32_t)ui.scope_ms + elapsed_ms;
        if (scope_next >= SCOPE_STUB_FRAME_MS) {
            ui.scope_ms = 0;
            ui.scope_phase = (uint16_t)(ui.scope_phase + 3u + scope_safe_timebase() * 3u);
            if (!rendered) {
                ui_render_scope_frame();
            }
        } else {
            ui.scope_ms = (uint16_t)scope_next;
        }
    } else if (!SCOPE_UI_SAFE_STUB && ui.mode == UI_MODE_SCOPE && ui.running) {
        scope_frame_step_t step = scope_step_frames(elapsed_ms);
        if (step.paint) {
            ui.scope_phase = (uint16_t)(ui.scope_phase + 7u + scope_safe_timebase() * 3u);
            scope_prepare_fft();
            bode_sweep_service();
            // An earlier battery or menu paint did not include this shot.
            if (scope_live_ring() || !rendered || !ui.running ||
                (scope_fft_src == 4u && bode_is_sweeping)) ui_render_scope_frame();
        }
        scope_finish_frame(step);
    } else {
        scope_paint_pending = 0;
        ui.scope_ms = 0;
        scope_frame_age_ms = 0;
        scope_auto_sweep = SWEEP_IDLE;
    }

    scope_stream_telemetry(elapsed_ms);

    if (!ui.chrome_visible) {
        return;
    }

    uint32_t next = (uint32_t)ui.idle_ms + elapsed_ms;
    if (next >= CHROME_IDLE_MS) {
        ui.chrome_visible = 0;
        ui.idle_ms = 0;
        if (!rendered) {
            ui_render();
        }
    } else {
        ui.idle_ms = (uint16_t)next;
    }
}

void ui_set_dmm_mode(uint8_t mode) {
    if (mode < DMM_MODE_COUNT) {
        mode = dmm_sanitize_mode(mode);
        if (ui.mode == UI_MODE_DMM && ui.dmm_mode == mode) {
            ui_dmm_send_usb_telemetry();
            return;
        }
        dmm_apply_selected_mode(mode);
        ui_render_local_change();
    }
}

void ui_set_main_mode(uint8_t mode) {
    if (mode >= 3u) mode = 0;
    if (ui.mode != mode) {
        if (scope_auto_zero_active) {
            scope_cal_finish(0);
            scope_cal.result_ms = 0;
        }
        ui_direct_mode(mode);
        // Every key-driven shortcut repaints right here (KEY_MOVE_LONG and
        // its neighbours). This one did not, so a mode change asked for
        // over USB left the previous screen's title and measurements on the
        // glass until something else happened to ask for a full render.
        ui_render();
    }
}

void ui_scope_set_running(uint8_t run) {
    if (ui.mode == UI_MODE_SCOPE) {
        uint8_t resume = run && !ui.running;
        if (resume) {
            scope_clear_hold_zoom();
            scope_measure_hist_ready = 0;
        }
        if (scope_slow_roll_active()) {
            if (!run && ui.running) scope_hw_slow_stop();
            if (resume) {
                scope_roll_trigger_reset();
                if (ui.scope_trigger_mode == SCOPE_TRIGGER_AUTO || ui.scope_trigger_mode == SCOPE_TRIGGER_FREE) {
                    scope_frame_valid = 0;
                    scope_slow_roll_reset();
                }
                scope_hw_slow_start(ui.scope_timebase);
            }
        }
        ui.running = run ? 1u : 0u;
#if LEGACY_RING_TRIGGER
        if (resume) scope_sync_ring_density();
#endif
        ui_render_mode_content();
        if (resume && !scope_slow_roll_active()) {
#if LEGACY_RING_TRIGGER
            scope_ring_select(!scope_ring_use_edge());
            scope_auto_sweep = SWEEP_IDLE;
#endif
            scope_hw_arm();
        }
    }
}

void ui_scope_trigger_auto(void) {
    if (ui.mode == UI_MODE_SCOPE && !scope_auto_zero_active) {
        uint8_t mask = (uint8_t)((scope_ch_enabled[0] ? 0x01u : 0u) |
                                 (scope_ch_enabled[1] ? 0x02u : 0u));
        if (!mask) {
            mask = (uint8_t)(ui.active_ch == 2u ? 0x02u : 0x01u);
        }
        scope_auto_setup_request(mask);
    }
}

void ui_scope_step_timebase(int8_t dir) {
    if (ui.mode == UI_MODE_SCOPE && !scope_auto_zero_active) {
        scope_step_timebase(dir);
        ui_render_mode_content();
    }
}

// Asks for a screenshot; the capture happens on the next ui_tick().
void ui_request_screenshot(void) {
    screenshot_requested = 1;
}

// Queues key events as if the buttons had been pressed, so the interface can
// be driven from a PC. Handled on the next ui_tick().
void ui_inject_keys(uint32_t events) {
    keys_injected |= events;
}

void ui_scope_step_vdiv(uint8_t ch, int8_t dir) {
    if (ui.mode == UI_MODE_SCOPE && !scope_auto_zero_active && ch < 2u) {
        uint8_t range = scope_vdiv_ch[ch];
        cycle_u8(&range, SCOPE_VDIV_COUNT, dir);
        scope_set_channel_vdiv(ch, range);
        ui_render_mode_content();
    }
}

// Remote generator control. These apply from any screen so the output can be
// driven while the scope stays on screen and keeps streaming telemetry.
// gen_apply() runs gen_prepare_state() first, which clamps every field.
static void ui_gen_refresh(void) {
    if (ui.mode == UI_MODE_GEN) {
        ui.running = gen_running;
        ui_render_mode_content();
    }
}

void ui_gen_set_output(uint8_t run) {
    gen_user_enabled = run ? 1u : 0u;
    gen_running = gen_user_enabled && ui.mode != UI_MODE_DMM;
    gen_apply();
    ui_gen_refresh();
}

void ui_gen_set_frequency(uint32_t hz) {
    ui.gen_freq_hz = hz;
    gen_apply();
    ui_gen_refresh();
}

void ui_gen_set_wave(uint8_t wave) {
    if (wave >= SIGGEN_WAVE_COUNT) {
        return;
    }
    ui.gen_wave = wave;
    gen_apply();
    ui_gen_refresh();
}

void ui_gen_set_amplitude(uint8_t tenths_v) {
    ui.gen_amp_tenths_v = tenths_v;
    gen_apply();
    ui_gen_refresh();
}

void ui_gen_set_duty(uint8_t duty_percent) {
    ui.gen_duty_percent = duty_percent;
    gen_apply();
    ui_gen_refresh();
}

uint8_t ui_gen_is_running(void) {
    return gen_running;
}

uint32_t ui_gen_frequency(void) {
    return ui.gen_freq_hz;
}

uint8_t ui_gen_wave(void) {
    return ui.gen_wave;
}

uint8_t ui_gen_amplitude(void) {
    return ui.gen_amp_tenths_v;
}

uint8_t ui_gen_duty(void) {
    return ui.gen_duty_percent;
}
