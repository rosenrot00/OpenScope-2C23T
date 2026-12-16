// Host regression test: include the UI implementation to exercise its static helpers.
#include "../src/ui.c"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void setup(void) {
    ui.scope_display = SCOPE_DISPLAY_YT;
    ui.scope_timebase = 11u;
    ui.scope_trigger_source = 1u;
    ui.scope_trigger_edge = 0;
    ui.scope_trigger_level = 128u;
    ui.scope_trigger_mode = SCOPE_TRIGGER_AUTO;
    scope_h_pos = 0;
    scope_trigger_locked = 0;
    scope_trigger_offset = 0;
    scope_crossing_q12 = -1;
    scope_auto_zero_active = 0;
    scope_frame_valid = 1;
    scope_ch_enabled[0] = 1;
    scope_ch_enabled[1] = 1;
    for (uint8_t ch = 0; ch < 2u; ++ch) {
        scope_vdiv_ch[ch] = 5u;
        scope_probe_x10[ch] = 0;
    }
}

static void fill_sine(void) {
    for (uint16_t i = 0; i < SCOPE_SAMPLE_COUNT; ++i) {
        double phase = 6.283185307179586 * ((double)i - 50.0) / 250.0;
        uint8_t raw = (uint8_t)lround(128.0 + 90.0 * sin(phase));
        scope_capture_samples[i * 2u] = raw;
        scope_capture_samples[i * 2u + 1u] = (uint8_t)(255u - raw);
        scope_samples[i * 2u] = raw;
        scope_samples[i * 2u + 1u] = (uint8_t)(255u - raw);
    }
}

static void test_sine_seam(void) {
    setup();
    fill_sine();
    uint16_t offset = 0;
    assert(scope_trigger_crossed(scope_capture_samples[100u],
                                 scope_capture_samples[102u]));
    assert(scope_find_trigger_offset(scope_capture_samples, &offset));
    assert(offset == (HW_TARGET_HW40 ? 151u : 181u));
    scope_trigger_locked = 1;
    scope_trigger_offset = offset;
    assert(scope_capture_window_start() == offset);

    // Pixel sampling and Bode input must read the same chronological window.
    for (uint8_t ch = 0; ch < 2u; ++ch) {
        float values[FFT_SIZE];
        float mean = 0.0f;
        uint16_t visible = scope_visible_sample_count();
        uint16_t used = visible < FFT_SIZE ? visible : FFT_SIZE;
        for (uint16_t i = 0; i < used; ++i) {
            float position = visible <= FFT_SIZE ? (float)i :
                (float)i * (float)(visible - 1u) / (float)(FFT_SIZE - 1u);
            uint16_t low = (uint16_t)position;
            uint16_t high = low < visible - 1u ? (uint16_t)(low + 1u) : low;
            float a = (float)scope_raw_delta_mv(ch, scope_samples[(offset + low) * 2u + ch]);
            float b = (float)scope_raw_delta_mv(ch, scope_samples[(offset + high) * 2u + ch]);
            values[i] = a + (b - a) * (position - (float)low);
            mean += values[i];
        }
        mean /= (float)used;
        float actual[FFT_SIZE];
        assert(bode_extract_channel(ch, actual) == used);
        for (uint16_t i = 0; i < used; ++i) {
            assert(fabsf(actual[i] - (values[i] - mean)) < 0.001f);
        }
        for (uint16_t i = used; i < FFT_SIZE; ++i) assert(actual[i] == 0.0f);
        for (uint16_t x = 0; x <= visible - 1u; ++x) {
            uint8_t raw = scope_samples[(offset + x) * 2u + ch];
            int16_t expected = scope_scaled_sample_y(ch, raw, 0, 30, -10000, 10000);
            assert(scope_sample_y(scope_plot_window(), x, ch, 0, 30, (uint16_t)(visible - 1u), -10000, 10000) == expected);
        }
    }
}

static void test_subsample_alignment(void) {
    setup();
    ui.scope_timebase = 0;
    scope_trigger_locked = 1;
    enum { anchor = 1024 };
    for (unsigned source = 0; source < 2; ++source) {
        ui.scope_trigger_source = source + 1;
        for (unsigned falling = 0; falling < 2; ++falling) {
            ui.scope_trigger_edge = falling;
            for (int part = 1; part <= 3; ++part) {
                int slope = falling ? -32 : 32;
                // The other channel is deliberately one sample later.
                for (int ch = 0; ch < 2; ++ch) {
                    int edge = anchor + (ch != (int)source);
                    scope_samples[2 * (edge-1) + ch] = 128 - part * slope;
                    scope_samples[2 * edge + ch] = 128 + (4-part) * slope;
                }
                scope_crossing_q12 = scope_crossing_time(anchor);
                assert(scope_crossing_q12 == (anchor-1) * SCOPE_PHASE_ONE + part * SCOPE_PHASE_ONE / 4);
                for (int x = 0; x <= 240; ++x) {
                    scope_h_pos = x - 120;
                    scope_plot_window_t w = scope_plot_window();
                    assert(scope_plot_raw(w, x, source, 240, 1) == 128);
                    assert(w.start >= scope_yt_capture_guard());
                    assert(w.start + w.count + !!w.phase < SCOPE_SAMPLE_COUNT - scope_yt_capture_guard());
                    if (x == 120) {
                        unsigned width = 10 * w.count;
                        assert(scope_plot_raw(w, width/2+10, 1-source, width, 1) == 128);
                        // At these fractional origins the two end pixels
                        // interpolate adjacent pairs outside the raw gate.
                        scope_measure_gate = MEAS_SCREEN;
                        scope_signal_t screen = scope_gated_signal(source);
                        assert(screen.start == w.start + 1 && screen.count == w.count);
                        scope_measure_gate = MEAS_CURSORS;
                        scope_cursor_x[0] = 170;
                        scope_cursor_x[1] = 85;
                        scope_signal_t middle = scope_gated_signal(source);
                        assert(middle.start == w.start + w.count/3 + 1);
                        assert(middle.count == w.count/3);
                        scope_measure_gate = MEAS_RECORD;
                    }
                }
            }
        }
    }
    assert(scope_crossing_time(0) == -1 && scope_crossing_time(SCOPE_SAMPLE_COUNT) == -1);
    memset(scope_samples, 128, sizeof(scope_samples));
    assert(scope_crossing_time(anchor) == -1);
    scope_samples[2*anchor+1] = 200;
    assert(scope_crossing_time(anchor) == -1); // wrong direction
    scope_trigger_locked = 0;
    assert(!scope_plot_window().phase);
    scope_trigger_locked = 1;
    unsigned guard = scope_yt_capture_guard();
    for (int right = 0; right <= 1; ++right) {
        scope_crossing_q12 = right ? (SCOPE_SAMPLE_COUNT-1-guard) * SCOPE_PHASE_ONE : guard * SCOPE_PHASE_ONE;
        scope_h_pos = right ? -120 : 120;
        scope_plot_window_t w = scope_plot_window();
        assert(!w.phase && w.start == (right ? SCOPE_SAMPLE_COUNT-1-guard-w.count : guard));
    }
}

static void test_incomplete_trigger_windows(void) {
    setup();
    for (uint16_t i = 0; i < SCOPE_SAMPLE_COUNT; ++i) {
        scope_capture_samples[i * 2u] = i == 10u || i >= 2000u ? 200u : 100u;
    }
    uint16_t offset = 123u;
    assert(!scope_find_trigger_offset(scope_capture_samples, &offset));
    assert(offset == 123u);
    scope_auto_sweep_arm(0);
    assert(!scope_trigger_accepts_capture(0, 0));
    assert(scope_trigger_accepts_capture(0, SCOPE_AUTO_SWEEP_CYCLES));
    assert(scope_capture_window_start() == (HW_TARGET_HW40 ? 874u : 904u));
    ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
    assert(!scope_trigger_accepts_capture(0, UINT32_MAX));
    ui.scope_trigger_mode = SCOPE_TRIGGER_SINGLE;
    assert(!scope_trigger_accepts_capture(0, UINT32_MAX));
}

static void test_auto_sweep(void) {
    setup();
    ui.scope_timebase = 0;
    uint32_t t = UINT32_MAX - SCOPE_AUTO_SWEEP_CYCLES / 2u;
    scope_auto_sweep_arm(t);
    assert(!scope_trigger_accepts_capture(0, t));
    assert(scope_frame_interval_ms() == 20u);
    t += SCOPE_AUTO_SWEEP_CYCLES - 1u; // Cross the cycle-counter wrap.
    assert(scope_trigger_accepts_capture(1, t));
    assert(scope_frame_interval_ms() == scope_normal_frame_interval_ms());
    assert(!scope_trigger_accepts_capture(0, t + SCOPE_AUTO_SWEEP_CYCLES - 1u));
    t += SCOPE_AUTO_SWEEP_CYCLES;
    assert(scope_trigger_accepts_capture(0, t));
    assert(scope_trigger_accepts_capture(0, t + 1u));
    assert(scope_trigger_accepts_capture(1, t + 2u)); // Reacquire without delay.
    assert(!scope_trigger_accepts_capture(0, t + 3u));
    scope_trigger_reset();
    assert(scope_auto_sweep == SWEEP_IDLE);
    for (uint8_t mode = SCOPE_TRIGGER_NORMAL; mode <= SCOPE_TRIGGER_SINGLE; ++mode) {
        ui.scope_trigger_mode = mode;
        assert(!scope_trigger_accepts_capture(0, t));
        assert(scope_trigger_accepts_capture(1, t));
        assert(scope_auto_sweep == SWEEP_IDLE);
    }
    ui.scope_trigger_mode = SCOPE_TRIGGER_AUTO;
    scope_auto_sweep_arm(t);
    scope_auto_time_active = 1;
    assert(scope_trigger_accepts_capture(0, t)); // Autoset needs untriggered data.
    scope_auto_time_active = 0;
    ui.scope_timebase = SCOPE_SLOW_ROLL_TIMEBASE_START;
    assert(scope_trigger_accepts_capture(0, t));
}

static void test_window_bounds(void) {
    setup();
    fill_sine();
    for (uint8_t timebase = 0; timebase < SCOPE_TIMEBASE_COUNT; ++timebase) {
        ui.scope_timebase = timebase;
        uint16_t visible = scope_visible_sample_count();
        uint16_t guard = HW_TARGET_HW40 && timebase < SCOPE_SLOW_ROLL_TIMEBASE_START ? 2u : 0u;
        uint16_t right = timebase < 3u ? visible : visible - 1u;
        for (int16_t pos = -SCOPE_H_POS_LIMIT; pos <= SCOPE_H_POS_LIMIT; ++pos) {
            scope_h_pos = pos;
            scope_trigger_locked = 0;
            uint16_t start = scope_capture_window_start();
            assert(start >= guard && start + right < SCOPE_SAMPLE_COUNT - guard);
            for (uint8_t ch = 0; ch < 2u; ++ch) {
                ui.scope_trigger_source = (uint8_t)(ch + 1u);
                for (uint8_t edge = 0; edge < 2u; ++edge) {
                    ui.scope_trigger_edge = edge;
                    uint16_t offset;
                    if (!scope_find_trigger_offset(scope_capture_samples, &offset)) {
                        continue;
                    }
                    uint16_t hit = (uint16_t)(offset + scope_trigger_screen_sample_pos());
                    assert(offset >= guard && offset + right < SCOPE_SAMPLE_COUNT - guard);
                    assert(hit > guard && hit < SCOPE_SAMPLE_COUNT - guard);
                    assert(scope_trigger_crossed(scope_capture_samples[(hit - 1u) * 2u + ch],
                                                 scope_capture_samples[hit * 2u + ch]));
                    scope_trigger_locked = 1;
                    scope_trigger_offset = offset;
                    assert(scope_capture_window_start() == offset);
                    scope_trigger_locked = 0;
                }
            }
        }
        scope_trigger_locked = 1;
        scope_trigger_offset = 0;
        assert(scope_capture_window_start() == guard);
        scope_trigger_offset = SCOPE_SAMPLE_COUNT - 1u;
        assert(scope_capture_window_start() == SCOPE_SAMPLE_COUNT - guard - 1u - right);
    }
}

#if HW_TARGET_HW40
static void test_hw4_capture_edges(void) {
    static const uint16_t points[] = {0, 1, 2, 3, 2045, 2046, 2047};
    static const uint8_t timebases[] = {0, 1, 2, 10, 11, 12};
    setup();
    for (unsigned t = 0; t < sizeof(timebases); ++t) {
        ui.scope_timebase = timebases[t];
        for (uint8_t ch = 0; ch < 2; ++ch) {
            ui.scope_trigger_source = ch + 1u;
            for (uint8_t falling = 0; falling < 2; ++falling) {
                uint8_t flat = falling ? 160 : 96, spike = falling ? 96 : 160;
                ui.scope_trigger_edge = falling;
                memset(scope_samples, flat, sizeof(scope_samples));
                for (unsigned p = 0; p < sizeof(points)/sizeof(points[0]); ++p) {
                    uint16_t i = points[p], offset = UINT16_MAX;
                    uint8_t left = i < 4;
                    scope_h_pos = left ? -SCOPE_H_POS_LIMIT : SCOPE_H_POS_LIMIT;
                    scope_samples[2u*i + ch] = spike;
                    // Index 2 is drawable, but 1->2 is not a valid pair for a crossing.
                    uint8_t valid_edge = i == 3 || i == 2045;
                    assert(scope_find_trigger_offset(scope_samples, &offset) == valid_edge);
                    if (valid_edge) assert(offset + scope_trigger_screen_sample_pos() == i);
                    else assert(offset == UINT16_MAX);

                    scope_trigger_locked = 1;
                    scope_trigger_offset = left ? 0 : SCOPE_SAMPLE_COUNT - 1u;
                    scope_plot_window_t w = scope_plot_window();
                    assert(scope_plot_raw(w, left ? 0 : 300, ch, 300, 1) ==
                           ((i == 2 || i == 2045) ? spike : flat));
                    if (i < 2 || i > 2045) {
                        // Exercise both interpolated traces and min/max per pixel column.
                        scope_column_t cols[33];
                        scope_prepare_columns(cols, 33, w, ch, 100, 100, 32);
                        int y = scope_scaled_sample_y(ch, flat, 100, 100, 0, UINT8_MAX);
                        for (unsigned x = 0; x < 33; ++x)
                            assert(cols[x].top == y && cols[x].bottom == y);
                    }
                    scope_samples[2u*i + ch] = flat;
                }
            }
        }
    }
}
#endif

static void test_held_window_bounds(void) {
    setup();
    ui.running = 0;
    scope_trigger_locked = 1;
    scope_trigger_offset = 500;
    scope_h_value_pos = 0;
    for (unsigned tb = 0; tb < SCOPE_SLOW_ROLL_TIMEBASE_START; ++tb) {
        ui.scope_timebase = (uint8_t)tb;
        uint32_t sample_ns = scope_sample_period_ns();
        uint16_t original = scope_capture_window_start();
        for (int dir = -1; dir <= 1; dir += 2) {
            for (unsigned i = 0; i < SCOPE_TIMEBASE_COUNT; ++i) {
                scope_step_hold_zoom(dir);
                scope_plot_window_t w = scope_plot_window();
                assert(scope_frame_held() && scope_trigger_locked && ui.scope_timebase == tb);
                assert(scope_sample_period_ns() == sample_ns);
                assert(w.count >= 2 && w.start >= scope_yt_capture_guard());
                assert(w.start + w.count + w.zoom <= SCOPE_SAMPLE_COUNT - scope_yt_capture_guard());
                assert(scope_view_timebase() < SCOPE_SLOW_ROLL_TIMEBASE_START);
                if (scope_hold_view.count) {
                    uint32_t span = scope_timebase_unit_ns[scope_view_timebase()] * SCOPE_X_DIVS * 10u;
                    uint32_t intervals = w.zoom ? w.count : w.count - 1u;
                    assert(intervals == (span + sample_ns / 2u) / sample_ns);
                }
            }
            scope_clear_hold_zoom();
            assert(scope_capture_window_start() == original && scope_view_timebase() == tb);
        }
    }
}

int main(void) {
    setup();
    ui.scope_timebase = 0;
    scope_plot_window_t w = scope_plot_window();
    assert(w.count == (HW_TARGET_HW40 ? 30u : 24u) && w.zoom);
    scope_samples[2u * w.start] = 40;
    scope_samples[2u * (w.start + 1u)] = 200;
    assert(scope_plot_raw(w, 5, 0, w.count * 10u, 1) == 120);
    assert(scope_plot_raw(w, 10, 0, w.count * 10u, 1) == 200);
    assert(scope_plot_raw(w, 5, 0, 300, 0) == 40);
    scope_trigger_locked = 1;
    scope_trigger_offset = SCOPE_SAMPLE_COUNT - 1u;
    w = scope_plot_window();
    scope_samples[2u * (HW_TARGET_HW40 ? 2045u : 2047u)] = 37;
    assert(scope_plot_raw(w, 300, 0, 300, 1) == 37);
    assert(scope_plot_raw(w, 299, 0, 299, 0) == 37); // USB includes the same endpoint.
    assert(scope_mv_to_pixels(1000, 1000, 190) == 24);
    assert(scope_mv_to_pixels(-1000, 1000, 190) == -24);
    assert(scope_mv_to_pixels(4000, 1000, 190) == 95);
    test_sine_seam();
    test_subsample_alignment();
    test_incomplete_trigger_windows();
    test_auto_sweep();
    test_window_bounds();
    test_held_window_bounds();
#if HW_TARGET_HW40
    test_hw4_capture_edges();
#endif
    puts("scope window regression tests passed");
    return 0;
}
