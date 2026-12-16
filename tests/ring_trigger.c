#define main software_reference_tests
#include "scope_measurements.c"
#undef main

static unsigned armed_config = 1;
static unsigned holds;
uint8_t scope_hw_ring_hold_unfinished(void) {
    if (capture_ready) return 0;
    ++holds;
    // The mock panel permits a flush only on a stopped ring, before rearm.
    capture_ready = 1;
    arms_at_read = arm_count;
    return 1;
}
uint8_t scope_hw_ring_select(uint8_t ch, uint8_t level, uint8_t falling, uint8_t force, uint8_t peak, uint8_t mono) {
    unsigned config = force ? 1u : (unsigned)(ch << 10 | falling << 9 | level << 1);
    config |= peak << 11;
    config |= mono << 12;
    if (mono) config |= ch << 10;
    unsigned changed = config != armed_config;
    armed_config = config;
    return changed;
}

static void check_capture_clock(void) {
    const uint8_t bases[] = {0, 10, 11, 12, 14};
    for (unsigned k = 0; k < sizeof(bases); ++k) {
        setup();
        ui.scope_timebase = bases[k];
        ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
        ui.scope_ms = 0;
        panel_windows = holds = 0;
        scope_ring_select(0);
        fill_square(128, 64, 96, 160);
        capture_ready = 1;
        unsigned paints = 0;
        enum { step_ms = 5, periods = 5 };
        const unsigned records = periods * scope_frame_interval_ms() / step_ms;
        for (unsigned t = 0; t < records; ++t) {
            scope_frame_step_t s = scope_step_frames(step_ms);
            assert(s.rearm && !s.tail && scope_trigger_locked);
            assert(scope_frame_id == t + 1 && arm_count == t);
            paints += s.paint;
            scope_finish_frame(s);
            assert(panel_windows == t + 1 && arm_count == t + 1);
        }
        assert(paints == periods && !holds);

        // The clock fires before READY. Spend the deadline on the next
        // real sample, not an old frame, even at slow timebases.
        capture_ready = 0;
        scope_frame_step_t s = scope_step_frames(scope_frame_interval_ms());
        assert(!s.paint && !s.rearm && !s.tail);
        capture_ready = 1;
        s = scope_step_frames(1);
        assert(s.paint && s.rearm);
        scope_finish_frame(s);
        s = scope_step_frames(5);
        assert(!s.paint && s.rearm);
        scope_finish_frame(s);

        // A burst ends early. Present its last record once; repeated idle
        // deadlines must never repeatedly disarm a waiting NORMAL trigger.
        capture_ready = 0;
        s = scope_step_frames(40);
        assert(s.paint && s.tail && !s.rearm);
        scope_finish_frame(s);
        capture_ready = 0;
        s = scope_step_frames(80);
        assert(!s.paint && !s.tail && !s.rearm && holds == 1);
        assert(scope_frame_id == records + 2 && arm_count == records + 3);

        ui.scope_ms = 0;
        ui.scope_trigger_mode = SCOPE_TRIGGER_SINGLE;
        capture_ready = 1;
        s = scope_step_frames(1);
        assert(s.paint && !s.tail && !s.rearm && !ui.running);
        scope_finish_frame(s);
        assert(arm_count == records + 3 && scope_frame_id == records + 3);
    }
    setup();
    ui.scope_timebase = SCOPE_SLOW_ROLL_TIMEBASE_START;
    assert(!scope_live_ring());
    ui.scope_timebase = 0;
    scope_auto_time_active = 1;
    assert(!scope_live_ring());
    scope_auto_time_active = 0;
    bode_is_sweeping = 1;
    assert(!scope_live_ring());
    bode_is_sweeping = 0;
    puts("Legacy capture: independent LCD deadline, late READY, NORMAL tail and immediate SINGLE passed");
}

static void check_density(unsigned lanes) {
    setup();
    unsigned factor = 2u / lanes;
    scope_record_channel = lanes == 1 ? 1 : 0;
    assert(scope_record_count() == SCOPE_SAMPLE_COUNT * factor);
    for (uint8_t clock = 20; clock <= 25; clock += 5) {
        fpga_adc_tick_ns = clock;
        for (uint8_t tb = 0; tb < SCOPE_SLOW_ROLL_TIMEBASE_START; ++tb) {
            ui.scope_timebase = tb;
            scope_trigger_locked = 1;
            for (int pos = -SCOPE_H_POS_LIMIT; pos <= SCOPE_H_POS_LIMIT; ++pos) {
                scope_h_pos = pos;
                scope_record_target = scope_ring_target();
                scope_sampling_t plan = scope_record_plan();
                uint32_t screen = scope_timebase_unit_ns[tb] * 10u * SCOPE_X_DIVS;
                uint32_t expected = screen / clock;
                if (expected > plan.points) expected = plan.points;
                int distance = pos < 0 ? -pos : pos;
                assert(plan.points == factor * (distance <= 11 ? 1800 : distance <= 38 ? 1500 :
                                       distance <= 77 ? 1200 : 960));
                uint32_t n = scope_visible_sample_count();
                assert(n + 5u * factor >= expected && n <= expected + 5u * factor);
                uint32_t span = scope_sampling_span(plan);
                assert(span && span <= SCOPE_HW_SPAN_MAX / factor);
                assert((span == SCOPE_HW_SPAN_MAX / factor) == (screen <= clock * plan.points));
                unsigned last = tb < 3u ? n : n - 1u;
                if (pos == -SCOPE_H_POS_LIMIT) assert(scope_trigger_screen_sample_pos() == 0);
                if (pos == SCOPE_H_POS_LIMIT) assert(scope_trigger_screen_sample_pos() == last);
                for (int edge = -SCOPE_RING_RADIUS; edge <= SCOPE_RING_RADIUS; edge += SCOPE_RING_RADIUS) {
                    scope_trigger_offset = (SCOPE_SAMPLE_COUNT / 2 + edge) * factor;
                    uint16_t start = scope_capture_window_start();
                    assert(start + last < scope_record_count());
                    assert(start + scope_trigger_screen_sample_pos() == scope_trigger_offset);
                }
            }
        }
    }
}

static void check_adaptive_window(void) {
    uint8_t tick = fpga_adc_tick_ns;
    check_density(1);
    check_density(2);
    fpga_adc_tick_ns = 20;
    ui.scope_timebase = 6;
    scope_h_pos = 0;
    scope_apply_settings();
    assert(scope_visible_sample_count() == 1800 && scope_sample_period_ns() == 33);
    assert(scope_sample_interval_ns() > 33.33f && scope_sample_interval_ns() < 33.34f);
    assert(scope_period_hz(60) > 499990 && scope_period_hz(60) < 500010);
    unsigned configs = configure_count;
    for (unsigned i = 0; i < SCOPE_H_POS_LIMIT; ++i) scope_adjust_h_pos(1);
    assert(configure_count == configs + 3 && scope_record_target == 960);
    assert(scope_visible_sample_count() == 960);
    assert(scope_sample_interval_ns() > 62.49f && scope_sample_interval_ns() < 62.51f);
    assert(scope_period_hz(32) > 499990 && scope_period_hz(32) < 500010);
    ui.running = 0;
    uint32_t held_span = scope_sampling_span(scope_record_plan());
    for (unsigned i = 0; i < SCOPE_H_POS_LIMIT; ++i) scope_adjust_h_pos(-1);
    assert(scope_sampling_span(scope_record_plan()) == held_span && configure_count == configs + 3);
    ui.running = 1;
    scope_sync_ring_density();
    assert(scope_visible_sample_count() == 1800 && configure_count == configs + 4);
    ui.scope_timebase = 4;
    scope_apply_settings();
    configs = configure_count;
    for (unsigned i = 0; i < SCOPE_H_POS_LIMIT; ++i) scope_adjust_h_pos(-1);
    assert(scope_visible_sample_count() == 600 && configure_count == configs);
    ui.scope_timebase = SCOPE_SLOW_ROLL_TIMEBASE_START;
    assert(scope_sampling_span(scope_record_plan()) == 0x80000u);
    assert(scope_visible_sample_count() == SCOPE_SLOW_ROLL_MAX_POINTS);
    // Three cycles on screen must satisfy autoset at both sample densities.
    for (uint8_t tb = 3; tb <= 6; tb += 3) {
        setup();
        scope_auto_setup_request(1);
        ui.scope_timebase = tb;
        scope_apply_settings();
        uint16_t period = scope_visible_sample_count() / 3u;
        fill_square(period, period / 2u, 100, 156);
        auto_frame();
        assert(!scope_auto_time_active && ui.scope_timebase == tb + 1u);
    }
    fpga_adc_tick_ns = tick;
    puts("Adaptive sampling: both clocks, all timebases and marker positions, HOLD and ROLL passed");
}

static void check_peak_detect(void) {
    setup();
    scope_record_target = SCOPE_RING_TARGET;
    scope_peak_requested = 1;
    for (unsigned tb = 0; tb < SCOPE_TIMEBASE_COUNT; ++tb) {
        ui.scope_timebase = tb;
        assert(scope_peak_active() == (tb >= 9 && tb < 18));
    }
    ui.scope_timebase = 12;
    scope_fft_src = 1;
    assert(!scope_peak_active());
    scope_fft_src = 0;
    scope_math_mode = 1;
    assert(!scope_peak_active());
    scope_math_mode = 0;
    scope_auto_zero_active = 1;
    assert(!scope_peak_active());
    scope_auto_zero_active = 0;
    scope_auto_channel_mask = 1;
    assert(!scope_peak_active());
    scope_auto_channel_mask = 0;
    assert(scope_peak_active());

    ui.scope_trigger_mode = SCOPE_TRIGGER_SINGLE;
    ui.scope_trigger_source = 2;
    scope_ring_select(0);
    assert(armed_config & (1u << 11));
    memset(scope_samples, 120, SCOPE_SAMPLE_BYTES);
    // A single narrow pulse on CH2 fills just one maximum. The minimum
    // and maximum in a bin have no implied temporal order.
    scope_samples[2 * 1029 + 1] = 166;
    capture_ready = 1;
    assert(test_poll_frame() && scope_frame_peak && !ui.running);
    assert(scope_trigger_locked && scope_trigger_offset == 1028 && scope_crossing_q12 == -1);
    assert(!scope_measure_hist_ready && !scope_readout_frequency(1));
    assert(scope_readout_vpp(1) && !scope_readout_vpp(0));
    for (uint8_t i = 0; i < SCOPE_MEASURE_COUNT; ++i) {
        char value[12];
        scope_measure_value_for(value, 1, i);
        assert((strcmp(value, "--") != 0) ==
               (i == SCOPE_MEASURE_VPP || i == SCOPE_MEASURE_VMIN || i == SCOPE_MEASURE_VMAX));
    }

    tx_count = 0;
    scope_stream_telemetry(100);
    assert(tx_count == 3 && strlen(tx_ch2) == 610);
    const char *pulse = strstr(tx_ch2 + 8, "78A6");
    assert(pulse && !strstr(pulse+4, "78A6"));
    scope_column_t columns[301];
    scope_prepare_columns(columns, 301, scope_plot_window(), 1, 100, 180, 300);
    unsigned elevated = 0;
    for (unsigned i = 0; i < 301; ++i) elevated += columns[i].top < columns[i].bottom;
    assert(elevated == 1);
    for (unsigned i = 0; i < 6; ++i) {
        scope_step_timebase(-1);
        scope_plot_window_t w = scope_plot_window();
        assert(w.count >= 2 && !(w.count & 1) && !(w.start & 1) && !w.zoom && !w.phase);
        assert(w.start + w.count <= SCOPE_SAMPLE_COUNT);
        scope_prepare_columns(columns, 301, w, 1, 100, 180, 300);
    }
    scope_clear_hold_zoom();
    scope_measure_gate = MEAS_CURSORS;
    scope_cursor_x[0] = 75;
    scope_cursor_x[1] = 141;
    scope_signal_t s = scope_gated_signal(1);
    assert(!(s.start & 1) && !(s.count & 1) && s.count);
    scope_measure_gate = MEAS_RECORD;

    ui.scope_trigger_edge = 1;
    memset(scope_samples, 150, SCOPE_SAMPLE_BYTES);
    scope_samples[2 * 1020 + 1] = 93;
    assert(scope_ring_anchor(scope_samples, 1) == 1020);
    // An envelope spanning the threshold throughout must not create a
    // sampled edge. Keep the hardware anchor instead.
    for (unsigned i = 0; i < SCOPE_SAMPLE_BYTES; i += 4) scope_samples[i+1] = 93;
    assert(scope_ring_anchor(scope_samples, 1) == 1024);
    ui.running = 1;
    ui.scope_trigger_mode = SCOPE_TRIGGER_FREE;
    assert(!test_poll_frame() && test_poll_frame() && scope_frame_peak && !scope_trigger_locked);
    scope_peak_requested = 0;
    assert(!test_poll_frame() && test_poll_frame() && !scope_frame_peak && scope_measure_hist_ready);
    puts("Legacy Peak Detect: arm, polarity, complete bins, SINGLE, zoom, cursors and USB passed");
}

static void check_single_channel(void) {
    uint8_t saved_tick = fpga_adc_tick_ns;
    fpga_adc_tick_ns = 20;
    for (uint8_t ch = 0; ch < 2; ++ch) {
        setup();
        ui.scope_timebase = 7;
        ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
        ui.scope_trigger_source = ui.active_ch = 2u - ch;
        scope_toggle_active_channel_enabled();
        assert(!scope_frame_valid && scope_record_channel == ch + 1u);
        assert(ui.scope_trigger_source == ch + 1u && scope_record_count() == 4096);
        assert(scope_visible_sample_count() == 3600);
        for (unsigned i = 0; i < SCOPE_SAMPLE_BYTES; ++i)
            scope_samples[i] = ((i + 52u) % 60u) < 30u ? 160 : 96;
        scope_samples[3970] = 180; // Outside the first 2048 samples and the central screen.
        capture_ready = 1;
        assert(test_poll_frame() && scope_trigger_locked && scope_trigger_offset == 2048);
        assert(scope_crossing_q12 == 2048 * SCOPE_PHASE_ONE - SCOPE_PHASE_ONE / 2);
        assert(scope_levels[ch].count == 4096 - 2 * SCOPE_CAPTURE_GUARD);
        assert(scope_max_raw[ch] == 180 && !scope_levels[ch ^ 1].count);
        scope_measure_gate = MEAS_SCREEN;
        assert(scope_gate_results(ch, 0)->levels.max == 32);
        float hz = scope_readout_frequency(ch);
        assert(hz > 499990 && hz < 500010);
        scope_measure_gate = MEAS_CURSORS;
        scope_cursor_x[0] = 170;
        scope_cursor_x[1] = 255;
        assert(scope_gated_signal(ch).start > 2048);
        assert(scope_readout_frequency(ch) > 499990 && scope_readout_frequency(ch) < 500010);
        ui.running = 0;
        scope_toggle_active_channel_enabled();
        assert(scope_record_channel && !scope_ch_enabled[ch ^ 1]);
        scope_step_hold_zoom(-1);
        assert(scope_frame_held() && scope_hold_view.count && scope_record_count() == 4096);
        scope_clear_hold_zoom();
        ui.running = 1;
        scope_fft_src = ch + 1;
        assert(scope_desired_channel() == ch + 1);
        scope_fft_src = 0;
        scope_peak_requested = 1;
        ui.scope_timebase = 10;
        assert(scope_peak_active() && !scope_desired_channel());
        scope_peak_requested = 0;
        ui.scope_timebase = SCOPE_SLOW_ROLL_TIMEBASE_START;
        assert(!scope_desired_channel());
        ui.scope_timebase = 6;
        scope_apply_settings();
        assert(scope_visible_sample_count() == 3000 && scope_sample_period_ns() == 20);
        scope_ring_select(1);
        assert((armed_config & 1u) && ((armed_config >> 10) & 1u) == ch);
        scope_toggle_active_channel_enabled();
        assert(!scope_record_channel && !scope_frame_valid && scope_record_count() == 2048);
    }
    fpga_adc_tick_ns = saved_tick;
    puts("Legacy 4096: CH1/CH2, source, windows, HOLD, peak, ROLL and dual handoff passed");
}

static void check_trigger_modes(void) {
    setup();
    ui.running = 1;
    ui.scope_trigger_source = 2;
    ui.scope_trigger_level = 190;
    uint8_t later;
    assert(!scope_poll_frame(&later) && arm_count == 1 && !(armed_config & 1));
    test_cycles = SCOPE_AUTO_SWEEP_CYCLES - 1;
    assert(!scope_poll_frame(&later) && arm_count == 1);
    ++test_cycles;
    assert(!scope_poll_frame(&later) && arm_count == 2 && (armed_config & 1));
    assert(!scope_poll_frame(&later) && arm_count == 2);
    capture_ready = 1;
    assert(test_poll_frame() && !scope_trigger_locked && !(armed_config & 1));
    ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
    capture_ready = 0;
    test_cycles += 2u * SCOPE_AUTO_SWEEP_CYCLES;
    assert(!test_poll_frame() && !(armed_config & 1));
    capture_ready = 1;
    memset(scope_samples, 100, sizeof(scope_samples));
    scope_samples[2*1027+1] = 200;
    assert(test_poll_frame() && scope_trigger_locked && scope_trigger_offset == 1027);
    assert(scope_crossing_q12 == 1027 * SCOPE_PHASE_ONE - 410);
    ui.scope_trigger_mode = SCOPE_TRIGGER_SINGLE;
    memset(scope_samples, 100, sizeof(scope_samples));
    assert(test_poll_frame() && scope_trigger_locked && scope_trigger_offset == 1024 && !ui.running);
    assert(scope_crossing_q12 == -1); // no sampled edge, do not reuse the previous phase
    unsigned before = arm_count;
    scope_step_timebase(-1);
    assert(scope_frame_held() && scope_hold_view.count && arm_count == before);
    assert(scope_capture_window_start() + scope_trigger_screen_sample_pos() == 1024);
    scope_step_timebase(1);
    assert(!scope_hold_view.count && scope_frame_held() && arm_count == before);
    ui.running = 1;
    ui.scope_trigger_mode = SCOPE_TRIGGER_FREE;
    assert(!test_poll_frame() && (armed_config & 1));
    assert(test_poll_frame() && !scope_trigger_locked && ui.running);
    puts("Legacy ring: wait, force once, real READY, channel, anchor, SINGLE and FREE passed");
}

// NORM must flush the last delayed readout without rearming the FPGA.
static void check_normal_readout_tail(void) {
    setup();
    ui.scope_trigger_mode = SCOPE_TRIGGER_NORMAL;
    scope_ring_select(0);
    scope_readouts.delay_ms = 0;
    scope_refresh_readouts();
    ++scope_frame_id;
    scope_refresh_readouts();
    scope_paint_pending = 0;
    assert(!scope_step_frames(40).paint);
    scope_elapse_readouts(250);
    scope_frame_step_t tail = scope_step_frames(250);
    assert(tail.paint && tail.tail && !tail.rearm);
    scope_refresh_readouts();
    assert(!scope_step_frames(40).paint);
}

int main(void) {
    check_trigger_modes();
    check_adaptive_window();
    check_capture_clock();
    check_normal_readout_tail();
    check_peak_detect();
    check_single_channel();
}
