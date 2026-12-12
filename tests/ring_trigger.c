#define main software_reference_tests
#include "scope_measurements.c"
#undef main

static unsigned armed_config = 1;
uint8_t scope_hw_ring_select(uint8_t ch, uint8_t level, uint8_t falling, uint8_t force) {
    unsigned config = force ? 1u : (unsigned)(ch << 10 | falling << 9 | level << 1);
    unsigned changed = config != armed_config;
    armed_config = config;
    return changed;
}

int main(void) {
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
    ui.scope_trigger_mode = SCOPE_TRIGGER_SINGLE;
    memset(scope_samples, 100, sizeof(scope_samples));
    assert(test_poll_frame() && scope_trigger_locked && scope_trigger_offset == 1024 && !ui.running);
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
