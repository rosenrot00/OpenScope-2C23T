#include "../src/hold_confirm.h"

#include <assert.h>
#include <stdio.h>

enum { NEEDED_MS = 2000, TICK_MS = 20 };

static uint8_t hold_for(hold_confirm_t *hold, uint32_t ms) {
    uint8_t done = 0;
    for (uint32_t t = 0; t < ms && !done; t += TICK_MS) {
        done = hold_confirm_tick(hold, 1, TICK_MS, NEEDED_MS);
    }
    return done;
}

// The press that opened the dialog may still be down: it must not count.
static void test_opening_press_does_not_count(void) {
    hold_confirm_t hold;

    hold_confirm_start(&hold);
    assert(!hold_for(&hold, 5000));
    assert(hold_confirm_percent(&hold, NEEDED_MS) == 0);
}

// A double press (release, short press) never confirms.
static void test_double_press_does_not_confirm(void) {
    hold_confirm_t hold;

    hold_confirm_start(&hold);
    assert(!hold_confirm_tick(&hold, 0, TICK_MS, NEEDED_MS));
    assert(!hold_for(&hold, 200));
    assert(!hold_confirm_tick(&hold, 0, TICK_MS, NEEDED_MS));
    assert(hold_confirm_percent(&hold, NEEDED_MS) == 0);
}

static void test_full_hold_confirms_and_release_restarts(void) {
    hold_confirm_t hold;

    hold_confirm_start(&hold);
    (void)hold_confirm_tick(&hold, 0, TICK_MS, NEEDED_MS);
    assert(!hold_for(&hold, 1000));
    assert(hold_confirm_percent(&hold, NEEDED_MS) == 50);
    (void)hold_confirm_tick(&hold, 0, TICK_MS, NEEDED_MS);
    assert(hold_confirm_percent(&hold, NEEDED_MS) == 0);
    assert(!hold_for(&hold, NEEDED_MS - TICK_MS));
    assert(hold_confirm_tick(&hold, 1, TICK_MS, NEEDED_MS));
    assert(hold_confirm_percent(&hold, NEEDED_MS) == 100);
    assert(!hold_confirm_tick(&hold, 1, TICK_MS, NEEDED_MS)); // only one confirmation per press
}

// One late tick after a stall of several seconds is not a 2 s hold.
static void test_stall_does_not_confirm(void) {
    hold_confirm_t hold;

    hold_confirm_start(&hold);
    (void)hold_confirm_tick(&hold, 0, TICK_MS, NEEDED_MS);
    assert(!hold_confirm_tick(&hold, 1, 5000u, NEEDED_MS));
    assert(!hold_for(&hold, NEEDED_MS - TICK_MS));
    assert(!hold_confirm_tick(&hold, 1, 5000u, NEEDED_MS));
    assert(hold_confirm_percent(&hold, NEEDED_MS) == 0);
}

int main(void) {
    test_stall_does_not_confirm();
    test_opening_press_does_not_count();
    test_double_press_does_not_confirm();
    test_full_hold_confirms_and_release_restarts();
    puts("Hold to confirm: opening press, double press, full hold and release passed");
    return 0;
}
