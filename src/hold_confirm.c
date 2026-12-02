// Hold-to-confirm for destructive actions. No hardware access.
#include "hold_confirm.h"

enum { HOLD_CONFIRM_TICK_MAX_MS = 100 };

void hold_confirm_start(hold_confirm_t *hold) {
    hold->armed = 0;
    hold->held_ms = 0;
}

uint8_t hold_confirm_tick(hold_confirm_t *hold, uint8_t key_down, uint32_t elapsed_ms, uint16_t needed_ms) {
    if (!key_down) {
        hold->armed = 1;
        hold->held_ms = 0;
        return 0;
    }
    if (!hold->armed) {
        return 0;
    }
    // A stalled main loop (blocking screenshot) must not count as holding.
    if (elapsed_ms > HOLD_CONFIRM_TICK_MAX_MS) {
        hold->held_ms = 0;
        return 0;
    }
    if (elapsed_ms >= (uint32_t)needed_ms - hold->held_ms) {
        hold->held_ms = needed_ms;
        hold->armed = 0;
        return 1;
    }
    hold->held_ms = (uint16_t)(hold->held_ms + elapsed_ms);
    return 0;
}

uint8_t hold_confirm_percent(const hold_confirm_t *hold, uint16_t needed_ms) {
    if (!needed_ms) {
        return 0;
    }
    return (uint8_t)((uint32_t)hold->held_ms * 100u / needed_ms);
}
