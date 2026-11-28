#pragma once
#include "board.h"

static inline uint32_t input_repeat_event(uint32_t now,
                                   uint32_t last,
                                   uint32_t key,
                                   uint16_t *hold_ms,
                                   uint16_t *repeat_ms,
                                   uint32_t elapsed_ms) {
    enum {
        REPEAT_START_MS = 360,
        REPEAT_FAST_MS = 900,
        REPEAT_SLOW_INTERVAL_MS = 120,
        REPEAT_FAST_INTERVAL_MS = 40,
    };
    uint16_t interval;

    if (!(now & key)) {
        *hold_ms = 0;
        *repeat_ms = 0;
        return 0;
    }
    if (!(last & key)) {
        *hold_ms = 0;
        *repeat_ms = 0;
        return 0;
    }

    if (*hold_ms < 2000u) {
        uint32_t next = *hold_ms + elapsed_ms;
        *hold_ms = next >= 2000u ? 2000u : (uint16_t)next;
    }
    if (*hold_ms < REPEAT_START_MS) {
        return 0;
    }

    interval = *hold_ms >= REPEAT_FAST_MS ? REPEAT_FAST_INTERVAL_MS : REPEAT_SLOW_INTERVAL_MS;
    uint32_t next = *repeat_ms + elapsed_ms;
    if (next >= interval) {
        *repeat_ms = 0;
        return key | KEY_REPEAT;
    }
    *repeat_ms = (uint16_t)next;
    return 0;
}

static inline uint32_t input_short_long_event(uint32_t now,
                                       uint32_t last,
                                       uint32_t key,
                                       uint32_t long_key,
                                       uint16_t *hold_ms,
                                       uint8_t *long_sent,
                                       uint32_t elapsed_ms) {
    enum {
        LONG_PRESS_MS = 700,
    };

    if (now & key) {
        if (!(last & key)) {
            *hold_ms = 0;
            *long_sent = 0;
            return 0;
        }
        if (!*long_sent) {
            if (*hold_ms < LONG_PRESS_MS) {
                uint32_t next = *hold_ms + elapsed_ms;
                *hold_ms = next >= LONG_PRESS_MS ? LONG_PRESS_MS : (uint16_t)next;
            }
            if (*hold_ms >= LONG_PRESS_MS) {
                *long_sent = 1;
                return long_key;
            }
        }
        return 0;
    }

    if (last & key) {
        uint32_t event = *long_sent ? 0u : key;
        *hold_ms = 0;
        *long_sent = 0;
        return event;
    }

    *hold_ms = 0;
    *long_sent = 0;
    return 0;
}
