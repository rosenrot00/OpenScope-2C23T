#pragma once
#include <stdint.h>

enum {
    SCOPE_X_DIVS = 12,
    SCOPE_SLOW_ROLL_MAX_POINTS = 300,
    SCOPE_TIMEBASE_DEFAULT = 4,
    SCOPE_TIMEBASE_COUNT = 26,
#if HW_TARGET_HW40
    // Stock 2.1.0 index 21 is 100 ms/div; our table starts at 50, not 10 ns/div.
    SCOPE_SLOW_ROLL_TIMEBASE_START = 19,
#else
    SCOPE_SLOW_ROLL_TIMEBASE_START = 18,
#endif
};

// One unit is one tenth of a horizontal division, in nanoseconds.
extern const uint32_t scope_timebase_unit_ns[];
uint16_t scope_roll_sample_ms(uint8_t timebase);
