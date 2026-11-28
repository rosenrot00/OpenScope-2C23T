#include "scope_timebase.h"

const uint32_t scope_timebase_unit_ns[] = {
    5u, 10u, 20u, 50u, 100u, 200u, 500u,
    1000u, 2000u, 5000u, 10000u, 20000u, 50000u,
    100000u, 200000u, 500000u, 1000000u, 2000000u, 5000000u,
    10000000u, 20000000u, 50000000u, 100000000u, 200000000u,
    500000000u, 1000000000u,
};
_Static_assert(sizeof(scope_timebase_unit_ns) / sizeof(scope_timebase_unit_ns[0]) == SCOPE_TIMEBASE_COUNT, "timebase count");

uint16_t scope_roll_sample_ms(uint8_t timebase) {
    if (timebase >= SCOPE_TIMEBASE_COUNT) timebase = SCOPE_TIMEBASE_DEFAULT;
    uint32_t div_ms = (scope_timebase_unit_ns[timebase] + 50000u) / 100000u;
    uint32_t interval = (div_ms * SCOPE_X_DIVS + SCOPE_SLOW_ROLL_MAX_POINTS / 2u) /
                        SCOPE_SLOW_ROLL_MAX_POINTS;
    return interval ? (uint16_t)interval : 1u;
}
