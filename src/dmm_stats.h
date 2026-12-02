#ifndef DMM_STATS_MODULE_H
#define DMM_STATS_MODULE_H

#include <stdint.h>

// Min, max and exact mean of fixed-point multimeter readings. The mean is kept
// as quotient and remainder (sum = mean_floor * count + remainder), so it never
// stalls and needs no 64-bit division, which the bare-metal build cannot link.
typedef struct {
    uint32_t count;
    int32_t min;
    int32_t max;
    int32_t mean_floor;
    int32_t remainder; // 0 <= remainder < count
} dmm_running_t;

void dmm_running_start(dmm_running_t *run, int32_t sample);
void dmm_running_add(dmm_running_t *run, int32_t sample);
// Mean rounded half up.
int32_t dmm_running_mean(const dmm_running_t *run);

// "12.3" with 3 decimals -> 12300. Returns 0 for anything but [-]digits[.digits].
uint8_t parse_fixed_decimal(const char *text, uint8_t decimals, int32_t *out);

#endif
