#ifndef BATTERY_CALC_MODULE_H
#define BATTERY_CALC_MODULE_H

#include <stdint.h>

// The battery reaches PA2 through a 1:2 divider; the ADC is 12 bit.
enum {
    BATTERY_DIVIDER_RATIO = 2,
    BATTERY_ADC_FULL_SCALE = 4095,
    // Internal reference VINTRV on ADC1_IN17: 1.2 V +-3.3 %, independent of
    // VDDA (Artery AN0074, section 4.1).
    BATTERY_VINTRV_MV = 1200,
};

// State of charge of the Li-ion cell from its voltage.
uint8_t battery_percent_from_mv(uint16_t mv);
// Battery voltage from equally many battery and VINTRV samples. Unlike the
// ratiometric reading it stays right when VDDA sags near the regulator dropout.
uint16_t battery_mv_from_reference(uint32_t battery_raw_sum, uint32_t reference_raw_sum);
// VDDA (the ADC reference) from the VINTRV reading.
uint16_t battery_vdda_mv(uint32_t reference_raw_sum, uint8_t samples);

#endif
