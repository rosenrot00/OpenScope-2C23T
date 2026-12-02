// Battery arithmetic: state of charge and voltage from raw ADC readings.
// No hardware access.
#include "battery_calc.h"

uint8_t battery_percent_from_mv(uint16_t mv) {
    if (mv >= 4100u) {
        return 100;
    }
    if (mv >= 4000u) {
        return (uint8_t)(95u + (uint32_t)(mv - 4000u) * 5u / 100u);
    }
    if (mv >= 3900u) {
        return (uint8_t)(90u + (uint32_t)(mv - 3900u) * 5u / 100u);
    }
    if (mv >= 3800u) {
        return (uint8_t)(85u + (uint32_t)(mv - 3800u) * 5u / 100u);
    }
    if (mv >= 3700u) {
        return (uint8_t)(75u + (uint32_t)(mv - 3700u) * 10u / 100u);
    }
    if (mv >= 3600u) {
        return (uint8_t)(50u + (uint32_t)(mv - 3600u) * 25u / 100u);
    }
    if (mv >= 3500u) {
        return (uint8_t)(35u + (uint32_t)(mv - 3500u) * 15u / 100u);
    }
    if (mv >= 3400u) {
        return (uint8_t)(15u + (uint32_t)(mv - 3400u) * 20u / 100u);
    }
    if (mv >= 3300u) {
        return (uint8_t)(5u + (uint32_t)(mv - 3300u) * 10u / 100u);
    }
    if (mv >= 3200u) {
        return (uint8_t)(1u + (uint32_t)(mv - 3200u) * 4u / 100u);
    }
    return 0;
}

uint16_t battery_mv_from_reference(uint32_t battery_raw_sum, uint32_t reference_raw_sum) {
    uint32_t mv;

    if (!reference_raw_sum) {
        return 0;
    }
    // Sums of at most 64 samples keep the product below 2^32 (1200 * 2 * 64 * 4095).
    mv = (battery_raw_sum * (uint32_t)(BATTERY_VINTRV_MV * BATTERY_DIVIDER_RATIO) + reference_raw_sum / 2u) /
         reference_raw_sum;
    return mv > 0xFFFFu ? 0xFFFFu : (uint16_t)mv;
}

uint16_t battery_vdda_mv(uint32_t reference_raw_sum, uint8_t samples) {
    if (!reference_raw_sum) {
        return 0;
    }
    uint32_t mv = ((uint32_t)BATTERY_VINTRV_MV * BATTERY_ADC_FULL_SCALE * samples + reference_raw_sum / 2u) /
                  reference_raw_sum;
    return mv > 0xFFFFu ? 0xFFFFu : (uint16_t)mv;
}
