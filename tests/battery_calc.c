#include "../src/battery_calc.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

enum { SAMPLES = 16 };

// Raw 12-bit code for a pin voltage at a given ADC reference (VDDA).
static uint32_t code(uint32_t pin_mv, uint32_t vdda_mv) {
    return (pin_mv * BATTERY_ADC_FULL_SCALE + vdda_mv / 2u) / vdda_mv;
}

static void assert_near(uint32_t value, uint32_t expected, uint32_t tolerance) {
    assert((uint32_t)labs((long)value - (long)expected) <= tolerance);
}

// With VDDA at its nominal 3.3 V both readings agree.
static void test_nominal_supply(void) {
    uint32_t reference = code(BATTERY_VINTRV_MV, 3300u) * SAMPLES;
    uint32_t battery = code(4160u / BATTERY_DIVIDER_RATIO, 3300u) * SAMPLES;

    assert_near(battery_mv_from_reference(battery, reference), 4160u, 3u);
    assert_near(battery_vdda_mv(reference, SAMPLES), 3300u, 3u);
}

// Near the regulator dropout VDDA follows the cell down. The ratiometric
// reading (VDDA assumed 3.3 V) then reads high exactly when the cell is
// nearly empty: 3.2 V at VDDA 3.0 V shows as about 3.52 V.
static void test_sagging_supply(void) {
    uint32_t reference = code(BATTERY_VINTRV_MV, 3000u) * SAMPLES;
    uint32_t battery = code(3200u / BATTERY_DIVIDER_RATIO, 3000u) * SAMPLES;
    uint32_t ratiometric = battery / SAMPLES * 3300u * BATTERY_DIVIDER_RATIO / BATTERY_ADC_FULL_SCALE;

    assert_near(ratiometric, 3520u, 5u);
    assert_near(battery_mv_from_reference(battery, reference), 3200u, 3u);
    assert_near(battery_vdda_mv(reference, SAMPLES), 3000u, 3u);
}

static void test_no_reference_reading(void) {
    assert(battery_mv_from_reference(1000u, 0u) == 0u);
    assert(battery_vdda_mv(0u, SAMPLES) == 0u);
}

static void test_percent_curve(void) {
    assert(battery_percent_from_mv(4160u) == 100u);
    assert(battery_percent_from_mv(4000u) == 95u);
    assert(battery_percent_from_mv(3700u) == 75u);
    assert(battery_percent_from_mv(3200u) == 1u);
    assert(battery_percent_from_mv(3100u) == 0u);
}

int main(void) {
    test_nominal_supply();
    test_sagging_supply();
    test_no_reference_reading();
    test_percent_curve();
    puts("Battery: reference-based voltage, VDDA estimate and charge curve passed");
    return 0;
}
