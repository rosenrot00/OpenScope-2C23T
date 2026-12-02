// Small text helpers of the user interface. No hardware, no state.
#include "ui_text.h"

void ui_text_copy(char *dst, const char *src, uint8_t max_len) {
    uint8_t i = 0;

    if (!max_len) {
        return;
    }
    while (i < (uint8_t)(max_len - 1u) && src[i]) {
        dst[i] = src[i];
        ++i;
    }
    dst[i] = 0;
}

void ui_text_append(char *dst, const char *src, uint8_t max_len) {
    uint8_t pos = 0;

    if (!max_len) {
        return;
    }
    while (pos < (uint8_t)(max_len - 1u) && dst[pos]) {
        ++pos;
    }
    while (pos < (uint8_t)(max_len - 1u) && *src) {
        dst[pos++] = *src++;
    }
    dst[pos] = 0;
}

uint8_t ui_text_equal(const char *a, const char *b) {
    while (*a && *b) {
        if (*a++ != *b++) {
            return 0;
        }
    }
    return *a == *b;
}

void scope_format_u32(char *out, uint32_t value) {
    char tmp[11];
    uint8_t i = 0;
    uint8_t j = 0;

    if (!value) {
        out[0] = '0';
        out[1] = 0;
        return;
    }
    while (value && i < sizeof(tmp)) {
        tmp[i++] = (char)('0' + value % 10u);
        value /= 10u;
    }
    while (i) {
        out[j++] = tmp[--i];
    }
    out[j] = 0;
}

uint8_t scope_text_len(const char *text) {
    uint8_t len = 0;

    while (text[len]) {
        ++len;
    }
    return len;
}

void format_u8_2(uint8_t value, char out[3]) {
    if (value > 99u) {
        value = 99u;
    }
    out[0] = (char)('0' + value / 10u);
    out[1] = (char)('0' + value % 10u);
    out[2] = 0;
}

void format_u16_3(uint16_t value, char out[4]) {
    if (value > 999u) {
        value = 999u;
    }
    out[0] = (char)('0' + value / 100u);
    out[1] = (char)('0' + (value / 10u) % 10u);
    out[2] = (char)('0' + value % 10u);
    out[3] = 0;
}

uint8_t editor_dim_digits(const char *digits, uint8_t count) {
    uint8_t dim = 0;

    if (!digits || count < 2u) {
        return 0;
    }
    while (dim < (uint8_t)(count - 1u) && digits[dim] == '0') {
        ++dim;
    }
    return dim;
}

void scope_format_frequency_reading(char out[12], float hz) {
    char number[11];
    uint32_t value_x10;
    const char *unit;
    uint8_t n;

    // Lower case k, and Hz with only the H capital: the case is the unit.
    if (hz < 1000u) {
        value_x10 = (uint32_t)(hz * 10.0f + 0.5f);
        unit = "Hz";
    } else if (hz < 1000000u) {
        value_x10 = (uint32_t)(hz / 100.0f + 0.5f);
        unit = "kHz";
    } else {
        value_x10 = (uint32_t)(hz / 100000.0f + 0.5f);
        unit = "MHz";
    }
    scope_format_u32(number, value_x10 / 10u);
    ui_text_copy(out, number, 8);
    n = scope_text_len(number);
    out[n++] = '.';
    out[n++] = (char)('0' + value_x10 % 10u);
    while (*unit && n < 11u) {
        out[n++] = *unit++;
    }
    out[n] = 0;
}

// Appends value as exactly count digits, with leading zeros.
static void append_digits(char *dst, uint32_t value, uint8_t count, uint8_t max_len) {
    char digits[11];
    uint8_t i = count < sizeof(digits) - 1u ? count : (uint8_t)(sizeof(digits) - 1u);

    digits[i] = 0;
    while (i) {
        digits[--i] = (char)('0' + value % 10u);
        value /= 10u;
    }
    ui_text_append(dst, digits, max_len);
}

void format_frequency_hz(char out[16], uint32_t hz) {
    enum { SIGNIFICANT_DIGITS = 4, OUT_LEN = 16 };
    static const uint32_t unit_hz[] = {1u, 1000u, 1000000u};
    static const char *const unit_text[] = {" Hz", " kHz", " MHz"};
    static const uint32_t pow10[] = {1u, 10u, 100u, 1000u};
    uint8_t u = hz >= 1000000u ? 2u : (hz >= 1000u ? 1u : 0u);

    scope_format_u32(out, hz / unit_hz[u]);
    if (u) {
        // The whole part has one to three digits; the rest are decimals.
        uint8_t decimals = (uint8_t)(SIGNIFICANT_DIGITS - scope_text_len(out));
        ui_text_append(out, ".", OUT_LEN);
        append_digits(out, (hz % unit_hz[u]) / (unit_hz[u] / pow10[decimals]), decimals, OUT_LEN);
    }
    ui_text_append(out, unit_text[u], OUT_LEN);
}

void format_gen_summary(char out[32], const char *wave, uint8_t amp_tenths_v, uint8_t duty_percent) {
    enum { OUT_LEN = 32 };
    static const char separator[] = " \xC2\xB7 ";
    char number[11];

    out[0] = 0;
    if (wave[0]) {
        ui_text_append(out, wave, OUT_LEN);
        ui_text_append(out, separator, OUT_LEN);
    }
    scope_format_u32(number, amp_tenths_v / 10u);
    ui_text_append(out, number, OUT_LEN);
    ui_text_append(out, ".", OUT_LEN);
    append_digits(out, amp_tenths_v % 10u, 1, OUT_LEN);
    ui_text_append(out, " V", OUT_LEN);
    if (duty_percent) {
        ui_text_append(out, separator, OUT_LEN);
        scope_format_u32(number, duty_percent);
        ui_text_append(out, number, OUT_LEN);
        ui_text_append(out, " %", OUT_LEN);
    }
}
