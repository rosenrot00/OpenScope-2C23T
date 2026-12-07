// Small text helpers for decoded meter readings. No hardware, no state.
#include "dmm_text.h"

uint8_t char_is_digit(char c) {
    return c >= '0' && c <= '9';
}

uint8_t text_equal(const char *a, const char *b) {
    while (*a && *b) {
        if (*a++ != *b++) {
            return 0;
        }
    }
    return *a == *b;
}

void text_copy(char *dst, const char *src, uint8_t max_len) {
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

uint8_t text_has_char(const char *text, char needle) {
    while (*text) {
        if (*text++ == needle) {
            return 1;
        }
    }
    return 0;
}

uint8_t text_alpha_count(const char *text) {
    uint8_t count = 0;

    while (*text) {
        if (!char_is_digit(*text) && *text != '.') {
            ++count;
        }
        ++text;
    }
    return count;
}

void normalize_plain_numeric_text(char text[10]) {
    uint8_t start = 0;

    if (!text[0] || text_has_char(text, '.')) {
        return;
    }
    while (text[start] == '0' && text[start + 1u]) {
        ++start;
    }
    if (start) {
        text_copy(text, &text[start], 10);
    }
}

const char *dmm_auto_title(const char *unit, const char *value, uint8_t is_ac) {
    // Every unit format_unit (dmm.c) spells, by the quantity it measures.
    static const struct {
        const char *unit;
        const char *title;
    } titles[] = {
        {"OHM", "Auto \xC2\xB7 Resistance"}, {"KOHM", "Auto \xC2\xB7 Resistance"}, {"MOHM", "Auto \xC2\xB7 Resistance"},
        {"F", "Auto \xC2\xB7 Capacitance"}, {"NF", "Auto \xC2\xB7 Capacitance"},
        {"UF", "Auto \xC2\xB7 Capacitance"}, {"MF", "Auto \xC2\xB7 Capacitance"},
        {"A", "Auto \xC2\xB7 Current"}, {"MA", "Auto \xC2\xB7 Current"}, {"UA", "Auto \xC2\xB7 Current"},
        {"DEG", "Auto \xC2\xB7 Temperature"},
    };

    if (text_equal(value, "AUTO")) {
        return "Auto Detect";
    }
    if (text_equal(unit, "V") || text_equal(unit, "MV")) {
        return is_ac ? "Auto \xC2\xB7 AC Voltage" : "Auto \xC2\xB7 DC Voltage";
    }
    for (uint8_t i = 0; i < sizeof(titles) / sizeof(titles[0]); ++i) {
        if (text_equal(unit, titles[i].unit)) {
            return titles[i].title;
        }
    }
    return "Auto Detect";
}

void format_millivolts(uint16_t mv, char out[8]) {
    uint16_t hundredths = (uint16_t)((mv % 1000u) / 10u);

    out[0] = (char)('0' + (mv / 10000u) % 10u);
    out[1] = (char)('0' + (mv / 1000u) % 10u);
    out[2] = '.';
    out[3] = (char)('0' + hundredths / 10u);
    out[4] = (char)('0' + hundredths % 10u);
    out[5] = ' ';
    out[6] = 'V';
    out[7] = 0;
    if (out[0] == '0') {
        text_copy(out, &out[1], 8);
    }
}
