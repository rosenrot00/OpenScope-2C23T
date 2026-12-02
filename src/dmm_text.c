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
