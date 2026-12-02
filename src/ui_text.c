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
