#ifndef UI_TEXT_MODULE_H
#define UI_TEXT_MODULE_H

#include <stdint.h>

// Copies at most max_len - 1 characters and always terminates dst.
void ui_text_copy(char *dst, const char *src, uint8_t max_len);
// Appends src to dst within max_len, always terminated.
void ui_text_append(char *dst, const char *src, uint8_t max_len);
uint8_t ui_text_equal(const char *a, const char *b);
// Unsigned decimal without leading zeros.
void scope_format_u32(char *out, uint32_t value);

#endif
