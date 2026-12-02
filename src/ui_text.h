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
uint8_t scope_text_len(const char *text);
// Two and three zero-padded digits, clamped to 99 and 999.
void format_u8_2(uint8_t value, char out[3]);
void format_u16_3(uint16_t value, char out[4]);
// How many leading digits are zeros that carry nothing. The last place is
// never counted, so a value of zero still shows one solid 0 rather than
// fading away altogether.
uint8_t editor_dim_digits(const char *digits, uint8_t count);
// A measured frequency with one decimal: "12.5kHz", "50.0Hz".
void scope_format_frequency_reading(char out[12], float hz);

#endif
