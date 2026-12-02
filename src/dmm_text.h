#ifndef DMM_TEXT_MODULE_H
#define DMM_TEXT_MODULE_H

#include <stdint.h>

uint8_t char_is_digit(char c);
uint8_t text_equal(const char *a, const char *b);
// Copies at most max_len - 1 characters and always terminates dst.
void text_copy(char *dst, const char *src, uint8_t max_len);
uint8_t text_has_char(const char *text, char needle);
// Counts characters that are neither digits nor a decimal point.
uint8_t text_alpha_count(const char *text);
// Drops leading zeros of an integer reading ("0012" -> "12"); decimals stay as sent.
void normalize_plain_numeric_text(char text[10]);

#endif
