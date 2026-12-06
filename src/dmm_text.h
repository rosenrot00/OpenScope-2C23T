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

// Reading-card title in AUTO: the quantity the meter IC detected, named from
// the wire unit ("KOHM" -> "Auto \xC2\xB7 Resistance"). For voltage readings,
// is_ac (frame[2] bit 0) distinguishes "Auto \xC2\xB7 AC Voltage" from
// "Auto \xC2\xB7 DC Voltage". "Auto Detect" while the IC still shows AUTO or the
// unit is unknown.
const char *dmm_auto_title(const char *unit, const char *value, uint8_t is_ac);
// 3950 -> "3.95 V", 12340 -> "12.34 V" (truncated to hundredths).
void format_millivolts(uint16_t mv, char out[8]);

#endif
