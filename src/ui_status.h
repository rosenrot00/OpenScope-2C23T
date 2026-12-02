#ifndef UI_STATUS_MODULE_H
#define UI_STATUS_MODULE_H

#include <stdint.h>

// One value of a compact strip in the status bar, as coloured text.
typedef struct {
    const char *text;
    uint16_t fg;
} ui_status_item_t;

// How many leading items of the given widths fit into space_px, gap_px apart.
uint8_t ui_status_fit_count(const uint16_t *widths_px, uint8_t count, uint16_t gap_px, uint16_t space_px);
// Draws the leading items that fit between left and right (exclusive) in the
// status bar; items that do not fit are dropped from the right.
void ui_status_strip_draw(int16_t left, int16_t right, const ui_status_item_t *items, uint8_t count);

#endif
