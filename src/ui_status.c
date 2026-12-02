// Compact value strip in the status bar, between the title and the icons.
#include "ui_status.h"

#include "gfx.h"
#include "ui_palette.h"

enum {
    STRIP_MAX_ITEMS = 8,
    STRIP_GAP_PX = 6,
    STRIP_TEXT_Y = 5, // same line as the status bar title
};

uint8_t ui_status_fit_count(const uint16_t *widths_px, uint8_t count, uint16_t gap_px, uint16_t space_px) {
    uint32_t used = 0;
    uint8_t fit = 0;

    while (fit < count) {
        uint32_t next = used + (fit ? gap_px : 0u) + widths_px[fit];
        if (next > space_px) {
            break;
        }
        used = next;
        ++fit;
    }
    return fit;
}

void ui_status_strip_draw(int16_t left, int16_t right, const ui_status_item_t *items, uint8_t count) {
    uint16_t widths[STRIP_MAX_ITEMS];
    int16_t x = left;

    if (right <= left) {
        return;
    }
    if (count > STRIP_MAX_ITEMS) {
        count = STRIP_MAX_ITEMS;
    }
    for (uint8_t i = 0; i < count; ++i) {
        widths[i] = gfx_text_width(&font_small, items[i].text);
    }
    count = ui_status_fit_count(widths, count, STRIP_GAP_PX, (uint16_t)(right - left));
    for (uint8_t i = 0; i < count; ++i) {
        gfx_text(x, STRIP_TEXT_Y, &font_small, items[i].text, items[i].fg, D_BG);
        x = (int16_t)(x + (int16_t)widths[i] + STRIP_GAP_PX);
    }
}
