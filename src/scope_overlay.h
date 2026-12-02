#ifndef SCOPE_OVERLAY_MODULE_H
#define SCOPE_OVERLAY_MODULE_H

#include <stdint.h>

// A screen rectangle; x1 and y1 are exclusive. Empty when x1 <= x0 or y1 <= y0.
typedef struct {
    int16_t x0;
    int16_t y0;
    int16_t x1;
    int16_t y1;
} scope_box_t;

enum {
    SCOPE_OVERLAY_GAP_PX = 3, // clear space between the trigger tag or line and a pill
};

uint8_t scope_box_overlaps(scope_box_t a, scope_box_t b);
// The trigger-level tag, moved off the measurement pills (one box per
// channel): into the gap left of the pill it hits, else above the pills it
// would cover. A tag that hits nothing, or has no free place, stays.
scope_box_t scope_trigger_tag_place(scope_box_t tag, const scope_box_t pills[2], scope_box_t plot);

#endif
