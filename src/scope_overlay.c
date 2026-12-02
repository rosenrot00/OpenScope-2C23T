// Where overlays on the scope plot go so that they do not hide each other.
// Pure geometry: no drawing, no state.
#include "scope_overlay.h"

enum { PILL_COUNT = 2 };

static uint8_t box_empty(scope_box_t b) {
    return b.x1 <= b.x0 || b.y1 <= b.y0;
}

uint8_t scope_box_overlaps(scope_box_t a, scope_box_t b) {
    if (box_empty(a) || box_empty(b)) {
        return 0;
    }
    return a.x0 < b.x1 && b.x0 < a.x1 && a.y0 < b.y1 && b.y0 < a.y1;
}

static uint8_t box_inside(scope_box_t inner, scope_box_t outer) {
    return inner.x0 >= outer.x0 && inner.x1 <= outer.x1 && inner.y0 >= outer.y0 && inner.y1 <= outer.y1;
}

static uint8_t tag_is_free(scope_box_t tag, const scope_box_t pills[PILL_COUNT], scope_box_t plot) {
    for (uint8_t i = 0; i < PILL_COUNT; ++i) {
        if (scope_box_overlaps(tag, pills[i])) {
            return 0;
        }
    }
    return box_inside(tag, plot);
}

static scope_box_t box_moved(scope_box_t b, int16_t dx, int16_t dy) {
    scope_box_t moved = {(int16_t)(b.x0 + dx), (int16_t)(b.y0 + dy), (int16_t)(b.x1 + dx), (int16_t)(b.y1 + dy)};
    return moved;
}

scope_box_t scope_trigger_tag_place(scope_box_t tag, const scope_box_t pills[2], scope_box_t plot) {
    int16_t left_of = tag.x1;
    int16_t above = tag.y1;
    uint8_t hit = 0;

    // The tag sits at the plot's right edge, so a pill it hits is to its
    // right or under it: try the gap just left of the leftmost such pill,
    // then the band just above the highest one.
    for (uint8_t i = 0; i < PILL_COUNT; ++i) {
        if (scope_box_overlaps(tag, pills[i])) {
            left_of = pills[i].x0 < left_of ? pills[i].x0 : left_of;
            above = pills[i].y0 < above ? pills[i].y0 : above;
            hit = 1;
        }
    }
    if (!hit) {
        return tag;
    }
    {
        scope_box_t in_gap = box_moved(tag, (int16_t)(left_of - SCOPE_OVERLAY_GAP_PX - tag.x1), 0);
        scope_box_t lifted = box_moved(tag, 0, (int16_t)(above - SCOPE_OVERLAY_GAP_PX - tag.y1));
        if (tag_is_free(in_gap, pills, plot)) {
            return in_gap;
        }
        if (tag_is_free(lifted, pills, plot)) {
            return lifted;
        }
    }
    return tag;
}
