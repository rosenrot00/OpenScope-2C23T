#include "../src/scope_overlay.h"

#include <assert.h>
#include <stdio.h>

// Geometry of the preview's scope-1: plot, one Vpp pill per channel on the
// bottom row and the "-0.1 V" trigger tag just above the trigger line.
static const scope_box_t PLOT = {8, 28, 312, 218};
static const scope_box_t CH1_PILLS = {14, 198, 106, 215};
static const scope_box_t CH2_PILLS = {214, 198, 306, 215};
static const scope_box_t TAG = {249, 194, 306, 208};

static uint8_t box_equal(scope_box_t a, scope_box_t b) {
    return a.x0 == b.x0 && a.y0 == b.y0 && a.x1 == b.x1 && a.y1 == b.y1;
}

static void test_overlap(void) {
    scope_box_t empty = {0, 0, 0, 0};
    scope_box_t right_of = {306, 198, 320, 215};
    assert(scope_box_overlaps(TAG, CH2_PILLS));
    assert(!scope_box_overlaps(TAG, CH1_PILLS));
    assert(!scope_box_overlaps(CH2_PILLS, right_of)); // touching edges are apart
    assert(!scope_box_overlaps(TAG, empty));
}

// A tag that hits nothing stays where it is.
static void test_free_tag_stays(void) {
    scope_box_t pills[2] = {CH1_PILLS, {0, 0, 0, 0}};
    assert(box_equal(scope_trigger_tag_place(TAG, pills, PLOT), TAG));
}

// The tag hidden under the CH2 pill moves into the gap left of it, on the
// same height so it still sits on the trigger line.
static void test_tag_moves_into_gap(void) {
    scope_box_t pills[2] = {CH1_PILLS, CH2_PILLS};
    scope_box_t expected = {154, 194, 211, 208};
    assert(box_equal(scope_trigger_tag_place(TAG, pills, PLOT), expected));
}

// No room between the pills: the tag goes above them instead.
static void test_tag_lifts_above_pills(void) {
    scope_box_t pills[2] = {{14, 198, 180, 215}, CH2_PILLS};
    scope_box_t expected = {249, 181, 306, 195};
    assert(box_equal(scope_trigger_tag_place(TAG, pills, PLOT), expected));
}

// Neither place fits in the plot: the tag stays rather than leave it.
static void test_tag_without_room_stays(void) {
    scope_box_t pills[2] = {{14, 198, 180, 215}, CH2_PILLS};
    scope_box_t low_plot = {8, 190, 312, 218};
    assert(box_equal(scope_trigger_tag_place(TAG, pills, low_plot), TAG));
}

int main(void) {
    test_overlap();
    test_free_tag_stays();
    test_tag_moves_into_gap();
    test_tag_lifts_above_pills();
    test_tag_without_room_stays();
    printf("Scope overlay: trigger tag placement around measurement pills passed\n");
    return 0;
}
