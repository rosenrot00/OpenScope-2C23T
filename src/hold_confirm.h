#ifndef HOLD_CONFIRM_MODULE_H
#define HOLD_CONFIRM_MODULE_H

#include <stdint.h>

// Confirm a destructive action by holding a key, not by pressing it again: a
// double press must not erase anything. The key has to be released once after
// the request (the press that opened the dialog does not count), then held for
// the full time; releasing early starts over.
typedef struct {
    uint8_t armed;
    uint16_t held_ms;
} hold_confirm_t;

void hold_confirm_start(hold_confirm_t *hold);
// Returns 1 once the key has been held long enough.
uint8_t hold_confirm_tick(hold_confirm_t *hold, uint8_t key_down, uint32_t elapsed_ms, uint16_t needed_ms);
// Progress of the current hold in percent, for a bar.
uint8_t hold_confirm_percent(const hold_confirm_t *hold, uint16_t needed_ms);

#endif
