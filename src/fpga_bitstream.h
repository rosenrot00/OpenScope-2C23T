#pragma once

#include <stdint.h>

extern const uint8_t fpga_packed[];
extern const unsigned fpga_packed_size, fpga_image_size;

static inline int fpga_stream_image(const uint8_t *p, unsigned size, unsigned remaining,
                                    void (*send)(uint8_t)) {
    while (size) {
        uint8_t tag = *p++;
        unsigned n = (tag & 127u) + 1u;
        unsigned used = tag & 128u ? 1u : n;
        if (used > --size || n > remaining) return 0;
        size -= used;
        remaining -= n;
        if (tag & 128u) {
            uint8_t value = *p++;
            while (n--) send(value);
        } else {
            while (n--) send(*p++);
        }
    }
    return remaining == 0;
}
