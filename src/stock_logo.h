#pragma once

#include <stdint.h>

// Stock 2.0.2 and 2.1.0 both import logo2c23.bmp here before drawing it.
enum {
    STOCK_LOGO_BASE = 0x080C0000u,
    STOCK_LOGO_MAX_BYTES = 0x25848u,
    INTERNAL_FLASH_PAGE_BYTES = 2048u,
};


// Compare erase pages, not byte ranges: even a partial page is erased in full.
static inline uint8_t stock_logo_touched(uint32_t addr, uint32_t bytes) {
    if (!bytes) return 0;
    uint32_t last = (uint32_t)(((uint64_t)addr + bytes - 1u) / INTERNAL_FLASH_PAGE_BYTES);
    return last >= STOCK_LOGO_BASE / INTERNAL_FLASH_PAGE_BYTES &&
        addr / INTERNAL_FLASH_PAGE_BYTES <= (STOCK_LOGO_BASE + STOCK_LOGO_MAX_BYTES - 1u) / INTERNAL_FLASH_PAGE_BYTES;
}
