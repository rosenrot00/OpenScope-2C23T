#pragma once

#include "hw.h"

enum {
    // The 1 MiB flash is two independently controlled banks. Everything at or
    // above this address is driven by a second register set at +0x40, so the
    // updater and settings must both select the bank by address.
    FLASH_BANK2_BASE = 0x08080000u,

    FLASH_STS_BSY = 1u << 0,
    FLASH_STS_PGERR = 1u << 2,
    FLASH_STS_WRPRTERR = 1u << 4,
    FLASH_STS_EOP = 1u << 5,
    FLASH_CTRL_PG = 1u << 0,
    FLASH_CTRL_PER = 1u << 1,
    FLASH_CTRL_STRT = 1u << 6,
    FLASH_CTRL_LOCK = 1u << 7,
};

// Every register goes through REG32 so the host test can model the flash.
#define FLASH_REG(addr, bank1_offset) \
    REG32(FLASH_R_BASE + (bank1_offset) + \
          (((uint32_t)(addr) >= FLASH_BANK2_BASE) ? 0x40u : 0x00u))
#define FLASH_KEYR_OF(addr) FLASH_REG(addr, 0x04u)
#define FLASH_STS_OF(addr)  FLASH_REG(addr, 0x0Cu)
#define FLASH_CTRL_OF(addr) FLASH_REG(addr, 0x10u)
#define FLASH_ADDR_OF(addr) FLASH_REG(addr, 0x14u)

#ifndef FW_FLASH_WAIT_POLLS
#define FW_FLASH_WAIT_POLLS 0x00FFFFFFu
#endif
static inline uint8_t flash_wait(uint32_t addr) {
    for (uint32_t polls = FW_FLASH_WAIT_POLLS; polls; --polls)
        if (!(FLASH_STS_OF(addr) & FLASH_STS_BSY)) return 1;
    return 0;
}

static inline void flash_unlock(uint32_t addr) {
    if (FLASH_CTRL_OF(addr) & FLASH_CTRL_LOCK) {
        FLASH_KEYR_OF(addr) = 0x45670123u;
        FLASH_KEYR_OF(addr) = 0xCDEF89ABu;
    }
}

static inline void flash_lock(uint32_t addr) {
    FLASH_CTRL_OF(addr) |= FLASH_CTRL_LOCK;
}

static inline void flash_clear_status(uint32_t addr) {
    FLASH_STS_OF(addr) = FLASH_STS_EOP | FLASH_STS_PGERR | FLASH_STS_WRPRTERR;
}

static inline uint8_t flash_erase_page(uint32_t addr) {
    uint8_t ok;

    if (!flash_wait(addr)) return 0;
    flash_clear_status(addr);
    FLASH_CTRL_OF(addr) |= FLASH_CTRL_PER;
    FLASH_ADDR_OF(addr) = addr;
    FLASH_CTRL_OF(addr) |= FLASH_CTRL_STRT;
    if (!flash_wait(addr)) return 0;
    FLASH_CTRL_OF(addr) &= ~FLASH_CTRL_PER;
    ok = (FLASH_STS_OF(addr) & (FLASH_STS_PGERR | FLASH_STS_WRPRTERR)) ? 0u : 1u;
    flash_clear_status(addr);
    return ok;
}

static inline uint8_t flash_program_halfword(uint32_t addr, uint16_t value) {
    uint8_t ok;

    if (!flash_wait(addr)) return 0;
    flash_clear_status(addr);
    FLASH_CTRL_OF(addr) |= FLASH_CTRL_PG;
    REG16(addr) = value;
    if (!flash_wait(addr)) return 0;
    FLASH_CTRL_OF(addr) &= ~FLASH_CTRL_PG;
    ok = (FLASH_STS_OF(addr) & (FLASH_STS_PGERR | FLASH_STS_WRPRTERR)) ? 0u : 1u;
    flash_clear_status(addr);
    return ok;
}
