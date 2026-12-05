// Sparse register mock for host tests that include src/board.c.
// Unlike the mod-64 alias used by tests/keys.c, every 32-bit address gets its
// own slot, so EXTI, AFIO, GPIOC, TMR2/5/6, NVIC and RCC never collide.
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "../src/hw.h"

typedef struct { uintptr_t addr; uint32_t value; } mock_reg_t;
static mock_reg_t mock_regs[512];
static unsigned mock_reg_count;

static uint32_t *mock_reg(uintptr_t addr) {
    for (unsigned i = 0; i < mock_reg_count; ++i)
        if (mock_regs[i].addr == addr) return &mock_regs[i].value;
    if (mock_reg_count == sizeof(mock_regs) / sizeof(*mock_regs)) abort();
    mock_regs[mock_reg_count].addr = addr;
    mock_regs[mock_reg_count].value = 0;
    return &mock_regs[mock_reg_count++].value;
}

#undef REG32
#define REG32(addr) (*mock_reg((uintptr_t)(addr)))
// hw.h's inline gpio helpers were compiled against the real REG32; redirect them.
#define gpio_set(base, mask)   (GPIO_ODR(base) |= (mask))
#define gpio_clear(base, mask) (GPIO_ODR(base) &= ~(uint32_t)(mask))
#define gpio_read(base, mask)  (GPIO_IDR(base) & (mask))

#define TMR6_BASE_ADDR TMR6_BASE
#define PC9_BIT (1u << 9)
static void pc9_set(int high) {
    if (high) GPIO_IDR(GPIOC_BASE) |= PC9_BIT; else GPIO_IDR(GPIOC_BASE) &= ~PC9_BIT;
}
