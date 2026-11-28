#ifndef F2_IRQ_GUARD_H
#define F2_IRQ_GUARD_H
#include <stdint.h>

static inline uint32_t irq_save(void) {
#if defined(__thumb__)
    uint32_t mask;
    __asm__ volatile("mrs %0, primask\n\tcpsid i" : "=r"(mask) :: "memory");
    return mask;
#else
    return 0;
#endif
}

static inline void irq_restore(uint32_t mask) {
#if defined(__thumb__)
    __asm__ volatile("msr primask, %0" :: "r"(mask) : "memory");
#else
    (void)mask;
#endif
}
#endif
