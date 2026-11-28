#include <assert.h>
#include <stdio.h>
#include "../src/hw.h"

static uint32_t registers[64], gpio[5];
#undef REG32
#define REG32(addr) registers[((addr) >> 2) % 64]
#define gpio_read(base,mask) (gpio[((base)-GPIOA_BASE)/0x400u] & (mask))
#define __asm__
#define volatile(...)
#include "../src/board.c"
#undef volatile
#undef __asm__

static void scan(uint32_t pressed, unsigned ms) {
    for (unsigned i = 0; i < sizeof(key_pins)/sizeof(*key_pins); ++i) {
        const key_pin_t *p = &key_pins[i];
        uint32_t *port = &gpio[(p->base-GPIOA_BASE)/0x400u];
        if (!!(pressed & p->key) == p->active_high) *port |= p->mask;
        else *port &= ~p->mask;
    }
    while (ms--) {
        TMR_CNT(TMR2_BASE) += 1000;
        if (!(TMR_CTRL1(TMR2_BASE) & (1u << 10)))
            TMR_CNT(TMR2_BASE) &= 0xffffu;
        TMR2_IRQHandler();
    }
}

int main(void) {
    wall_timer_start(120000000u);
    assert(TMR_PR(TMR2_BASE) == UINT32_MAX && TMR_PSC(TMR2_BASE) == 119u);
    scan(KEY_F4, 235);
    scan(0, 25);
    assert(!input_event_pending()); // held at startup
    scan(KEY_RIGHT, 90); scan(0, 25); // crosses the old 65.536 ms wrap
    assert(input_take_event() == KEY_RIGHT && !input_take_event());
    scan(KEY_CH1, 5); scan(0, 10); scan(KEY_CH1, 5); scan(0, 25);
    assert(!input_take_event()); // contact bounce
    scan(KEY_CH1, 35); scan(0, 25);
    scan(KEY_MOVE, 740); scan(0, 25);
    assert(input_take_event() == KEY_CH1);
    assert(input_take_event() == KEY_MOVE_LONG);
    assert(!input_take_event()); // no long + short on release
    scan(KEY_RIGHT, 1800); scan(0, 25); // foreground busy, no FIFO drain
    scan(KEY_SAVE, 30); scan(0, 25);
    assert(input_take_event() == KEY_RIGHT);
    unsigned n = 0; uint32_t e;
    while ((e=input_take_event()) == (KEY_REPEAT | KEY_RIGHT)) ++n;
    assert(n > 3 && e == KEY_SAVE && !input_take_event());
    puts("GPIO scan: startup, bounce, short, long, repeat and queued release passed");
}
