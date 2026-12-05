// HW4.0 continuity beep: PC9 EXTI9 edges + TMR6 timeout in src/board.c.
#include <assert.h>
#include <stdio.h>
#include "sparse_regs.h"
#define __asm__
#define volatile(...)
#include "../src/board.c"
#undef volatile
#undef __asm__

#define TMR5 TMR5_BASE
#define TMR6 TMR6_BASE
#define TMR2 TMR2_BASE
#define CCEN_CH2 (1u << 4)

static void edge(void) { pc9_set(0); EXTI_PR |= PC9_BIT; EXTI9_5_IRQHandler(); pc9_set(1); }
static void edges(unsigned n) { while (n--) edge(); }
// Simulate the one-cycle overflow: hardware clears CEN, then the IRQ runs.
static void tmr6_overflow(void) { TMR_CTRL1(TMR6) &= ~1u; TMR_STS(TMR6) = 1; TMR6_IRQHandler(); }
static int tone_ccen(void) { return !!(TMR_CCEN(TMR5) & CCEN_CH2); }

int main(void) {
    // Pending-bit register behaves as write-1-to-clear in hardware; the mock
    // is plain storage, so the handler "clearing" PR is checked by writes.
    RCC_CFGR = 0; // 8 MHz timer clock
    pc9_set(1);
    board_buzzer_init();

    // --- init register values
    assert(((GPIO_CRH(GPIOC_BASE) >> 4) & 0xFu) == 0x8u);
    assert(GPIO_ODR(GPIOC_BASE) & PC9_BIT);
    assert(((AFIO_EXTICR3 >> 4) & 0xFu) == 0x2u);
    assert(EXTI_FTSR & PC9_BIT);
    assert(!(EXTI_RTSR & PC9_BIT));
    assert(EXTI_IMR & PC9_BIT);
    assert(!(EXTI_IMR & (1u << 7)));
    assert(REG32(NVIC_ISER0) & (1u << 23));
    assert(REG32(NVIC_ISER1) & (1u << (54 - 32)));
    assert(RCC_APB1ENR & (1u << 4));
    uint32_t timer_hz = clock_apb1_hz(RCC_CFGR, RCC_CFGR2, RCC_MISC3) * (((RCC_CFGR >> 8) & 7u) >= 4u ? 2u : 1u);
    assert(TMR_PSC(TMR6) == timer_hz / 1000000u - 1u);
    assert(TMR_PR(TMR6) == 2999u);
    assert(TMR_CTRL1(TMR6) == ((1u << 3) | (1u << 2)));
    assert(TMR_IDEN(TMR6) == 1u);
    assert(!board_dmm_beep_tone_active() && !board_dmm_beep_line_confirmed());

    // --- disarmed edge: counted, silent
    uint32_t c2dt = TMR_C2DT(TMR5), ccen = TMR_CCEN(TMR5);
    edge();
    assert(board_dmm_beep_edge_count() == 1 && board_dmm_beep_edge_seen());
    assert(!(TMR_CTRL1(TMR6) & 1u) && !board_dmm_beep_tone_active());
    assert(TMR_C2DT(TMR5) == c2dt && TMR_CCEN(TMR5) == ccen);
    assert(board_dmm_beep_burst_count() == 0);
    assert(!board_dmm_beep_edge_seen()); // reading consumed it

    // --- armed edge with force_full
    board_buzzer_set_volume(30);
    board_dmm_beep_irq_force_full(1);
    board_dmm_beep_irq_arm(1);
    TMR_CNT(TMR2) = 12345;
    TMR_CNT(TMR6) = 77;
    edge();
    assert(TMR_CNT(TMR6) == 0 && (TMR_CTRL1(TMR6) & 1u));
    assert(TMR_C2DT(TMR5) == 500u && tone_ccen() && board_dmm_beep_tone_active());
    assert(board_dmm_beep_burst_count() == 1 && board_dmm_beep_burst_start_us() == 12345);
    TMR_CNT(TMR2) = 20000;
    TMR_CNT(TMR6) = 1500;
    edge(); // same burst: counter restarted, no new burst, start time kept
    assert(TMR_CNT(TMR6) == 0);
    assert(board_dmm_beep_burst_count() == 1 && board_dmm_beep_burst_start_us() == 12345);
    assert(board_wall_us() == 20000);

    // --- PC9 high at service time: ignored
    uint32_t n = board_dmm_beep_edge_count();
    pc9_set(1); EXTI_PR |= PC9_BIT; EXTI9_5_IRQHandler();
    assert(board_dmm_beep_edge_count() == n && board_dmm_beep_burst_count() == 1);

    // --- timeout while CEN still set: tone stays
    TMR_CTRL1(TMR6) |= 1u; TMR6_IRQHandler();
    assert(board_dmm_beep_tone_active() && TMR_C2DT(TMR5) == 500u);

    // --- real timeout
    tmr6_overflow();
    assert(!board_dmm_beep_tone_active() && TMR_C2DT(TMR5) == 0);
    assert(tone_ccen()); // IRQ does not touch CCEN
    board_buzzer_set_full(0);
    assert(!tone_ccen());
    // next edge after the timeout begins a new burst
    edge();
    assert(board_dmm_beep_burst_count() == 2 && board_dmm_beep_tone_active());
    tmr6_overflow(); board_buzzer_set_full(0);

    // --- disarm while the tone is on
    board_dmm_beep_irq_arm(0); // reset state first
    board_dmm_beep_irq_arm(1);
    edge();
    assert(board_dmm_beep_tone_active() && (TMR_CTRL1(TMR6) & 1u));
    board_dmm_beep_irq_arm(0);
    assert(!(TMR_CTRL1(TMR6) & 1u) && !board_dmm_beep_tone_active() && TMR_C2DT(TMR5) == 0);
    assert(!board_dmm_beep_edge_seen());
    board_buzzer_set_full(0);

    // --- volume 0 without force_full: no tone
    board_dmm_beep_irq_force_full(0);
    board_buzzer_set_volume(0);
    board_dmm_beep_irq_arm(1);
    edge();
    assert(!board_dmm_beep_tone_active() && !tone_ccen());
    board_dmm_beep_irq_arm(0);
    // with volume > 0 and no force_full the configured volume is used
    board_buzzer_set_volume(40);
    board_dmm_beep_irq_arm(1);
    edge();
    assert(board_dmm_beep_tone_active() && TMR_C2DT(TMR5) == 200u);
    tmr6_overflow(); board_buzzer_set_full(0); board_buzzer_set(0);
    board_dmm_beep_irq_arm(0);
    board_dmm_beep_irq_force_full(1);

    // --- confirmation: 7 + timeout + 7 is not enough
    board_dmm_beep_irq_arm(1);
    edges(7); assert(!board_dmm_beep_line_confirmed());
    // The timer expires while interrupts are delayed. EXTI9_5 is serviced before TMR6.
    TMR_CTRL1(TMR6) &= ~1u;
    TMR_STS(TMR6) = 1;
    edge();
    TMR6_IRQHandler();
    assert(!board_dmm_beep_line_confirmed() && g_dmm_beep_burst_edges == 1);
    assert(board_dmm_beep_tone_active() && TMR_C2DT(TMR5) == 500u);
    tmr6_overflow();
    edges(7); assert(!board_dmm_beep_line_confirmed());
    // disarm also resets the unconfirmed burst counter
    board_dmm_beep_irq_arm(0); board_dmm_beep_irq_arm(1);
    edges(7); assert(!board_dmm_beep_line_confirmed());
    board_dmm_beep_irq_arm(0); board_dmm_beep_irq_arm(1);
    edges(8); assert(board_dmm_beep_line_confirmed());
    tmr6_overflow(); board_dmm_beep_irq_arm(0);
    assert(board_dmm_beep_line_confirmed()); // sticky
    board_buzzer_set_full(0);

    puts("dmm_beep board: PC9 EXTI9 + TMR6 timeout init, edge, timeout, confirm and disarm passed");
    return 0;
}
