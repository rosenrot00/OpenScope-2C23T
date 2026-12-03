#include "../src/hw.h"
#include "../src/scope_timer.h"
#include "../src/fpga.h"

#include <assert.h>
#include <stdio.h>

static struct { uint32_t address; uint32_t value; } registers[32];
static unsigned register_count;
static uint8_t transmitted[32];
static unsigned transmitted_count;
#if !HW_TARGET_HW40
static unsigned record_arm, arm_edges, refuse_starts, ready_checks;
static unsigned record_read, read_events;
static struct { uint32_t pins, cs, tick; } read_log[16];
static uint32_t cycles, arm_at[4], arm_pins[4];

uint32_t board_cycle_counter_read(void) { return cycles++; }

#endif
#if HW_TARGET_HW40
static unsigned reading, rx_bytes, read_edges, counter_accesses;
static unsigned interrupt_on_write, blocked_interrupts;
static uint32_t fake_count, fake_data;
#endif

static volatile uint32_t *mock_register(uint32_t address) {
#if HW_TARGET_HW40
    if (address == TMR7_BASE + 0x24u) {
        assert(reading);
        ++counter_accesses;
        ++fake_count; // A tick elapsed by the first read after clearing CNT.
        return &fake_count;
    }
    if (reading && address == GPIOC_BASE + 8u) {
        assert(read_edges == 2u * (rx_bytes + 1u));
#if HW4_PB3_STOCK_READ
        assert(counter_accesses == 4u * (rx_bytes + 1u));
#else
        assert(!counter_accesses);
#endif
        fake_data = (rx_bytes ^ (rx_bytes >> 8)) | 0xfe00u;
        ++rx_bytes;
        return &fake_data;
    }
#endif
    for (unsigned i = 0; i < register_count; ++i) {
        if (registers[i].address == address) return &registers[i].value;
    }
    assert(register_count < 32);
    registers[register_count].address = address;
    return &registers[register_count++].value;
}

#undef REG32
#define REG32(address) (*mock_register(address))

#if !HW_TARGET_HW40
static void observe_arm(uint32_t base) {
    if (record_read) {
        assert(read_events < sizeof(read_log) / sizeof(read_log[0]));
        read_log[read_events].pins = GPIO_ODR(GPIOC_BASE) & 7u;
        read_log[read_events].cs = !!(GPIO_ODR(GPIOA_BASE) & (1u << 15));
        read_log[read_events++].tick = cycles;
    }
    if (!record_arm) return;
    assert(base == GPIOC_BASE && arm_edges < 4);
    arm_pins[arm_edges] = GPIO_ODR(GPIOC_BASE);
    arm_at[arm_edges++] = cycles;
}
#endif

static void mock_gpio_set(uint32_t base, uint32_t mask) {
    GPIO_ODR(base) |= mask;
#if HW_TARGET_HW40
    if (base == GPIOB_BASE && mask == (1u << 3)) {
        if (reading) {
            assert(read_edges++ == 2u * rx_bytes + 1u);
#if HW4_PB3_STOCK_READ
            assert(counter_accesses == 4u * rx_bytes + 2u);
#endif
            return;
        }
        if (interrupt_on_write) {
            interrupt_on_write = 0;
            uint8_t sample[2] = {0x42, 0x99};
            uint32_t select = GPIO_ODR(GPIOA_BASE);
            assert(!fpga_capture_read_slow_point(sample));
            assert(sample[0] == 0x42 && sample[1] == 0x99);
            assert(GPIO_ODR(GPIOA_BASE) == select);
            ++blocked_interrupts;
        }
        assert(transmitted_count < sizeof(transmitted));
        transmitted[transmitted_count++] = (uint8_t)GPIO_ODR(GPIOC_BASE);
    }
#else
    observe_arm(base);
    if (base == GPIOA_BASE && mask == (1u << 15)) {
        assert(transmitted_count < sizeof(transmitted));
        transmitted[transmitted_count++] = (uint8_t)SPI_DT(SPI3_BASE);
    }
#endif
}
static void mock_gpio_clear(uint32_t base, uint32_t mask) {
#if HW_TARGET_HW40
    if (reading && base == GPIOB_BASE && mask == (1u << 3))
        assert(read_edges++ == 2u * rx_bytes);
#endif
    GPIO_ODR(base) &= ~mask;
#if !HW_TARGET_HW40
    observe_arm(base);
#endif
}
static uint32_t mock_gpio_read(uint32_t base, uint32_t mask) {
#if !HW_TARGET_HW40
    if (base == GPIOC_BASE && mask == 8u) {
        assert((GPIO_ODR(base) & 5u) == 0);
        ++ready_checks;
        if (refuse_starts) {
            --refuse_starts;
            return mask;
        }
    }
#endif
    return GPIO_IDR(base) & mask;
}
#define gpio_set mock_gpio_set
#define gpio_clear mock_gpio_clear
#define gpio_read mock_gpio_read
#include "../src/fpga.c"

void gpio_config_mask(uint32_t base, uint16_t mask, uint8_t cfg) {
    (void)base; (void)mask; (void)cfg;
}

static uint32_t read_be32(const uint8_t *bytes) {
    return (uint32_t)bytes[0] << 24 | (uint32_t)bytes[1] << 16 |
           (uint32_t)bytes[2] << 8 | bytes[3];
}

static void assert_frame(uint32_t word, uint32_t span) {
    unsigned offset = HW_TARGET_HW40 ? 0u : 1u;
    assert(transmitted_count == (HW_TARGET_HW40 ? 16u : 9u));
    assert(read_be32(&transmitted[offset]) == word);
    assert(read_be32(&transmitted[offset + 4]) == span);
    assert(fpga_last_tuning_word == word && fpga_last_span == span);
#if HW_TARGET_HW40
    for (unsigned i = 0; i < 8; ++i) assert(transmitted[8 + i] == i);
#else
    assert(transmitted[0] == 0);
#endif
    transmitted_count = 0;
}

static void test_roll_clock(void) {
    uint32_t ext = (1u << 16) | 8u;
    uint32_t cfg192 = ext | (7u << 18) | (1u << 29);
    uint32_t cfg240 = ext | (13u << 18) | (1u << 29);
    assert(scope_tmr1_hz(ext | (7u << 18), 0, 0) == 72000000u);
    assert(scope_tmr1_hz(cfg240, 0, 0) == 240000000u);
    assert(scope_tmr1_hz(0xc43fa40au, 0, 0) == 192000000u); // Measured on the legacy board.
    assert(scope_tmr1_hz(cfg192 | (7u << 8), 0, 0) == 192000000u); // APB1 is unrelated.
    for (uint32_t apb = 0; apb < 8; ++apb) {
        uint32_t cfg = cfg192 | (8u << 4) | (apb << 11); // AHB /2
        assert(scope_tmr1_hz(cfg, 0, 0) == (96000000u >> (apb > 4u ? apb - 4u : 0u)));
    }
    assert(scope_tmr1_hz(cfg192 | (1u << 17), 0, 1u << 12) == 64000000u); // HEXT /3
    assert(scope_tmr1_hz(cfg192 & ~(1u << 16), 0, 0) == 96000000u); // HICK /2
    assert(scope_tmr1_hz(0, 1u << 25, 1u << 9) == 48000000u);
    assert(scope_tmr1_hz(0, 1u << 25, 0) == 8000000u);
    assert(scope_tmr1_hz(4u, 1u << 25, 1u << 9) == 8000000u); // Direct HEXT
    const uint32_t clocks[] = {8000000, 72000000, 96000000, 192000000, 240000000};
    const uint16_t intervals_ms[] = {20, 400}; // 12 divisions / 300 roll points.
    for (unsigned i = 0; i < sizeof(clocks)/sizeof(clocks[0]); ++i) {
        for (unsigned j = 0; j < sizeof(intervals_ms)/sizeof(intervals_ms[0]); ++j) {
            uint16_t ms = intervals_ms[j];
            scope_timer_period_t p = scope_roll_period(clocks[i], ms);
            assert((p.psc + 1u) * (p.reload + 1u) == clocks[i] / 1000u * ms);
        }
    }
}

int main(void) {
    test_roll_clock();
#if HW_TARGET_HW40
#if HW4_PB3_STOCK_READ
    fpga_hw4_read_timer_init();
    assert((RCC_APB1ENR & (1u << 5)) && TMR_PR(TMR7_BASE) == 65535u &&
           TMR_PSC(TMR7_BASE) == 239u && TMR_CTRL1(TMR7_BASE) == 1u && !TMR_IDEN(TMR7_BASE));
#endif
    uint8_t frame[FPGA_SCOPE_BUFFER_BYTES];
    reading = 1;
    assert(fpga_capture_read(frame, sizeof(frame)));
    reading = 0;
    assert(rx_bytes == sizeof(frame));
    for (unsigned i = 0; i < sizeof(frame); ++i)
        assert(frame[i] == (uint8_t)(i ^ (i >> 8)));
#endif
#if !HW_TARGET_HW40
    for (unsigned mhz = 192u; mhz <= 240u; mhz += 48u) {
        // The read selector PC1 stays high while PC0 qualifies the PC2 pulse.
        GPIO_ODR(GPIOC_BASE) = 2u;
        cycles = UINT32_MAX - 50u;
        roll_strobe_cycles = mhz;
        arm_edges = 0;
        record_arm = 1;
        fpga_legacy_roll_arm();
        record_arm = 0;
        assert(arm_edges == 4 && arm_pins[0] == 3 && arm_pins[1] == 7 &&
               arm_pins[2] == 3 && arm_pins[3] == 2);
        for (unsigned i = 1; i < 4; ++i) assert(arm_at[i] - arm_at[i-1] >= mhz);
    }
    refuse_starts = 2;
    ready_checks = 0;
    fpga_legacy_roll_arm();
    assert(roll_capture_armed && ready_checks == 3);
    refuse_starts = 100;
    ready_checks = 0;
    fpga_legacy_roll_arm();
    assert(!roll_capture_armed && ready_checks == 8);
    uint8_t unmodified[2] = {23, 42};
    refuse_starts = 0;
    assert(!fpga_capture_read_slow_point(unmodified));
    assert(roll_capture_armed && unmodified[0] == 23 && unmodified[1] == 42);
    GPIO_ODR(GPIOA_BASE) = 1u << 15;
    GPIO_ODR(GPIOC_BASE) = 0;
    SPI_STS(SPI3_BASE) = SPI_STS_TXE | SPI_STS_RXNE;
    refuse_starts = 1; // The previously armed acquisition has finished.
    record_read = 1;
    assert(fpga_capture_read_slow_point(unmodified));
    record_read = 0;
    const uint8_t pins[] = {0,2,6,6,6,2,2,2,2,2,3,7,3,2};
    const uint8_t cs[] =   {1,1,1,0,1,1,0,1,0,1,1,1,1,1};
    assert(read_events == sizeof(pins));
    for (unsigned i = 0; i < read_events; ++i)
        assert(read_log[i].pins == pins[i] && read_log[i].cs == cs[i]);
    const unsigned guarded[] = {2,3,5,6};
    for (unsigned i = 0; i < sizeof(guarded) / sizeof(guarded[0]); ++i) {
        unsigned j = guarded[i];
        assert(read_log[j].tick - read_log[j-1].tick >= roll_strobe_cycles);
    }
    assert(read_log[10].tick - read_log[9].tick >= 25u * roll_strobe_cycles);
    transmitted_count = 0;
    fpga_clock_select_legacy(8u | (3u << 16) | (11u << 18) | (3u << 29)); // 240 MHz
    assert(FPGA_ADC_TICK_NS == 20u && fpga_phase_increment(1000) == 42950u);
    fpga_clock_select_legacy(8u | (3u << 16) | (15u << 18) | (2u << 29)); // 192 MHz
    assert(FPGA_ADC_TICK_NS == 25u && fpga_phase_increment(1000) == 53687u);
#endif
    uint32_t ref = HW_TARGET_HW40 ? 100000000u : 80000000u;
    for (uint32_t hz = 0; hz <= 2000000u; hz += 25u) {
        uint32_t expected = (uint32_t)((((uint64_t)hz << 32) + ref / 2u) / ref);
        uint32_t actual = fpga_phase_increment(hz);
        assert(actual + 1u >= expected && actual <= expected + 1u);
    }
    SPI_STS(SPI3_BASE) = 2;
    fpga_write_generator_timing(42950);
    assert_frame(42950, FPGA_SAMPLE_COUNT);
#if HW_TARGET_HW40
    interrupt_on_write = 1;
    fpga_write_generator_timing(85900);
    assert_frame(85900, FPGA_SAMPLE_COUNT);
    assert(blocked_interrupts == 1);
    const uint8_t wave[] = {12, 34, 56};
    interrupt_on_write = 1;
    fpga_write_signal_buffer(wave, sizeof(wave));
    assert(blocked_interrupts == 2 && transmitted_count == sizeof(wave));
    for (unsigned i = 0; i < sizeof(wave); ++i) assert(transmitted[i] == wave[i]);
    assert(!fpga_hw4_bus_writing);
    transmitted_count = 0;
    fpga_write_generator_timing(42950);
    assert_frame(42950, FPGA_SAMPLE_COUNT);
#endif
    static const uint32_t spans[] = {0, 52, 52428, 0x80000, 0x100000};
    for (unsigned i = 0; i < sizeof(spans) / sizeof(spans[0]); ++i) {
        fpga_write_scope_timing(spans[i]);
        assert_frame(42950, spans[i]);
        fpga_write_generator_timing(85900);
        assert_frame(85900, spans[i]);
        fpga_write_generator_timing(0);
        assert_frame(0, spans[i]);
        fpga_write_generator_timing(42950);
        assert_frame(42950, spans[i]);
    }
    printf("FPGA timing: independent DDS/capture fields and hardware packet framing passed (HW4=%d)\n", HW_TARGET_HW40);
    return 0;
}
