#if !HW_TARGET_HW40
#define LEGACY_RING_TRIGGER 1
#endif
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
static unsigned record_read, read_events, burst_accesses;
static uint32_t roll_data;
static struct { uint32_t pins, cs, tick; } read_log[16];
static uint32_t cycles, arm_at[5], arm_pins[5];
static unsigned shifted, shift_word, selected_source;

uint32_t board_cycle_counter_read(void) { return cycles++; }

#endif
#if HW_TARGET_HW40
static unsigned reading, rx_bytes, read_edges;
static unsigned interrupt_on_write, blocked_interrupts;
static uint32_t fake_data;
#endif

static volatile uint32_t *mock_register(uint32_t address) {
#if !HW_TARGET_HW40
    if (record_read && read_events == 7 && address == SPI3_BASE + 12u) {
        // SPI_DT is written once then read once per byte with CS held low.
        static const uint8_t bytes[] = {0xab, 0xab, 0xad, 0x80};
        assert(burst_accesses < sizeof(bytes)*2u);
        roll_data = bytes[burst_accesses++ / 2u];
        return &roll_data;
    }
#endif
#if HW_TARGET_HW40
    assert(address != TMR7_BASE + 0x24u);
    if (reading && address == GPIOC_BASE + 8u) {
        assert(read_edges == 2u * (rx_bytes + 1u));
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
void delay_ms(uint32_t ms) {
    assert(ms && (GPIO_ODR(GPIOC_BASE) & 5u) == 5u);
    selected_source = (GPIO_ODR(GPIOC_BASE) >> 1) & 1u;
}

static void observe_arm(uint32_t base) {
    if (record_read) {
        assert(read_events < sizeof(read_log) / sizeof(read_log[0]));
        read_log[read_events].pins = GPIO_ODR(GPIOC_BASE) & 7u;
        read_log[read_events].cs = !!(GPIO_ODR(GPIOA_BASE) & (1u << 15));
        read_log[read_events++].tick = cycles;
    }
    if (!record_arm) return;
    assert(base == GPIOC_BASE && arm_edges < 5);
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
    if (base == GPIOC_BASE && mask == 4u && (GPIO_ODR(base) & 1u)) {
        shift_word = (shift_word << 1) | ((GPIO_ODR(base) >> 1) & 1u);
        ++shifted;
    }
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
    assert(transmitted[0] == transmitted[1]); // strobe must precharge the tuning MSB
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

#if !HW_TARGET_HW40
static void test_capture_dma(void) {
    uint8_t frame[FPGA_SCOPE_BUFFER_BYTES];
    const uint32_t both = SPI_STS_TXE | SPI_STS_RXNE;
    const uint32_t cs = 1u << 15;
    SPI_STS(SPI3_BASE) = both;
    GPIO_ODR(GPIOA_BASE) = cs;
    GPIO_ODR(GPIOC_BASE) = 0u;
    fpga_ready_flag = 1;
    assert(!fpga_capture_prefetch(frame, sizeof(frame)));
    assert(capture.state == RX_IDLE); // Not READY.
    GPIO_IDR(GPIOC_BASE) = 8u;
    REG32(RX_CH) = 1;
    assert(!fpga_capture_read(frame, sizeof(frame)));
    assert(REG32(RX_CH) == 1 && !SPI_CTRL2(SPI3_BASE) && !transmitted_count);
    REG32(RX_CH) = 0;

    for (unsigned skip = 0; skip <= 1; ++skip) {
        uint16_t len = sizeof(frame) - skip;
        uint8_t *dst = frame + skip;
        REG32(DMA2_BASE) = 0; // The mock doesn't implement write-one-to-clear.
        RCC_AHBENR = skip ? 3u : 1u;
        assert(!fpga_capture_prefetch(dst, len));
        assert(capture.state == RX_ACTIVE && SPI_CTRL2(SPI3_BASE) == 3u);
        assert((GPIO_ODR(GPIOC_BASE) & 7u) == 2 && !(GPIO_ODR(GPIOA_BASE) & cs));
        assert(REG32(RX_CH) == 0x3181 && REG32(TX_CH) == 0x2111);
        assert(REG32(RX_CH+4) == len && REG32(TX_CH+4) == len);
        assert(REG32(RX_CH+12) == (uint32_t)(uintptr_t)dst);
        REG32(DMA2_BASE) = DMA_BOTH_COMPLETE;
        REG32(TX_CH+4) = 0;
        assert(!fpga_capture_prefetch(dst, len));
        assert(capture.state == RX_ACTIVE);
        REG32(RX_CH+4) = 0;
        SPI_STS(SPI3_BASE) |= SPI_STS_BSY;
        assert(!fpga_capture_prefetch(dst, len));
        assert(capture.state == RX_ACTIVE);
        SPI_STS(SPI3_BASE) = both;
        assert(fpga_capture_prefetch(dst, len));
        assert(capture.state == RX_COMPLETE && !SPI_CTRL2(SPI3_BASE));
        assert((GPIO_ODR(GPIOA_BASE) & cs) && !(GPIO_ODR(GPIOC_BASE) & 7u));
        assert(RCC_AHBENR == (skip ? 3u : 1u));
        assert(fpga_capture_read(dst, len) && capture.state == RX_IDLE);
        assert(transmitted_count == 2); // Strobe and one continuous burst.
        transmitted_count = 0;
    }

    for (unsigned fault = 0; fault < 4; ++fault) {
        REG32(DMA2_BASE) = 0;
        SPI_STS(SPI3_BASE) = both;
        TMR_CNT(TMR2_BASE) = UINT32_MAX - 100u;
        fpga_capture_prefetch(frame, sizeof(frame));
        assert(capture.state == RX_ACTIVE);
        if (fault == 0) REG32(DMA2_BASE) = 8u;
        if (fault == 1) SPI_STS(SPI3_BASE) |= 0x40u;
        if (fault == 2) TMR_CNT(TMR2_BASE) += DMA_TIMEOUT_US;
        if (fault == 3) fpga_capture_discard();
        else {
            assert(fpga_capture_prefetch(frame, sizeof(frame)));
            assert(!fpga_capture_read(frame, sizeof(frame)));
        }
        assert(capture.state == RX_IDLE && !SPI_CTRL2(SPI3_BASE));
        assert(!REG32(RX_CH) && !REG32(TX_CH) && REG32(DMA2_BASE+4) == 0xff);
        assert((GPIO_ODR(GPIOA_BASE) & cs) && !(GPIO_ODR(GPIOC_BASE) & 7u));
    }
    transmitted_count = 0;
    GPIO_IDR(GPIOC_BASE) = 0;
}
#endif

int main(void) {
    test_roll_clock();
#if HW_TARGET_HW40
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
        for (unsigned layout = 0; layout < 3; ++layout) {
            unsigned peak = layout == 1, mono = layout == 2;
            unsigned flags = (mono ? 0u : 2048u) | (peak ? 0u : 1024u);
            for (unsigned source = 0; source < 2; ++source) {
                shifted = shift_word = 0;
                fpga_ring_select(source, 173, 1, 0, peak, mono);
                fpga_capture_latch();
                unsigned word = flags | 512u | (173u << 1);
                assert(shifted == 12 && shift_word == word && selected_source == source);
                shifted = shift_word = 0;
                fpga_ring_select(source, 0, 0, 1, peak, mono);
                fpga_capture_latch();
                assert(shifted == 12 && shift_word == (flags | 1u) && selected_source == (mono && source));
            }
        }
        shifted = shift_word = 0;
        fpga_legacy_roll_arm();
        assert(shifted == 12 && shift_word == 4095);
        shifted = 0;
        arm_edges = 0;
        record_arm = 1;
        fpga_legacy_roll_arm();
        record_arm = 0;
        assert(shifted == 1 && arm_edges == 5 && arm_pins[0] == 2 && arm_pins[1] == 3 &&
               arm_pins[2] == 7 && arm_pins[3] == 3 && arm_pins[4] == 2);
        for (unsigned i = 2; i < 5; ++i) assert(arm_at[i] - arm_at[i-1] >= mhz);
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
    assert(burst_accesses == 8 && unmodified[0] == 0xad && unmodified[1] == 0x80);
    const uint8_t pins[] = {0,2,6,6,6,2,2,2,2,3,7,3,2};
    const uint8_t cs[] =   {1,1,1,0,1,1,0,1,1,1,1,1,1};
    assert(read_events == sizeof(pins));
    for (unsigned i = 0; i < read_events; ++i)
        assert(read_log[i].pins == pins[i] && read_log[i].cs == cs[i]);
    const unsigned guarded[] = {2,3,5,6};
    for (unsigned i = 0; i < sizeof(guarded) / sizeof(guarded[0]); ++i) {
        unsigned j = guarded[i];
        assert(read_log[j].tick - read_log[j-1].tick >= roll_strobe_cycles);
    }
    assert(read_log[8].tick - read_log[7].tick >= 25u * roll_strobe_cycles);
    transmitted_count = 0;
    fpga_clock_select_legacy(8u | (3u << 16) | (11u << 18) | (3u << 29)); // 240 MHz
    assert(FPGA_ADC_TICK_NS == 20u && fpga_phase_increment(1000) == 42950u);
    fpga_clock_select_legacy(8u | (3u << 16) | (15u << 18) | (2u << 29)); // 192 MHz
    assert(FPGA_ADC_TICK_NS == 25u && fpga_phase_increment(1000) == 53687u);
    test_capture_dma();
#endif
    uint32_t ref = HW_TARGET_HW40 ? 100000000u : 80000000u;
    for (uint32_t hz = 0; hz <= 2000000u; hz += 25u) {
        uint32_t expected = (uint32_t)((((uint64_t)hz << 32) + ref / 2u) / ref);
        uint32_t actual = fpga_phase_increment(hz);
        assert(!(actual & FPGA_DDS_HOLD_PHASE));
        assert(actual + 1u >= expected && actual <= expected + 1u);
    }
    SPI_STS(SPI3_BASE) = 2;
    uint32_t square = fpga_phase_increment(500000);
    assert(square >> 24);
    fpga_write_generator_timing(square | FPGA_DDS_HOLD_PHASE);
    assert_frame(square | FPGA_DDS_HOLD_PHASE, FPGA_SAMPLE_COUNT);
#if HW_TARGET_HW40
    // A ROLL rearm between the upload and release must preserve the hold.
    fpga_capture_latch();
    assert_frame(square | FPGA_DDS_HOLD_PHASE, FPGA_SAMPLE_COUNT);
#endif
    fpga_write_generator_timing(square);
    assert_frame(square, FPGA_SAMPLE_COUNT);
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
