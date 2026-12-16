#include "fpga.h"

#include "app_config.h"
#include "board.h"
#include "clock_tree.h"
#include "fpga_bitstream.h"
#include "fpga_clock.h"
#include "hw.h"

#include <stdint.h>

enum {
    FPGA_CONFIG_RESET = 1u << (HW_TARGET_HW40 ? 8 : 9),
    FPGA_LATCH_SETTLE_MS = 1,
    SPI_CAPTURE_TIMEOUT = 60000u,

    SPI_STS_RXNE = 1u << 0,
    SPI_STS_TXE = 1u << 1,
    SPI_STS_BSY = 1u << 7,
};

#ifndef FPGA_SPI_BR
#define FPGA_SPI_BR 2u
#endif

static uint8_t fpga_ready_flag;
static uint8_t fpga_loaded;
static uint32_t fpga_last_tuning_word;
static uint32_t fpga_last_span = FPGA_SAMPLE_COUNT;

static void fpga_start_clock_output(void) {
#if HW_TARGET_HW40
    // Stock 2.1.0 leaves the bootloader-provided CLKOUT/MCO selection intact
    // and only programs this AT32-specific CFGR2 field during board init.
    RCC_CFGR2 = (RCC_CFGR2 & ~(7u << 16)) | (2u << 16);
#else
    fpga_clock_select_legacy(RCC_CFGR);
    RCC_CFGR = (RCC_CFGR & ~(7u << 24)) | (4u << 24);
    RCC_CFGR2 = (RCC_CFGR2 & ~((1u << 16) | (15u << 28))) | (11u << 28);
#endif
}

void fpga_write_generator_timing(uint32_t tuning_word) {
    fpga_write_timing(tuning_word, fpga_last_span);
}

#if HW_TARGET_HW40

enum {
    FPGA_HW4_BUS_MASK = 0x00FFu,
    FPGA_HW4_CLK_PIN = 1u << 3,   // PB3
    FPGA_HW4_MISO_PIN = 1u << 4,  // PB4, also capture-ready in runtime mode
    FPGA_HW4_MOSI_PIN = 1u << 5,  // PB5
    FPGA_HW4_SELECT_PIN = 1u << 15, // PA15
    FPGA_HW4_AUX_PIN = 1u << 10,  // PC10, initialized by stock 2.1.0 board setup
    FPGA_HW4_READY_POLL_CYCLES = 4000u,
};

static volatile uint8_t fpga_hw4_capture_ready_seen;
static volatile uint8_t fpga_hw4_bus_writing;

static void fpga_hw4_short_delay(void) {
    for (volatile uint32_t i = 0; i < 80u; ++i) {
        __asm__ volatile("nop");
    }
}

static void fpga_hw4_bus_input(void) {
    gpio_config_mask(GPIOC_BASE, FPGA_HW4_BUS_MASK, 0x4u);
}

static void fpga_hw4_bus_output(void) {
    gpio_config_mask(GPIOC_BASE, FPGA_HW4_BUS_MASK, 0x1u);
}

static void fpga_hw4_bus_write(uint8_t value) {
    GPIO_ODR(GPIOC_BASE) = (GPIO_ODR(GPIOC_BASE) & ~FPGA_HW4_BUS_MASK) | value;
}

static uint8_t fpga_hw4_bitbang_transfer_byte(uint8_t value) {
    uint8_t result = 0;

    for (uint8_t i = 0; i < 8u; ++i) {
        gpio_clear(GPIOB_BASE, FPGA_HW4_CLK_PIN);
        if (value & 0x80u) {
            gpio_set(GPIOB_BASE, FPGA_HW4_MOSI_PIN);
        } else {
            gpio_clear(GPIOB_BASE, FPGA_HW4_MOSI_PIN);
        }
        gpio_set(GPIOB_BASE, FPGA_HW4_CLK_PIN);
        result = (uint8_t)(result << 1);
        value = (uint8_t)(value << 1);
        if (gpio_read(GPIOB_BASE, FPGA_HW4_MISO_PIN)) {
            result |= 1u;
        }
    }
    return result;
}

static uint32_t fpga_hw4_read_register32(uint32_t addr) {
    uint8_t bytes[4];

    (void)fpga_hw4_bitbang_transfer_byte(0);
    gpio_clear(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    (void)fpga_hw4_bitbang_transfer_byte((uint8_t)(addr >> 24));
    (void)fpga_hw4_bitbang_transfer_byte((uint8_t)(addr >> 16));
    (void)fpga_hw4_bitbang_transfer_byte((uint8_t)(addr >> 8));
    (void)fpga_hw4_bitbang_transfer_byte((uint8_t)addr);
    for (uint8_t i = 0; i < 4u; ++i) {
        bytes[i] = fpga_hw4_bitbang_transfer_byte(0);
    }
    gpio_set(GPIOA_BASE, FPGA_HW4_SELECT_PIN);

    return ((uint32_t)bytes[0] << 24) |
           ((uint32_t)bytes[1] << 16) |
           ((uint32_t)bytes[2] << 8) |
           (uint32_t)bytes[3];
}

static void fpga_hw4_write_command_word(uint16_t command) {
    (void)fpga_hw4_bitbang_transfer_byte(0);
    gpio_clear(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    (void)fpga_hw4_bitbang_transfer_byte((uint8_t)(command >> 8));
    (void)fpga_hw4_bitbang_transfer_byte((uint8_t)command);
    gpio_set(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
}

static void fpga_hw4_parallel_write_byte(uint8_t value) {
    fpga_hw4_bus_write(value);
    gpio_clear(GPIOB_BASE, FPGA_HW4_CLK_PIN);
    fpga_hw4_short_delay();
    gpio_set(GPIOB_BASE, FPGA_HW4_CLK_PIN);
    fpga_hw4_short_delay();
}

static uint8_t fpga_hw4_parallel_read_byte(void) {
    gpio_clear(GPIOB_BASE, FPGA_HW4_CLK_PIN);
    fpga_hw4_short_delay();
    gpio_set(GPIOB_BASE, FPGA_HW4_CLK_PIN);
    fpga_hw4_short_delay();
    return (uint8_t)(GPIO_IDR(GPIOC_BASE) & FPGA_HW4_BUS_MASK);
}

static void fpga_hw4_post_config_flush(void) {
    gpio_clear(GPIOB_BASE, FPGA_HW4_MOSI_PIN);
    gpio_set(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    fpga_hw4_bus_input();
    for (uint8_t i = 0; i < 16u; ++i) {
        (void)fpga_hw4_parallel_read_byte();
    }
    gpio_clear(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    gpio_clear(GPIOB_BASE, FPGA_HW4_MOSI_PIN);
}

static void fpga_hw4_scope_read_state(void) {
    fpga_hw4_bus_input();
    gpio_clear(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    gpio_clear(GPIOB_BASE, FPGA_HW4_MOSI_PIN);
}

static void fpga_hw4_write_neutral_signal_buffer(void) {
    gpio_set(GPIOB_BASE, FPGA_HW4_MOSI_PIN);
    gpio_clear(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    fpga_hw4_bus_output();
    for (uint16_t i = 0; i < FPGA_SAMPLE_COUNT; ++i) {
        fpga_hw4_parallel_write_byte(0);
    }
    fpga_hw4_bus_input();
    gpio_clear(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    gpio_clear(GPIOB_BASE, FPGA_HW4_MOSI_PIN);
}

static void fpga_hw4_write_timing_frame(uint32_t tuning_word, uint32_t span) {
    fpga_hw4_bus_writing = 1;
    gpio_set(GPIOB_BASE, FPGA_HW4_MOSI_PIN);
    gpio_set(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    fpga_hw4_bus_output();

    fpga_hw4_parallel_write_byte((uint8_t)(tuning_word >> 24));
    fpga_hw4_parallel_write_byte((uint8_t)(tuning_word >> 16));
    fpga_hw4_parallel_write_byte((uint8_t)(tuning_word >> 8));
    fpga_hw4_parallel_write_byte((uint8_t)tuning_word);
    fpga_hw4_parallel_write_byte((uint8_t)(span >> 24));
    fpga_hw4_parallel_write_byte((uint8_t)(span >> 16));
    fpga_hw4_parallel_write_byte((uint8_t)(span >> 8));
    fpga_hw4_parallel_write_byte((uint8_t)span);

    for (uint8_t i = 0; i < 8u; ++i) {
        fpga_hw4_parallel_write_byte(i);
    }

    fpga_hw4_bus_input();
    gpio_clear(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    gpio_clear(GPIOB_BASE, FPGA_HW4_MOSI_PIN);
    fpga_hw4_bus_writing = 0;
}

static void fpga_hw4_config_byte(uint8_t value) {
    (void)fpga_hw4_bitbang_transfer_byte(value);
}

static void fpga_hw4_begin(void) {
    RCC_APB2ENR |= (1u << 0) | (1u << 2) | (1u << 3) | (1u << 4);
    AFIO_MAPR = (AFIO_MAPR & ~(7u << 24)) | (2u << 24); // release PB3/PB4/PB5 from JTAG

    gpio_config_mask(GPIOB_BASE, FPGA_HW4_CLK_PIN | FPGA_HW4_MOSI_PIN, 0x1u);
    gpio_config_mask(GPIOB_BASE, FPGA_HW4_MISO_PIN, 0x4u);
    gpio_config_mask(GPIOA_BASE, FPGA_HW4_SELECT_PIN, 0x1u);
    gpio_config_mask(GPIOA_BASE, 1u << 8, 0x9u);
    gpio_config_mask(GPIOC_BASE, FPGA_CONFIG_RESET | FPGA_HW4_AUX_PIN, 0x1u);
    fpga_hw4_bus_input();

    gpio_set(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    gpio_clear(GPIOB_BASE, FPGA_HW4_CLK_PIN | FPGA_HW4_MOSI_PIN);
    gpio_clear(GPIOC_BASE, FPGA_HW4_AUX_PIN);
    fpga_start_clock_output();
}

void fpga_init_once(void) {
    uint32_t status;

    if (fpga_loaded) {
        return;
    }

    fpga_hw4_begin();
    gpio_set(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    gpio_clear(GPIOC_BASE, FPGA_CONFIG_RESET);
    delay_ms(10);
    gpio_set(GPIOC_BASE, FPGA_CONFIG_RESET);
    delay_ms(1);

    (void)fpga_hw4_read_register32(0x11000000u);
    (void)fpga_hw4_read_register32(0x13000000u);
    (void)fpga_hw4_read_register32(0x41000000u);
    fpga_hw4_write_command_word(0x1200u);
    fpga_hw4_write_command_word(0x1500u);
    (void)fpga_hw4_bitbang_transfer_byte(0);
    gpio_clear(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    (void)fpga_hw4_bitbang_transfer_byte(0x3Bu);
    if (!fpga_stream_image(fpga_packed, fpga_packed_size, fpga_image_size, fpga_hw4_config_byte)) {
        gpio_set(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
        gpio_clear(GPIOC_BASE, FPGA_CONFIG_RESET);
        return;
    }
    gpio_set(GPIOA_BASE, FPGA_HW4_SELECT_PIN);

    status = fpga_hw4_read_register32(0x41000000u);
    fpga_hw4_write_command_word(0x3A00u);
    delay_ms(100);
    fpga_hw4_write_timing_frame(0, FPGA_SAMPLE_COUNT);
    fpga_hw4_write_neutral_signal_buffer();
    fpga_hw4_post_config_flush();
    fpga_hw4_capture_ready_seen = 0;
    fpga_ready_flag = status != 0xFFFFFFFFu ? 1u : 0u;
    fpga_loaded = 1u;
}

uint8_t fpga_ready(void) {
    return fpga_ready_flag;
}

void fpga_write_timing(uint32_t tuning_word, uint32_t span) {
    fpga_last_tuning_word = tuning_word;
    fpga_last_span = span;
    fpga_hw4_write_timing_frame(tuning_word, span);
}

void fpga_write_scope_timing(uint32_t span) {
    fpga_last_span = span;
    fpga_hw4_write_timing_frame(fpga_last_tuning_word, span);
}

void fpga_write_signal_buffer(const uint8_t *data, uint16_t len) {
    fpga_hw4_bus_writing = 1;
    gpio_set(GPIOB_BASE, FPGA_HW4_MOSI_PIN);
    gpio_clear(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    fpga_hw4_bus_output();
    for (uint16_t i = 0; i < len; ++i) {
        fpga_hw4_parallel_write_byte(data[i]);
    }
    fpga_hw4_bus_input();
    gpio_clear(GPIOA_BASE, FPGA_HW4_SELECT_PIN);
    gpio_clear(GPIOB_BASE, FPGA_HW4_MOSI_PIN);
    fpga_hw4_bus_writing = 0;
}

void fpga_capture_latch(void) {
    fpga_hw4_capture_ready_seen = 0;
    fpga_hw4_write_timing_frame(fpga_last_tuning_word, fpga_last_span);
    fpga_hw4_scope_read_state();
}

uint8_t fpga_capture_ready(void) {
    for (uint32_t i = 0; i < FPGA_HW4_READY_POLL_CYCLES; ++i) {
        if (gpio_read(GPIOB_BASE, FPGA_HW4_MISO_PIN)) {
            fpga_hw4_capture_ready_seen = 0;
            return 1u;
        }
    }
    return 0;
}

void fpga_capture_ready_irq_handler(void) {
    if (EXTI_PR & FPGA_HW4_MISO_PIN) {
        EXTI_PR = FPGA_HW4_MISO_PIN;
        fpga_hw4_capture_ready_seen = 1;
    }
}

uint8_t fpga_capture_read(uint8_t *dst, uint16_t len) {
    fpga_hw4_scope_read_state();
    for (uint16_t i = 0; i < len; ++i) {
        dst[i] = fpga_hw4_parallel_read_byte();
    }
    return 1u;
}

uint8_t fpga_capture_read_slow_point(uint8_t sample[2]) {
    // The roll timer uses the same bus in its ISR. Do not switch the pin
    // direction or clock a read while the foreground is sending a frame.
    if (!sample || fpga_hw4_bus_writing) {
        return 0;
    }

    fpga_hw4_scope_read_state();
    sample[0] = fpga_hw4_parallel_read_byte();
    sample[1] = fpga_hw4_parallel_read_byte();
    fpga_capture_latch();
    return 1u;
}

#else

// A USB generator command can write SPI3 while the roll timer is running.
static volatile uint8_t fpga_spi_writing;
static uint32_t roll_strobe_cycles;
static uint8_t roll_capture_armed;
#if LEGACY_RING_TRIGGER
enum { RING_SAMPLE = 1u << 10, RING_DUAL = 1u << 11, RING_SOURCE = 1u << 12 };
static uint16_t ring_config = RING_DUAL | RING_SAMPLE | 1u;
static uint8_t roll_shift_ready;
uint8_t fpga_ring_select(uint8_t ch, uint8_t level, uint8_t falling, uint8_t force, uint8_t peak, uint8_t mono) {
    uint16_t config = force ? 1u : (uint16_t)((falling << 9) | (level << 1));
    if (ch && (!force || mono)) config |= RING_SOURCE;
    if (!peak) config |= RING_SAMPLE;
    if (!mono) config |= RING_DUAL;
    uint8_t changed = config != ring_config;
    ring_config = config;
    return changed;
}
static void roll_bus_wait(uint32_t us);
uint8_t fpga_ring_hold_unfinished(void) {
    if (fpga_capture_ready()) return 0;
    gpio_set(GPIOC_BASE, 1u << 0);
    gpio_set(GPIOC_BASE, 1u << 2);
    return 1;
}
#endif

void fpga_capture_ready_irq_handler(void) {
}

static void spi3_write_raw(uint8_t value) {
    while (!(SPI_STS(SPI3_BASE) & SPI_STS_TXE)) {
    }
    SPI_DT(SPI3_BASE) = value;
    while (SPI_STS(SPI3_BASE) & SPI_STS_BSY) {
    }
    (void)SPI_DT(SPI3_BASE);
}

static uint8_t spi3_transfer_raw_timeout(uint8_t value, uint8_t *out) {
    uint32_t timeout = SPI_CAPTURE_TIMEOUT;

    while (!(SPI_STS(SPI3_BASE) & SPI_STS_TXE)) {
        if (!--timeout) {
            return 0;
        }
    }
    SPI_DT(SPI3_BASE) = value;

    timeout = SPI_CAPTURE_TIMEOUT;
    while (SPI_STS(SPI3_BASE) & SPI_STS_BSY) {
        if (!--timeout) {
            return 0;
        }
    }

    timeout = SPI_CAPTURE_TIMEOUT;
    while (!(SPI_STS(SPI3_BASE) & SPI_STS_RXNE)) {
        if (!--timeout) {
            return 0;
        }
    }
    *out = (uint8_t)SPI_DT(SPI3_BASE);
    return 1;
}

static void spi3_write_framed(uint8_t value) {
    gpio_clear(GPIOA_BASE, 1u << 15);
    spi3_write_raw(value);
    gpio_set(GPIOA_BASE, 1u << 15);
}

static void fpga_spi_begin(void) {
    RCC_APB1ENR |= 1u << 15; // SPI3
    roll_strobe_cycles = (clock_ahb_hz(RCC_CFGR, RCC_CFGR2, RCC_MISC3) + 999999u) / 1000000u;

    AFIO_MAPR = (AFIO_MAPR & ~(7u << 24)) | (2u << 24); // release PB3/PB4/PB5 from JTAG

    gpio_config_mask(GPIOC_BASE, (1u << 0) | (1u << 1) | (1u << 2) | FPGA_CONFIG_RESET | (1u << 10), 0x1);
    gpio_config_mask(GPIOA_BASE, 1u << 15, 0x1);
    gpio_config_mask(GPIOB_BASE, (1u << 3) | (1u << 5), 0x9u);
    gpio_config_mask(GPIOB_BASE, 1u << 4, 0x4);
    gpio_config_mask(GPIOA_BASE, 1u << 8, 0x9u);
    gpio_config_mask(GPIOC_BASE, 1u << 3, 0x4);
    gpio_config_mask(GPIOC_BASE, 1u << 8, 0x8);
    gpio_set(GPIOC_BASE, 1u << 8);

    gpio_set(GPIOA_BASE, 1u << 15);
    gpio_clear(GPIOC_BASE, (1u << 0) | (1u << 1) | (1u << 2));
    fpga_start_clock_output();

    SPI_CTRL1(SPI3_BASE) = 0;
    SPI_CTRL2(SPI3_BASE) = 0;
    SPI_CTRL1(SPI3_BASE) = (1u << 9) | (1u << 8) | (1u << 2) |
                           (((uint32_t)FPGA_SPI_BR & 7u) << 3) |
                           (1u << 1) | (1u << 0);
    SPI_CTRL1(SPI3_BASE) |= 1u << 6;
}

static void fpga_write_strobe(uint8_t value) {
    gpio_set(GPIOC_BASE, 1u << 2);
    spi3_write_framed(value);
    gpio_clear(GPIOC_BASE, 1u << 2);
}

void fpga_init_once(void) {
    if (fpga_loaded) {
        return;
    }

    fpga_spi_begin();

    gpio_clear(GPIOA_BASE, 1u << 15);
    gpio_clear(GPIOC_BASE, FPGA_CONFIG_RESET);
    delay_ms(10);
    gpio_set(GPIOC_BASE, FPGA_CONFIG_RESET);
    delay_ms(1);

    if (!fpga_stream_image(fpga_packed, fpga_packed_size, fpga_image_size, spi3_write_raw)) {
        gpio_set(GPIOA_BASE, 1u << 15);
        gpio_clear(GPIOC_BASE, FPGA_CONFIG_RESET);
        return;
    }
    for (uint16_t i = 0; i < 200u; ++i) {
        spi3_write_raw(0);
    }
    fpga_ready_flag = gpio_read(GPIOC_BASE, 1u << 8) ? 1u : 0u;
    gpio_set(GPIOA_BASE, 1u << 15);

    gpio_clear(GPIOC_BASE, 1u << 2);
    gpio_set(GPIOC_BASE, 1u << 10);
    delay_ms(1);
    gpio_clear(GPIOC_BASE, 1u << 0);
    gpio_clear(GPIOC_BASE, 1u << 10);
    delay_ms(1);
    gpio_set(GPIOC_BASE, 1u << 10);
    delay_ms(1);

    if (gpio_read(GPIOC_BASE, 1u << 8)) {
        fpga_ready_flag = 1u;
    }
    fpga_loaded = 1u;
}

uint8_t fpga_ready(void) {
    return fpga_ready_flag;
}

void fpga_write_timing(uint32_t tuning_word, uint32_t span) {
    fpga_last_tuning_word = tuning_word;
    fpga_last_span = span;
    fpga_capture_discard();
    fpga_spi_writing = 1;
#if LEGACY_RING_TRIGGER
    gpio_clear(GPIOC_BASE, 1u << 1);
#endif
    // The timing port can latch the preceding SPI byte as soon as PC0
    // rises. Prime it with the actual MSB, including the DDS hold bit.
    uint8_t msb = (uint8_t)(tuning_word >> 24);
    fpga_write_strobe(msb);
    gpio_set(GPIOC_BASE, 1u << 0);
    gpio_clear(GPIOC_BASE, 1u << 1);

    spi3_write_framed(msb);
    spi3_write_framed((uint8_t)(tuning_word >> 16));
    spi3_write_framed((uint8_t)(tuning_word >> 8));
    spi3_write_framed((uint8_t)tuning_word);
    spi3_write_framed((uint8_t)(span >> 24));
    spi3_write_framed((uint8_t)(span >> 16));
    spi3_write_framed((uint8_t)(span >> 8));
    spi3_write_framed((uint8_t)span);

    gpio_clear(GPIOC_BASE, 1u << 0);
    fpga_spi_writing = 0;
}

void fpga_write_scope_timing(uint32_t span) {
    fpga_write_timing(fpga_last_tuning_word, span);
}

void fpga_write_signal_buffer(const uint8_t *data, uint16_t len) {
    fpga_capture_discard();
    fpga_spi_writing = 1;
#if LEGACY_RING_TRIGGER
    gpio_clear(GPIOC_BASE, 1u << 1);
#endif
    fpga_write_strobe(0);
    gpio_set(GPIOC_BASE, (1u << 0) | (1u << 1));
    for (uint16_t i = 0; i < len; ++i) {
        spi3_write_framed(data[i]);
    }
    gpio_clear(GPIOC_BASE, 1u << 0);
    fpga_spi_writing = 0;
}

void fpga_capture_latch(void) {
    fpga_capture_discard();
#if LEGACY_RING_TRIGGER
    gpio_clear(GPIOC_BASE, 1u << 2);
    gpio_set(GPIOC_BASE, 1u << 0);
    roll_bus_wait(2);
    for (uint16_t bit = RING_DUAL; bit; bit >>= 1) {
        if (ring_config & bit) gpio_set(GPIOC_BASE, 1u << 1);
        else gpio_clear(GPIOC_BASE, 1u << 1);
        roll_bus_wait(2);
        gpio_set(GPIOC_BASE, 1u << 2);
        roll_bus_wait(2);
        if (bit == 1u) {
            // The shift strobe sampled FORCE; the channel latch continues
            // to sample PC1 until arm is released.
            if (ring_config & RING_SOURCE) gpio_set(GPIOC_BASE, 1u << 1);
            else gpio_clear(GPIOC_BASE, 1u << 1);
            delay_ms(FPGA_LATCH_SETTLE_MS);
        }
        gpio_clear(GPIOC_BASE, 1u << 2);
        roll_bus_wait(2);
    }
    gpio_clear(GPIOC_BASE, (1u << 0) | (1u << 1));
#else
    gpio_set(GPIOC_BASE, 1u << 0);
    gpio_set(GPIOC_BASE, 1u << 2);
    delay_ms(FPGA_LATCH_SETTLE_MS);
    gpio_clear(GPIOC_BASE, 1u << 2);
    gpio_clear(GPIOC_BASE, 1u << 0);
#endif
}

static void roll_bus_wait(uint32_t us) {
    uint32_t start = board_cycle_counter_read();
    uint32_t cycles = us * roll_strobe_cycles;
    while (board_cycle_counter_read() - start < cycles) {}
}

void fpga_legacy_roll_arm(void) {
    // READY must go busy in the idle bus state, not just while PC2 is asserted.
    // A fresh legacy roll buffer takes at least 80 us. Bound retries in the
    // timer IRQ; never publish the previous buffer if no start was accepted.
    roll_capture_armed = 0;
    if (fpga_spi_writing) return;
    // Allow the legacy board to settle before sampling, not after it. A
    // 20 us pre-arm guard eliminated small CH2 spikes in the loopback test;
    // advancing the RAM address or waiting after arm did not.
    roll_bus_wait(25u);
    for (unsigned attempt = 0; attempt < 8; ++attempt) {
#if LEGACY_RING_TRIGGER
        gpio_set(GPIOC_BASE, 1u << 1); // Each timer arm shifts FORCE into Q0.
#endif
        gpio_set(GPIOC_BASE, 1u << 0);
        roll_bus_wait(1u);
#if LEGACY_RING_TRIGGER
        // Prime all stages once on entering ROLL. Subsequent one-bit arms
        // keep DUAL, SAMPLE and FORCE high without extra IRQ overhead.
        if (!roll_shift_ready) {
            for (uint16_t bit = RING_DUAL; bit > 1u; bit >>= 1) {
                gpio_set(GPIOC_BASE, 1u << 2);
                roll_bus_wait(1u);
                gpio_clear(GPIOC_BASE, 1u << 2);
                roll_bus_wait(1u);
            }
            roll_shift_ready = 1;
        }
#endif
        gpio_set(GPIOC_BASE, 1u << 2);
        roll_bus_wait(1u); // Stock 2.0.2 pulses for one timer tick.
        gpio_clear(GPIOC_BASE, 1u << 2);
        roll_bus_wait(1u);
        gpio_clear(GPIOC_BASE, 1u << 0);
        roll_bus_wait(1u);
        if (!fpga_capture_ready()) {
            roll_capture_armed = 1;
            return;
        }
    }
}

uint8_t fpga_capture_ready(void) {
    return gpio_read(GPIOC_BASE, 1u << 3) ? 1u : 0u;
}

// SPI3: RX is DMA2 channel 1, TX channel 2. The LCD uses DMA1.
// Only the foreground starts/collects blocks. Timer ROLL owns the bus
// exclusively after scope_hw_slow_start() has discarded any block.
enum {
    RX_CH = DMA2_BASE + 8u, TX_CH = DMA2_BASE + 28u,
    DMA_BOTH_COMPLETE = 0x22u, DMA_ERRORS = 0x88u, DMA_PAIR_FLAGS = 0xffu,
    DMA_ENABLE = 1u, DMA_TO_PERIPH = 1u << 4, DMA_INCREMENT = 1u << 7,
    DMA_PERIPH_16 = 1u << 8, DMA_HIGH = 2u << 12, DMA_HIGHEST = 3u << 12,
    SPI_DMA_BOTH = 3u, SPI_ERRORS = 0x70u, DMA_TIMEOUT_US = 15000u,
};

static struct {
    enum { RX_IDLE, RX_ACTIVE, RX_COMPLETE, RX_FAILED } state;
    uint8_t *dst;
    uint16_t len;
    uint8_t restore_clock;
    uint32_t start_us;
    uint8_t dummy; // TX source must live until the last DMA request.
} capture;

static void dma_barrier(void) {
#if defined(__thumb__)
    __asm__ volatile("dsb" ::: "memory");
#endif
}

static void capture_end(void) {
    gpio_set(GPIOA_BASE, 1u << 15);
    gpio_clear(GPIOC_BASE, 1u << 1);
}

// Load the stopped ring pointer, then skip the last written pair. Neither
// the two skipped bytes nor the DMA payload need a chip-select edge.
static uint8_t capture_select(uint8_t roll) {
    uint8_t discard, first;
    // Keep the scope selected during PC2 to avoid disturbing a running DDS.
    gpio_clear(GPIOC_BASE, 1u << 0);
    gpio_set(GPIOC_BASE, 1u << 1);
    if (roll) roll_bus_wait(1u);
    (void)SPI_DT(SPI3_BASE);
    gpio_set(GPIOC_BASE, 1u << 2);
    if (roll) roll_bus_wait(1u);
    gpio_clear(GPIOA_BASE, 1u << 15);
    uint8_t ok = spi3_transfer_raw_timeout(0, &discard);
    gpio_set(GPIOA_BASE, 1u << 15);
    if (roll) roll_bus_wait(1u);
    gpio_clear(GPIOC_BASE, 1u << 2);
    if (roll) roll_bus_wait(1u);
    gpio_clear(GPIOA_BASE, 1u << 15);
    if (!ok || !spi3_transfer_raw_timeout(0, &first) ||
        !spi3_transfer_raw_timeout(0, &discard)) {
        capture_end();
        return 0;
    }
    return 1;
}

static void capture_start(uint8_t *dst, uint16_t len) {
    capture.dst = dst;
    capture.len = len;
    capture.state = RX_FAILED;
    capture.restore_clock = !(RCC_AHBENR & 2u);
    RCC_AHBENR |= 2u;
    (void)RCC_AHBENR;
    if (SPI_CTRL2(SPI3_BASE) || REG32(RX_CH) || REG32(TX_CH) ||
        (REG32(DMA2_BASE) & DMA_PAIR_FLAGS) || !capture_select(0)) {
        if (capture.restore_clock) RCC_AHBENR &= ~2u;
        return;
    }
    REG32(RX_CH+4) = REG32(TX_CH+4) = len;
    REG32(RX_CH+8) = REG32(TX_CH+8) = SPI3_BASE + 12u;
    REG32(RX_CH+12) = (uint32_t)(uintptr_t)dst;
    REG32(TX_CH+12) = (uint32_t)(uintptr_t)&capture.dummy;
    dma_barrier();
    REG32(RX_CH) = DMA_HIGHEST | DMA_PERIPH_16 | DMA_INCREMENT | DMA_ENABLE;
    REG32(TX_CH) = DMA_HIGH | DMA_PERIPH_16 | DMA_TO_PERIPH | DMA_ENABLE;
    capture.start_us = TMR_CNT(TMR2_BASE);
    capture.state = RX_ACTIVE;
    SPI_CTRL2(SPI3_BASE) = SPI_DMA_BOTH;
}

static void capture_finish(uint8_t success) {
    SPI_CTRL2(SPI3_BASE) = 0;
    REG32(TX_CH) = REG32(RX_CH) = 0;
    dma_barrier();
    REG32(DMA2_BASE+4) = DMA_PAIR_FLAGS;
    // On cancellation a byte can still be in the shift register.
    if (!success) {
        uint32_t timeout = SPI_CAPTURE_TIMEOUT;
        while ((SPI_STS(SPI3_BASE) & SPI_STS_BSY) && --timeout) {}
    }
    (void)SPI_DT(SPI3_BASE);
    (void)SPI_STS(SPI3_BASE);
    capture_end();
    if (capture.restore_clock) RCC_AHBENR &= ~2u;
    capture.state = success ? RX_COMPLETE : RX_FAILED;
}

static void capture_poll(void) {
    if (capture.state != RX_ACTIVE) return;
    uint32_t flags = REG32(DMA2_BASE);
    uint32_t spi = SPI_STS(SPI3_BASE);
    if ((flags & DMA_ERRORS) || (spi & SPI_ERRORS)) {
        capture_finish(0);
    } else if ((flags & DMA_BOTH_COMPLETE) == DMA_BOTH_COMPLETE &&
               !REG32(RX_CH+4) && !REG32(TX_CH+4) && !(spi & SPI_STS_BSY)) {
        capture_finish(1);
    } else if (TMR_CNT(TMR2_BASE) - capture.start_us >= DMA_TIMEOUT_US) {
        capture_finish(0);
    }
}

void fpga_capture_discard(void) {
#if LEGACY_RING_TRIGGER
    roll_shift_ready = 0;
#endif
    if (capture.state == RX_ACTIVE) capture_finish(0);
    capture.state = RX_IDLE;
}

uint8_t fpga_capture_prefetch(uint8_t *dst, uint16_t len) {
    capture_poll();
    if (capture.state == RX_IDLE && fpga_ready_flag && !fpga_spi_writing &&
        dst && len && len <= FPGA_SCOPE_BUFFER_BYTES && fpga_capture_ready()) {
        capture_start(dst, len);
    }
    return capture.state == RX_COMPLETE || capture.state == RX_FAILED;
}

uint8_t fpga_capture_read(uint8_t *dst, uint16_t len) {
    if (!dst || !len || len > FPGA_SCOPE_BUFFER_BYTES || fpga_spi_writing) return 0;
    if (capture.dst != dst || capture.len != len) fpga_capture_discard();
    capture_poll();
    // Calibration and a READY edge just before the foreground poll may
    // have no prefetched data. They use exactly the same DMA transaction.
    if (capture.state == RX_IDLE) capture_start(dst, len);
    while (capture.state == RX_ACTIVE) capture_poll();
    uint8_t ok = capture.state == RX_COMPLETE;
    capture.state = RX_IDLE;
    return ok;
}

uint8_t fpga_capture_read_slow_point(uint8_t sample[2]) {
    if (!sample || fpga_spi_writing) {
        roll_capture_armed = 0;
        return 0;
    }
    if (!roll_capture_armed || !fpga_capture_ready()) {
        fpga_legacy_roll_arm();
        return 0;
    }
    roll_capture_armed = 0;

    // A timer tick needs one pair, not a block DMA setup. Use the same
    // ring origin and continuous chip select as the block reader.
    if (!capture_select(1)) return 0;
    uint8_t ok = spi3_transfer_raw_timeout(0, &sample[0]) &&
                 spi3_transfer_raw_timeout(0, &sample[1]);
    gpio_set(GPIOA_BASE, 1u << 15);
    if (!ok) {
        gpio_clear(GPIOC_BASE, 1u << 1);
        return 0;
    }
    fpga_legacy_roll_arm();
    return 1;
}

#endif
