#include "../src/hw.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static union { uint32_t words[512]; uint16_t halves[1024]; } own_page;
#define flash own_page.words
static uint32_t stock[88];
static unsigned stock_reads;
static uint32_t flash_regs[32];
static uint32_t *test_reg(uint32_t addr) {
    if (addr >= 0x080FF000u && addr < 0x080FF000u + sizeof(stock)) {
        assert(HW_TARGET_HW40 || addr < 0x080FF000u + 66u * 4u);
        ++stock_reads;
        return &stock[(addr - 0x080FF000u) / 4u];
    }
    assert(addr >= 0x080FF800u && addr < 0x080FF800u + sizeof(flash));
    return &flash[(addr - 0x080FF800u) / 4u];
}
static uint16_t *test_write_addr(uint32_t addr) {
    assert(addr >= 0x080FF800u && addr < 0x080FF800u + sizeof(flash));
    return &own_page.halves[(addr - 0x080FF800u) / 2u];
}
#undef REG32
#define REG32(addr) (*test_reg(addr))
#undef REG16
#define REG16(addr) (*test_write_addr(addr))
#undef FLASH_R_BASE
#define FLASH_R_BASE ((uintptr_t)flash_regs)
// Test the real record loader without Cortex-M interrupt instructions.
#define __asm__
#define volatile(...)
#include "../src/settings.c"
#undef volatile
#undef __asm__

static unsigned record_count;

static void put_record(uint8_t type, uint16_t payload) {
    flash[1u + record_count++] = settings_state_record(type, payload);
}

static void put_u32(uint8_t lo_type, uint32_t value) {
    put_record(lo_type, (uint16_t)value);
    put_record((uint8_t)(lo_type + 1u), (uint16_t)(value >> 16));
}

static void test_split_values(void) {
    settings_state_t settings;

    memset(flash, 0xFF, sizeof(flash));
    flash[0] = SETTINGS_PAGE_MAGIC;
    record_count = 0;
    put_u32(SETTINGS_STATE_SIGGEN_FREQ_LO, 65536u);
    put_u32(SETTINGS_STATE_BODE_START_LO, 131072u);
    put_u32(SETTINGS_STATE_BODE_STOP_LO, 196608u);
    put_u32(SETTINGS_STATE_SIGGEN_SWEEP_START_LO, 65536u);
    put_u32(SETTINGS_STATE_SIGGEN_SWEEP_STOP_LO, 262144u);
    assert(settings_load(&settings));
    assert(settings.siggen_freq_hz == 65536u);
    assert(settings.bode_start_hz == 131072u && settings.bode_stop_hz == 196608u);
    assert(settings.siggen_sweep_start_hz == 65536u && settings.siggen_sweep_stop_hz == 262144u);

    // Out of range values are still clamped once everything is loaded.
    memset(flash, 0xFF, sizeof(flash));
    flash[0] = SETTINGS_PAGE_MAGIC;
    record_count = 0;
    put_u32(SETTINGS_STATE_SIGGEN_FREQ_LO, 0u);
    put_u32(SETTINGS_STATE_SIGGEN_SWEEP_MS_LO, 0x00010000u);
    put_u32(SETTINGS_STATE_SIGGEN_FM_FREQ_LO, 0x00010000u);
    put_record(SETTINGS_STATE_SCOPE_TRIGGER, 0u);
    assert(settings_load(&settings));
    assert(settings.siggen_freq_hz == SETTINGS_SIGGEN_DEFAULT_FREQ_HZ);
    assert(settings.siggen_sweep_ms == 9999u && settings.siggen_fm_freq_hz == SETTINGS_SIGGEN_FM_MAX_HZ);
    assert(settings.scope_trigger_level == 12u);
}

// The settings page lives at 0x080FF800, the last 2 KiB of flash, and a
// firmware update never erases it: flashing OpenScope over the stock FNIRSI
// firmware leaves whatever that firmware had written there.
//
// A state record carries no magic number at all -- only an 8-bit type byte
// (0xC9..0xE0) and an 8-bit XOR checksum -- so foreign words can be mistaken
// for saved settings. This measures how often that happens.
static void test_foreign_flash_is_rejected(void) {
    settings_state_t loaded;
    settings_state_t clean;
    unsigned pages_adopting = 0;
    unsigned siggen_hits = 0;
    const unsigned pages = 400u;

    // Reference: an erased page must yield untouched defaults.
    memset(flash, 0xFF, sizeof(flash));
    memset(&clean, 0, sizeof(clean));
    (void)settings_load(&clean);

    for (unsigned p = 0; p < pages; ++p) {
        // Reproducible pseudo-random filling, standing in for foreign data.
        uint32_t x = (p + 1u) * 2654435761u;
        for (unsigned i = 0; i < sizeof(flash) / sizeof(flash[0]); ++i) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            flash[i] = x;
        }
        // Count words a foreign page would pass off as generator settings.
        for (unsigned i = 0; i < sizeof(flash) / sizeof(flash[0]); ++i) {
            uint8_t type = (uint8_t)(flash[i] >> 24);
            uint16_t payload = (uint16_t)(flash[i] >> 8);
            if ((uint8_t)flash[i] != settings_state_checksum(type, payload)) continue;
            if (type == SETTINGS_STATE_SIGGEN_CORE ||
                type == SETTINGS_STATE_SIGGEN_FREQ_LO ||
                type == SETTINGS_STATE_SIGGEN_FREQ_HI) {
                ++siggen_hits;
            }
        }
        memset(&loaded, 0, sizeof(loaded));
        (void)settings_load(&loaded);
        if (memcmp(&loaded, &clean, sizeof(loaded)) != 0) {
            ++pages_adopting;
        }
    }

    // Without the page signature, 77 of these 400 pages changed the restored
    // settings and 11 words were taken for generator records -- an 8-bit type
    // plus an 8-bit XOR simply does not reject foreign data.
    printf("settings: %u/%u foreign pages changed the restored settings "
           "(%u would-be generator records ignored)\n",
           pages_adopting, pages, siggen_hits);
    assert(siggen_hits > 0u);   // foreign data does look like records...
    assert(pages_adopting == 0u); // ...but the signature keeps it out
}

// A page written by this firmware must still be read back normally.
static void test_signed_page_is_kept(void) {
    settings_state_t settings;

    memset(flash, 0xFF, sizeof(flash));
    flash[0] = SETTINGS_PAGE_MAGIC;
    record_count = 0;
    put_u32(SETTINGS_STATE_SIGGEN_FREQ_LO, 4242u);
    put_record(SETTINGS_STATE_SCOPE_CORE, (3u << 10) | (1u << 9) | (1u << 12));
    put_record(SETTINGS_STATE_SCOPE_TRIGGER, 213);
    assert(settings_load(&settings));
    assert(settings.siggen_freq_hz == 4242u);
    assert(settings.scope_trigger_mode == 3 && settings.scope_trigger_source == 2 &&
           settings.scope_trigger_edge == 1 && settings.scope_trigger_level == 213);

    // And an unsigned page must fall back to defaults, not to those records.
    flash[0] = 0xFFFFFFFFu;
    assert(!settings_load(&settings));
    assert(settings.siggen_freq_hz != 4242u);
}

static void test_stock_baseline_seed(void) {
    settings_state_t s;
    memset(flash, 0xFF, sizeof(flash));
    stock[0] = 0x12345678;
    stock[65] = 0x12345679;
    for (unsigned i = 0; i < 18; ++i) stock[42 + i] = 1800 + i;
    stock[42] = 0;
    stock[59] = 4095;
    stock_reads = 0;
#if HW_TARGET_HW40
    assert(!settings_load(&s) && !settings_dirty); // not the 2.1.0 layout
    stock[87] = 0x12345678;
    for (unsigned i = 0; i < 18; ++i) stock[60 + i] = 480 + i;
    const uint32_t gain[] = {0x40AE1A26u, 0x40B2C0F4u, 0x40B2E43Fu, 0x40B7ABD0u};
    memcpy(stock + 83, gain, sizeof(gain));
#else
    stock[87] = 0x12345678;
    stock[65] = 505;
    assert(!settings_load(&s) && !settings_dirty); // not the 2.0.2 layout
    stock[65] = 0x12345679;
#endif
    assert(!settings_load(&s)); // no saved OpenScope records
    assert(stock_reads && settings_dirty && flash[0] == UINT32_MAX);
    for (unsigned ch = 0; ch < 2; ++ch) {
        assert(s.scope_bias_source[ch] == SETTINGS_BIAS_STOCK);
        for (unsigned r = 0; r < 9; ++r) {
            assert(s.scope_bias[ch][r] == stock[42 + 9*ch + r]);
            assert(s.scope_bias_rate[ch][r] == (HW_TARGET_HW40 ? stock[60 + 9*ch + r] : SETTINGS_SCOPE_BIAS_RATE_DEFAULT));
        }
    }
    settings_note(&s);
    assert(settings_dirty);
    settings_flush();
    assert(settings_first_free_addr() == SETTINGS_PAGE_FIRST + SETTINGS_WRITE_BYTES);
    stock_reads = 0;
    stock[42] = 2020;
    assert(settings_load(&s) && !settings_dirty && s.scope_bias[0][0] == 0);
    assert(s.scope_bias_source[0] == SETTINGS_BIAS_STOCK && s.scope_bias_source[1] == SETTINGS_BIAS_STOCK);
    s.scope_bias_source[1] = SETTINGS_BIAS_CALIBRATED;
    settings_note(&s);
    assert(settings_dirty); // even if calibration returned exactly the same DAC values
    settings_flush();
    assert(settings_load(&s) && s.scope_bias_source[1] == SETTINGS_BIAS_CALIBRATED);
    assert(!stock_reads && s.scope_bias_source[0] == SETTINGS_BIAS_STOCK && s.scope_bias[1][8] == 4095);
#if HW_TARGET_HW40
    for (unsigned ch = 0; ch < 2; ++ch) {
        assert(s.scope_scale_source[ch] == SETTINGS_BIAS_STOCK);
        for (unsigned r = 0; r < 9; ++r) assert(s.scope_bias_rate[ch][r] == stock[60 + 9*ch + r]);
        for (unsigned b = 0; b < 2; ++b) assert(s.scope_gain_bits[ch][b] == gain[ch * 2 + b]);
    }
#endif

    // Old signed snapshots have no provenance, even when their values look like defaults.
    memset(flash, 0xFF, sizeof(flash));
    flash[0] = SETTINGS_PAGE_MAGIC;
    flash[1] = settings_record_for(&s);
    flash[2] = settings_scope_cal_record(0, 0, 0, 1861);
    flash[3] = settings_scope_cal_record(0, 1, 8, 1234);
    assert(settings_load(&s) && !settings_dirty && !stock_reads);
    assert(s.scope_bias[0][0] == 1861 && s.scope_bias[1][8] == 1234);
    assert(s.scope_bias_source[0] == SETTINGS_BIAS_UNKNOWN && s.scope_bias_source[1] == SETTINGS_BIAS_UNKNOWN);
#if HW_TARGET_HW40
    assert(!s.scope_gain_bits[1][1] && s.scope_scale_source[1] == SETTINGS_BIAS_UNKNOWN);
    // A truncated or checksum-damaged gain must not turn into a different float.
    flash[4] = settings_state_record(SETTINGS_GAIN_FIRST, 0x1234);
    assert(settings_load(&s) && !s.scope_gain_bits[0][0]);
    flash[5] = settings_state_record(SETTINGS_GAIN_FIRST + 1u, 0x40AEu) ^ 1u;
    assert(settings_load(&s) && !s.scope_gain_bits[0][0]);
#endif

    // Even a signed page without any valid records permits first-install import.
    flash[1] = 0;
    flash[2] = UINT32_MAX;
    assert(!settings_load(&s) && settings_dirty && s.scope_bias[0][0] == 2020);
    const unsigned bad_words[] = {0, 59, HW_TARGET_HW40 ? 87 : 65,
#if HW_TARGET_HW40
        77, 83, 85, 86,
#endif
    };
    for (unsigned i = 0; i < sizeof(bad_words)/sizeof(*bad_words); ++i) {
        unsigned w = bad_words[i];
        uint32_t saved = stock[w];
        stock[w] = w == 59 ? 0x10001u : w == 85 ? 0x7F800000u : w == 86 ? 0x7FC00000u : 0u;
        assert(!settings_load(&s) && !settings_dirty);
        for (unsigned ch = 0; ch < 2; ++ch) {
            assert(s.scope_bias_source[ch] == SETTINGS_BIAS_DEFAULT);
            for (unsigned r = 0; r < 9; ++r) {
                assert(s.scope_bias[ch][r] == SETTINGS_SCOPE_BIAS_DEFAULT);
                assert(s.scope_bias_rate[ch][r] == SETTINGS_SCOPE_BIAS_RATE_DEFAULT);
            }
#if HW_TARGET_HW40
            assert(s.scope_scale_source[ch] == SETTINGS_BIAS_DEFAULT && !s.scope_gain_bits[ch][0] && !s.scope_gain_bits[ch][1]);
#endif
        }
        stock[w] = saved;
    }
}

int main(void) {
    test_split_values();
    test_foreign_flash_is_rejected();
    test_signed_page_is_kept();
    test_stock_baseline_seed();
    printf("settings: journal, stock baseline and hardware isolation passed\n");
    return 0;
}
