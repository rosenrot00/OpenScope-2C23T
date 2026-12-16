#include "../src/hw.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef union { uint32_t words[512]; uint16_t halves[1024]; } page_t;
static page_t own_page, alt_page;
#define flash own_page.words
static uint32_t stock[88];
static unsigned stock_reads;
static uint32_t flash_regs[32];
static unsigned writes_left = UINT32_MAX;
static uint16_t ignored;
static uint8_t fail_erase;

static page_t *page_at(uint32_t addr) {
    uint32_t base = addr & ~2047u;
    assert(base == 0x080FF800u || base == 0x080FE800u);
    return base == 0x080FF800u ? &own_page : &alt_page;
}

static uint32_t *test_reg(uint32_t addr) {
    if (addr >= FLASH_R_BASE && addr < FLASH_R_BASE + sizeof(flash_regs)) {
        unsigned offset = addr - FLASH_R_BASE;
        assert(offset >= 0x40u); // Both settings pages are in bank 2.
        uint32_t *ctrl = &flash_regs[0x50 / 4];
        if (offset == 0x4Cu) {
            flash_regs[offset / 4] = 0; // W1C flags
            if (*ctrl & (1u << 6)) {
                assert(*ctrl & (1u << 1));
                *ctrl &= ~(1u << 6);
                if (!fail_erase) memset(page_at(flash_regs[0x54 / 4]), 0xFF, sizeof(page_t));
            }
        }
        return &flash_regs[offset / 4];
    }
    if (addr >= 0x080FF000u && addr < 0x080FF000u + sizeof(stock)) {
        assert(HW_TARGET_HW40 || addr < 0x080FF000u + 66u * 4u);
        ++stock_reads;
        return &stock[(addr - 0x080FF000u) / 4u];
    }
    return &page_at(addr)->words[(addr & 2047u) / 4u];
}
static uint16_t *test_write_addr(uint32_t addr) {
    assert(flash_regs[0x50 / 4] & 1u);
    uint16_t *p = &page_at(addr)->halves[(addr & 2047u) / 2u];
    assert(*p == UINT16_MAX);
    if (!writes_left) return &ignored;
    --writes_left;
    return p;
}
#undef REG32
#define REG32(addr) (*test_reg(addr))
#undef REG16
#define REG16(addr) (*test_write_addr(addr))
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
    assert(settings_latest_slot().addr == SETTINGS_PAGE_FIRST);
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

static void test_journal(void) {
    settings_state_t saved, next, loaded;
    memset(&own_page, 0xff, sizeof(own_page));
    memset(&alt_page, 0xff, sizeof(alt_page));
    settings_defaults(&saved, SETTINGS_BIAS_CALIBRATED);
    settings_clamp(&saved);
    saved.scope_bias[0][0] = 2020;
    saved.scope_bias[1][8] = 1999;
    saved.siggen_freq_hz = 4321;
    saved.siggen_amp_tenths_v = 5;
    assert(settings_write(&saved));
    assert(settings_load(&loaded) && settings_equal(&loaded, &saved));
    next = saved;
    next.siggen_amp_tenths_v = 7;
    next.scope_bias[0][0] = 1745;
    next.siggen_freq_hz = 1234;
    next.scope_measure_param = 12;
    next.scope_measure_mask[0] = 0x154f;
    next.scope_measure_mask[1] = 0x0ab2;

    for (unsigned rotate = 0; rotate < 2; ++rotate) {
        if (rotate) {
            for (unsigned i = 1; i < (SETTINGS_FLASH_SIZE - 4u) / SETTINGS_WRITE_BYTES; ++i)
                assert(settings_write(&saved));
            memset(&alt_page, 0, sizeof(alt_page));
            fail_erase = 1;
            assert(!settings_write(&next));
            assert(settings_load(&loaded) && settings_equal(&loaded, &saved));
            fail_erase = 0;
        }
        page_t before = own_page;
        unsigned cut;
        for (cut = 0; cut <= 2u * SETTINGS_SLOT_WORDS + 2u; ++cut) {
            own_page = before;
            memset(&alt_page, 0xff, sizeof(alt_page));
            writes_left = cut;
            settings_note(&next);
            settings_flush();
            unsigned committed = !settings_dirty;
            assert(settings_load(&loaded));
            assert(settings_equal(&loaded, committed ? &next : &saved));
            if (committed) break;
        }
        assert(settings_equal(&loaded, &next));
        settings_slot_t last = settings_latest_slot();
        assert(last.page == (rotate ? SETTINGS_ALT_BASE : SETTINGS_FLASH_BASE));
        // A damaged payload must not be partially adopted, even with a valid marker.
        REG32(last.addr + 8u) ^= 1u;
        assert(settings_load(&loaded) && settings_equal(&loaded, &saved));
        writes_left = UINT32_MAX;
        own_page = before;
    }
    assert(settings_write(&next));
    assert(settings_load(&loaded) && settings_equal(&loaded, &next));
    for (unsigned i = 0; i < 18; ++i) {
        next.siggen_amp_tenths_v = i + 1u;
        assert(settings_write(&next));
        assert(settings_load(&loaded) && settings_equal(&loaded, &next));
    }

    // First save after upgrading: leave the legacy calibration intact.
    memset(&own_page, 0xff, sizeof(own_page));
    memset(&alt_page, 0xff, sizeof(alt_page));
    flash[0] = SETTINGS_PAGE_MAGIC;
    // v2026.12.8 ended with provenance (no amplitude) and could leave a torn tail.
    uint32_t *tail = settings_encode_records(flash + 1, &saved) - 1;
    assert((tail[-1] >> 24) == SETTINGS_STATE_BIAS_SOURCE);
    tail[0] = settings_record_for(&next);
    tail[1] = settings_scope_cal_record(0, 0, 0, 1745);
    assert(settings_load(&loaded) && loaded.scope_bias[0][0] == 2020);
    assert(loaded.siggen_freq_hz == 4321 && loaded.scope_bias_source[1] == SETTINGS_BIAS_CALIBRATED);
    writes_left = 20;
    assert(!settings_write(&next));
    assert(settings_load(&loaded) && loaded.scope_bias[1][8] == 1999);
    assert(loaded.siggen_amp_tenths_v == SETTINGS_SIGGEN_DEFAULT_AMP_TENTHS);
    writes_left = UINT32_MAX;
    assert(settings_write(&next));
    assert(settings_load(&loaded) && settings_equal(&loaded, &next));
    assert(flash[0] == SETTINGS_PAGE_MAGIC);
    settings_factory_reset();
    assert(settings_load(&loaded) && loaded.siggen_amp_tenths_v == SETTINGS_SIGGEN_DEFAULT_AMP_TENTHS);
}

int main(void) {
    test_split_values();
    test_foreign_flash_is_rejected();
    test_signed_page_is_kept();
    test_stock_baseline_seed();
    test_journal();
    printf("settings: journal, stock baseline and hardware isolation passed\n");
    return 0;
}
