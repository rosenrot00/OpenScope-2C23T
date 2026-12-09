#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../src/hw.h"

static uint32_t cfg, misc1, misc3;
#undef RCC_CFGR
#undef RCC_CFGR2
#undef RCC_MISC3
#define RCC_CFGR cfg
#define RCC_CFGR2 misc1
#define RCC_MISC3 misc3

// Mode commands go out through USART3: always ready (TXE, bit 7), last byte kept.
static uint32_t usart_sts = 1u << 7, usart_dt;
#undef USART_STS
#undef USART_DT
#define USART_STS(base) usart_sts
#define USART_DT(base) usart_dt

// Test the real decoder without Cortex-M interrupt instructions or MMIO calls.
#define __asm__
#define volatile(...)
#define dmm_current_mode dmm_wire_mode
#include "../src/dmm.c"
#undef dmm_current_mode
#undef volatile
#undef __asm__
#include "../src/ui.c"
#include "../src/font.c"

static char last_usb_mode[16];
static char last_usb_value[16];
static char last_usb_unit[16];
static uint8_t last_usb_valid;

void delay_ms(uint32_t elapsed) { (void)elapsed; }
void settings_note(const settings_state_t *settings) { (void)settings; }
void usb_cdc_send_dmm(const char *mode, const char *value, const char *unit, uint8_t valid) {
    snprintf(last_usb_mode, sizeof(last_usb_mode), "%s", mode ? mode : "");
    snprintf(last_usb_value, sizeof(last_usb_value), "%s", value ? value : "");
    snprintf(last_usb_unit, sizeof(last_usb_unit), "%s", unit ? unit : "");
    last_usb_valid = valid;
}

static void make_frame(const char digits[4], unsigned dots, uint8_t prefix,
                       uint8_t flags_b, uint8_t flags_c, uint8_t frame[9]) {
    uint8_t segments[4];
    for (unsigned i = 0; i < 4; ++i) {
        const char *p = strchr(dmm_segment_chars, digits[i]);
        assert(p);
        segments[i] = dmm_segment_codes[p - dmm_segment_chars];
        if (dots & (1u << i)) segments[i] |= 0x10;
    }
    frame[0] = 0x5A;
    frame[1] = 0xA5;
    frame[2] = segments[0] & 0xF0;
    frame[3] = (segments[1] & 0xF0) | (segments[0] & 0x0F);
    frame[4] = (segments[2] & 0xF0) | (segments[1] & 0x0F);
    frame[5] = (segments[3] & 0xF0) | (segments[2] & 0x0F);
    frame[6] = (segments[3] & 0x0F) | prefix;
    frame[7] = flags_b;
    frame[8] = flags_c;
}

static void setup(uint8_t mode) {
    dmm_wire_mode = ui.dmm_mode = mode;
    ui.mode = UI_MODE_DMM;
    dmm_valid = dmm_synthetic_valid = dmm_numeric_valid = dmm_baud_locked = 0;
    dmm_value_fixed = 0;
    dmm_hold_active = dmm_rel_active = 0;
    rx_pos = rx_ready = 0;
    strcpy(dmm_value, "----");
    strcpy(dmm_unit, "?");
}

static void reading(uint8_t mode, const char digits[4], unsigned dots,
                    uint8_t prefix, uint8_t flags_b, uint8_t flags_c,
                    const char *value, const char *unit) {
    uint8_t frame[9];
    setup(mode);
    make_frame(digits, dots, prefix, flags_b, flags_c, frame);
    assert(parse_frame(frame));
    assert(dmm_reading_is_real() && dmm_baud_locked);
    assert(strcmp(dmm_value_text(), value) == 0);
    assert(strcmp(dmm_unit_text(), unit) == 0);
}

static void test_stock_decoding(void) {
    // Stock digit renderers: 2.0.2 at 0x0800D1B4, 2.1.0 at 0x0800C52C.
    reading(0, "1234", 8, 0, 0, 2, "123.4", "V");
    reading(1, "1234", 8, 0, 0, 2, "123.4", "V");
    reading(2, "1234", 8, 0, 0, 2, "123.4", "V");
    reading(5, "0123", 8, 0x10, 0x10, 0, "12.3", "UF");
    reading(3, "1234", 0, 0, 0x20, 0, "1234.0", "OHM");
    reading(1, "1234", 0, 0, 0, 2, "1234", "V");
    reading(12, "1234", 2, 0x10, 0, 1, "1.234", "UA");
    assert(strcmp(dmm_live_display_value(), "1.234") == 0);
    assert(strcmp(dmm_live_display_unit(), "uA") == 0);
    reading(10, "1234", 2, 0, 1, 1, "1.234", "MA");
    assert(strcmp(dmm_live_display_unit(), "mA") == 0);
    reading(12, "0499", 0, 0x10, 0, 1, "499", "UA");
    reading(10, "0123", 5, 0, 0, 1, "-1.23", "A");
    reading(12, "0123", 5, 0, 1, 1, "-1.23", "MA");
    reading(8, "0037", 1, 0, 0, 0x20, "-37", "DEG");
    reading(1, "3478", 9, 0, 0, 2, "-347.8", "V");
    reading(0, "0000", 8, 0, 0, 2, "0.0", "V");
    assert(strcmp(dmm_live_display_unit(), "V") == 0);
    reading(8, "0000", 0, 0, 0, 0x20, "0", "DEG");
    reading(8, "0042", 0, 0, 0, 0x10, "42", "DEG");

    uint8_t frame[9];
    for (uint8_t mode = 0; mode <= 2; ++mode) {
        setup(mode);
        make_frame("1234", 4, 0, 0, 2, frame);
        frame[2] |= 1; // Stock's AUTO AC/DC flag is not a negative sign.
        assert(parse_frame(frame));
        assert(strcmp(dmm_value_text(), "12.34") == 0);
    }

    static const uint8_t commands[] = {
        0x14, 0x0C, 0x0D, 0x0B, 0x0E, 0x0A, 0x13,
        0x12, 0x12, 0x15, 0x10, 0x16, 0x11,
    };
    assert(sizeof(commands) == sizeof(dmm_mode_command));
    assert(memcmp(commands, dmm_mode_command, sizeof(commands)) == 0);
}

static void test_all_numeric_digits(void) {
    static const struct {
        uint8_t mode, prefix, flags_b, flags_c;
        const char *unit;
    } kinds[] = {
        {0, 0, 0, 2, "V"}, {1, 0, 0, 2, "V"}, {2, 0, 1, 2, "MV"},
        {3, 0x40, 0x20, 0, "KOHM"}, {4, 0, 0, 2, "V"},
        {5, 0x20, 0x10, 0, "NF"}, {8, 0, 0, 0x20, "DEG"},
        {9, 0, 0, 1, "A"}, {10, 0, 1, 1, "MA"},
        {11, 0x10, 0, 1, "UA"}, {12, 0, 0, 1, "A"},
    };
    for (unsigned kind = 0; kind < sizeof(kinds) / sizeof(kinds[0]); ++kind) {
        setup(kinds[kind].mode);
        for (unsigned value = 0; value <= 9999; ++value) {
            char digits[5];
            snprintf(digits, sizeof(digits), "%04u", value);
            for (unsigned point = 0; point <= 3; ++point) {
                int32_t factor = point == 1 ? 10 : point == 2 ? 100 : point == 3 ? 1000 : DMM_VALUE_SCALE;
                for (unsigned negative = 0; negative <= 1; ++negative) {
                    uint8_t frame[9];
                    make_frame(digits, (point ? 1u << point : 0) | negative,
                               kinds[kind].prefix, kinds[kind].flags_b, kinds[kind].flags_c, frame);
                    parse_frame(frame);
                    assert(dmm_has_reading() && dmm_value_is_numeric());
                    assert(dmm_value_fixed_units() == (negative ? -(int32_t)value : (int32_t)value) * factor);
                    assert(strcmp(dmm_unit_text(), kinds[kind].unit) == 0);
                }
            }
        }
    }
}

static void test_status_and_rejected_frames(void) {
    reading(0, "AUTO", 0, 0, 0, 2, "AUTO", "V");
    assert(strcmp(dmm_live_display_unit(), "") == 0);
    for (unsigned point = 0; point <= 3; ++point) {
        reading(3, "00L0", point ? 1u << point : 0, 0, 0x24, 0, "OPEN", "MOHM");
        assert(!dmm_value_is_numeric());
        assert(strcmp(dmm_live_display_unit(), "") == 0);
        reading(4, "00L0", point ? 1u << point : 0, 0, 0, 2, "OPEN", "V");
        assert(!dmm_diode_continuity_active());
    }
    reading(6, "L1UE", 0, 0, 0, 0, "L1UE", "");
    assert(!dmm_live_wire_active());
    reading(6, "00L0", 0, 0, 0, 0, "00L0", "");
    assert(dmm_live_wire_active());
    reading(6, "L1UE", 0, 0, 0, 2, "L1UE", "V");
    assert(!dmm_live_wire_active());
    reading(6, "00L0", 0, 0, 0, 2, "00L0", "V");
    assert(dmm_live_wire_active());
    reading(6, "0000", 0, 0, 0, 0, "L1UE", "");
    assert(!dmm_live_wire_active());
    reading(8, "0037", 0, 0, 0, 0x20, "37", "DEG");
    uint8_t frame[9];
    make_frame("00L0", 0, 0, 0, 0x20, frame);
    assert(!parse_frame(frame));
    assert(strcmp(dmm_value_text(), "37") == 0);

    setup(3);
    make_frame("L1UE", 0, 0, 0, 0, frame);
    assert(!parse_frame(frame) && dmm_baud_locked && !dmm_has_reading());
    dmm_baud_locked = 0;
    make_frame("1234", 2, 0, 0, 2, frame);
    assert(!parse_frame(frame) && dmm_baud_locked); // Do not relabel stale volts as ohms.
    setup(8);
    make_frame("00L0", 0, 0, 0, 0x20, frame);
    assert(!parse_frame(frame) && dmm_baud_locked && !dmm_has_reading());
    setup(5);
    make_frame("1234", 2, 0, 0, 2, frame);
    assert(!parse_frame(frame) && dmm_baud_locked && !dmm_has_reading());
    dmm_started = dmm_powered = 1;
    dmm_settle_ms = dmm_retry_ms = 0;
    uint8_t baud = dmm_baud_index;
    dmm_tick(3000);
    assert(dmm_baud_index == baud && dmm_retry_ms == 0);
    dmm_baud_locked = 0;
    dmm_tick(37);
    dmm_tick(DMM_BAUD_RETRY_MS - 38u);
    assert(dmm_baud_index == baud && dmm_retry_ms == DMM_BAUD_RETRY_MS - 1u);
    dmm_started = dmm_powered = 0;
    setup(1);
    make_frame("1234", 2, 0, 0, 2, frame);
    frame[2] = 0x20;
    frame[3] &= 0xF0;
    assert(!parse_frame(frame) && !dmm_baud_locked);
    make_frame("1234", 6, 0, 0, 2, frame);
    assert(!parse_frame(frame) && !dmm_baud_locked);
    make_frame("1234", 2, 0, 0, 0, frame);
    assert(!parse_frame(frame) && !dmm_baud_locked);
}

static void test_relative_precision(void) {
    setup(12);
    dmm_valid = dmm_numeric_valid = 1;
    strcpy(dmm_unit, "MA");
    strcpy(dmm_value, "0.0001");
    assert(parse_fixed_units(dmm_value, &dmm_value_fixed));
    dmm_toggle_relative();
    assert(dmm_rel_active && strcmp(dmm_display_value(), "0.0000") == 0);
    strcpy(dmm_value, "0.0002");
    assert(parse_fixed_units(dmm_value, &dmm_value_fixed));
    assert(strcmp(dmm_display_value(), "0.0001") == 0);
    assert(strcmp(dmm_rel_ref_value, "0.0001") == 0);
    strcpy(dmm_value, "-0.0001");
    assert(parse_fixed_units(dmm_value, &dmm_value_fixed));
    assert(strcmp(dmm_display_value(), "-0.0002") == 0);
    strcpy(dmm_unit, "UA");
    assert(strcmp(dmm_display_value(), "RANGE") == 0);
    format_signed_fixed(-99999999, dmm_rel_value);
    assert(strcmp(dmm_rel_value, "-9999.9999") == 0);
    assert(parse_fixed_units("0.00015", &dmm_value_fixed) && dmm_value_fixed == 2);
    assert(parse_fixed_units("0.99995", &dmm_value_fixed) && dmm_value_fixed == DMM_VALUE_SCALE);
    assert(parse_fixed_units("-1.2345", &dmm_value_fixed));
    assert(dmm_value_milli_units() == -1235);
}

static void test_synthetic_readings(void) {
    for (uint8_t mode = 0; mode < sizeof(dmm_mode_command); ++mode) {
        setup(mode);
        dmm_apply_missing_uart_fallback();
        assert(dmm_has_reading() && !dmm_reading_is_real());
        assert(!dmm_diode_continuity_active() && !dmm_live_wire_active());
        assert(!dmm_baud_locked);
    }
    for (uint8_t mode = DMM_MODE_AC_LO_CURR; mode <= DMM_MODE_DC_LO_CURR; ++mode) {
        setup(mode);
        dmm_apply_missing_uart_fallback();
        assert(strcmp(dmm_live_display_value(), "0.000") == 0);
    }
    setup(0);
    dmm_apply_missing_uart_fallback();
    assert(strcmp(dmm_live_display_value(), "AUTO") == 0);
    assert(strcmp(dmm_live_display_unit(), "") == 0);
}

static void test_diode_thresholds(void) {
    reading(4, "0010", 8, 0x40, 0x20, 0, "1.0", "KOHM");
    assert(!dmm_diode_continuity_active());
    reading(4, "0050", 2, 0x40, 0x20, 0, "0.050", "KOHM");
    assert(dmm_diode_continuity_active());
    reading(4, "0051", 2, 0x40, 0x20, 0, "0.051", "KOHM");
    assert(!dmm_diode_continuity_active());
    reading(4, "0001", 2, 0, 0x24, 0, "0.001", "MOHM");
    assert(!dmm_diode_continuity_active());
    reading(4, "5000", 4, 0, 1, 2, "50.00", "MV");
    assert(dmm_diode_continuity_active());
    reading(4, "0200", 2, 0, 0, 2, "0.200", "V");
    assert(!dmm_diode_continuity_active());
    reading(4, "0200", 3, 0, 0, 2, "-0.200", "V");
    assert(!dmm_diode_continuity_active());
    reading(4, "0050", 3, 0, 0, 2, "-0.050", "V");
    assert(dmm_diode_continuity_active());
    dmm_synthetic_valid = 1;
    assert(!dmm_diode_continuity_active());
}

static void receive(const uint8_t frame[9], unsigned count) {
    for (unsigned i = 0; i < count; ++i) dmm_rx_event(USART_STS_RXNE, frame[i]);
}

static void test_packet_boundaries(void) {
    uint8_t frame[9];
    setup(1);
    make_frame("1234", 8, 0, 0, 2, frame);
    for (unsigned cut = 1; cut < 9; ++cut) {
        rx_pos = rx_ready = 0;
        receive(frame, cut);
        assert(!rx_ready);
        dmm_rx_event(USART_STS_IDLE, 0);
        assert(rx_pos == 0);
        receive(frame, 9);
        assert(rx_ready && memcmp((const void *)rx_pending, frame, 9) == 0);
        dmm_rx_event(USART_STS_IDLE, 0);
        assert(rx_ready && rx_pos == 0);
    }
    static const uint32_t errors[] = {USART_STS_FE, USART_STS_NE, USART_STS_ORE};
    for (unsigned i = 0; i < sizeof(errors) / sizeof(errors[0]); ++i) {
        rx_pos = rx_ready = 0;
        receive(frame, 4);
        dmm_rx_event(errors[i] | USART_STS_RXNE, frame[4]);
        assert(rx_pos == 0 && !rx_ready);
        receive(frame, 9);
        assert(rx_ready && memcmp((const void *)rx_pending, frame, 9) == 0);
    }
    rx_pos = rx_ready = 0;
    receive(frame, 4);
    dmm_rx_event(USART_STS_IDLE | USART_STS_RXNE, frame[0]);
    assert(rx_pos == 1);
    receive(frame + 1, 8);
    assert(rx_ready && memcmp((const void *)rx_pending, frame, 9) == 0);
}

// Case carries the meaning in SI prefixes, so the screen must not shout the
// units: "MV" reads as megavolt, "US" is not a unit at all, and "MOHM" was
// indistinguishable from a milliohm. The USB protocol keeps its own upper
// case spelling, which is why only the display text is translated.
static void test_display_units_are_si(void) {
    assert(strcmp(dmm_unit_si_text("MV"), "mV") == 0);
    assert(strcmp(dmm_unit_si_text("MA"), "mA") == 0);
    assert(strcmp(dmm_unit_si_text("UA"), "uA") == 0);
    assert(strcmp(dmm_unit_si_text("NF"), "nF") == 0);
    assert(strcmp(dmm_unit_si_text("UF"), "uF") == 0);
    assert(strcmp(dmm_unit_si_text("MF"), "mF") == 0);

    // milli and mega must no longer collide.
    assert(strcmp(dmm_unit_si_text("OHM"), "Ohm") == 0);
    assert(strcmp(dmm_unit_si_text("KOHM"), "kOhm") == 0);
    assert(strcmp(dmm_unit_si_text("MOHM"), "MOhm") == 0);
    assert(strcmp(dmm_unit_si_text("KOHM"), dmm_unit_si_text("MOHM")) != 0);

    // Unambiguous units pass through, and a null never crashes the display.
    assert(strcmp(dmm_unit_si_text("V"), "V") == 0);
    assert(strcmp(dmm_unit_si_text("A"), "A") == 0);
    // Temperature is shown as a degree sign plus the scale; the font carries
    // the degree sign on '~', which is why the unit is spelled that way.
    // The chip sends "DEG" for both scales -- the flag is what tells them
    // apart, so reading it wrong would label a Fahrenheit value as Celsius.
    dmm_unit_fahrenheit = 0;
    assert(strcmp(dmm_unit_si_text("DEG"), "~C") == 0);
    dmm_unit_fahrenheit = 1;
    assert(strcmp(dmm_unit_si_text("DEG"), "~F") == 0);
    dmm_unit_fahrenheit = 0;
    assert(strcmp(dmm_unit_si_text(NULL), "") == 0);

    // Every character these units are made of must have a glyph of its own.
    // font5x7_get() falls back to a blank for an unknown character, so a
    // missing glyph would quietly erase part of the unit rather than fail
    // loudly -- and that blank is exactly what the SI spelling buys back.
    static const char *const kUnits[] = {
        "MV", "MA", "UA", "NF", "UF", "MF", "OHM", "KOHM", "MOHM", "DEG",
    };
    const uint8_t *blank = font5x7_get(1);   // 1 has no glyph: the blank one
    for (unsigned scale = 0; scale < 2u; ++scale) {
        dmm_unit_fahrenheit = (uint8_t)scale;
        for (unsigned u = 0; u < sizeof(kUnits) / sizeof(kUnits[0]); ++u) {
            for (const char *p = dmm_unit_si_text(kUnits[u]); *p; ++p) {
                assert(font5x7_get(*p) != blank);
            }
        }
    }
    dmm_unit_fahrenheit = 0;
}

static void test_temperature_scale_changes_only_with_accepted_reading(void) {
    uint8_t frame[9];
    reading(8, "0042", 0, 0, 0, 0x10, "42", "DEG");
    assert(dmm_unit_is_fahrenheit());

    make_frame("0042", 0, 0, 0, 0x02, frame);
    assert(!parse_frame(frame));
    assert(dmm_unit_is_fahrenheit());

    make_frame("0042", 0, 0, 0, 0x20, frame);
    assert(parse_frame(frame));
    assert(!dmm_unit_is_fahrenheit());
    assert(strcmp(dmm_unit_text(), "DEG") == 0);
}

static void test_dmm_group_selection(void) {
    setup(DMM_MODE_AUTO);
    ui.overlay = UI_OVERLAY_NONE;
    dmm_step_group(DMM_GROUP_TEST, 1);
    assert(ui.dmm_mode == DMM_MODE_DIODE);
    dmm_step_group(DMM_GROUP_TEST, 1);
    assert(ui.dmm_mode == DMM_MODE_CAP);
    dmm_step_group(DMM_GROUP_SENSE, 1);
    assert(ui.dmm_mode == DMM_MODE_TEMP);
    dmm_step_group(DMM_GROUP_SENSE, 1);
    assert(ui.dmm_mode == DMM_MODE_TEMP_F && ui_settings.dmm_mode == DMM_MODE_TEMP);
    dmm_step_group(DMM_GROUP_SENSE, 1);
    assert(ui.dmm_mode == DMM_MODE_LIVE);
    dmm_step_group(DMM_GROUP_SENSE, 1);
    assert(ui.dmm_mode == DMM_MODE_TEMP);
    dmm_step_group(DMM_GROUP_TEST, 1);
    assert(ui.dmm_mode == DMM_MODE_CAP);
    dmm_step_group(DMM_GROUP_TEST, -1);
    assert(ui.dmm_mode == DMM_MODE_DIODE);
    dmm_step_group(DMM_GROUP_CURRENT, 1);
    assert(ui.dmm_mode == DMM_MODE_DC_HI_CURR);
    assert(dmm_mode_command[ui_settings.dmm_mode] == 0x10);
    dmm_step_group(DMM_GROUP_CURRENT, 1);
    assert(ui.dmm_mode == DMM_MODE_DC_LO_CURR);
    assert(dmm_mode_command[ui_settings.dmm_mode] == 0x11);
    dmm_step_group(DMM_GROUP_CURRENT, 1);
    assert(ui.dmm_mode == DMM_MODE_AC_HI_CURR);
    assert(dmm_mode_command[ui_settings.dmm_mode] == 0x15);
    dmm_step_all_modes(1);
    assert(ui.dmm_mode == DMM_MODE_AC_LO_CURR);
    assert(dmm_mode_command[ui_settings.dmm_mode] == 0x16);
    dmm_step_all_modes(1);
    assert(ui.dmm_mode == DMM_MODE_DCV);
    dmm_step_all_modes(-1);
    assert(ui.dmm_mode == DMM_MODE_AC_LO_CURR);
    dmm_apply_selected_mode(DMM_MODE_AUTO);
    dmm_step_group(DMM_GROUP_CURRENT, 1);
    assert(ui.dmm_mode == DMM_MODE_DC_HI_CURR);
    assert(dmm_sanitize_mode(DMM_MODE_CONT) == DMM_MODE_DIODE);
    dmm_apply_selected_mode(dmm_sanitize_mode(DMM_MODE_CONT));
    assert(ui.dmm_mode == DMM_MODE_DIODE && ui_settings.dmm_mode == DMM_MODE_DIODE);
}

static void test_selected_temperature_scale(void) {
    uint8_t frame[9];
    reading(DMM_MODE_TEMP, "0238", 8, 0, 0, 0x20, "23.8", "DEG");
    ui.overlay = UI_OVERLAY_NONE;
    dmm_hold_active = 1;
    dmm_step_group(DMM_GROUP_SENSE, 1);
    assert(!dmm_hold_active && dmm_stats.run.count == 1);
    assert(!strcmp(dmm_display_value(), "74.8"));
    assert(!strcmp(dmm_display_unit(), "~F"));
    assert(!strcmp(dmm_value_text(), "23.8")); // The decoder retains the wire value.
    assert(!strcmp(dmm_mode_name(), "TEMP"));
    assert(!strcmp(last_usb_mode, "TEMPF"));
    assert(!strcmp(last_usb_value, "74.8"));
    assert(!strcmp(last_usb_unit, "DEGF") && last_usb_valid);
    dmm_toggle_relative();
    make_frame("0248", 8, 0, 0, 0x20, frame);
    assert(parse_frame(frame));
    assert(!strcmp(dmm_display_value(), "1.8000"));
    dmm_step_group(DMM_GROUP_SENSE, -1);
    assert(!dmm_rel_active && !strcmp(dmm_display_value(), "24.8"));
    assert(!strcmp(last_usb_mode, "TEMP") && !strcmp(last_usb_unit, "DEGC"));
    make_frame("0077", 0, 0, 0, 0x10, frame);
    assert(parse_frame(frame));
    assert(!strcmp(dmm_display_value(), "25")); // Do not apply C->F twice.
    dmm_step_group(DMM_GROUP_SENSE, 1);
    assert(!strcmp(dmm_display_value(), "77"));
    make_frame("0040", 1, 0, 0, 0x20, frame);
    assert(parse_frame(frame));
    assert(!strcmp(dmm_display_value(), "-40"));
    make_frame("0018", 1, 0, 0, 0x20, frame);
    assert(parse_frame(frame));
    assert(!strcmp(dmm_display_value(), "0")); // -0.4 F rounds to zero.
}

static void test_usb_telemetry_waits_for_real_frames(void) {
    uint8_t frame[9];
    setup(DMM_MODE_LIVE);
    dmm_apply_missing_uart_fallback();
    assert(!strcmp(dmm_value_text(), "L1UE"));
    ui_dmm_send_usb_telemetry();
    assert(!strcmp(last_usb_mode, "LIVE") && !last_usb_value[0] && !last_usb_valid);

    // The first true IDLE frame is unchanged in text but must notify CDC.
    make_frame("L1UE", 0, 0, 0, 0, frame);
    assert(parse_frame(frame));
    ui_dmm_send_usb_telemetry();
    assert(!strcmp(last_usb_value, "IDLE") && last_usb_valid);
    assert(parse_frame(frame) == DMM_FRAME_REPEAT);

    make_frame("00L0", 0, 0, 0, 0, frame);
    assert(parse_frame(frame));
    dmm_live_wire_alert = 0;
    ui_dmm_send_usb_telemetry();
    assert(!strcmp(last_usb_value, "LIVE") && last_usb_valid);

    setup(DMM_MODE_TEMP);
    ui.dmm_mode = DMM_MODE_TEMP_F;
    dmm_apply_missing_uart_fallback();
    ui_dmm_send_usb_telemetry();
    assert(!strcmp(last_usb_mode, "TEMPF") && !last_usb_value[0] && !last_usb_valid);
    make_frame("0000", 0, 0, 0, 0x20, frame);
    assert(parse_frame(frame));
    ui_dmm_send_usb_telemetry();
    assert(!strcmp(last_usb_value, "32") && last_usb_valid);

    // The same holds for every other mode. The placeholder left by a mode
    // change (0.000 V, OPEN MOHM, ...) is not a measurement: no value, no
    // unit and HOLD until a real frame is decoded, so a meter that never
    // answers is never reported as OK.
    static const uint8_t placeholder_modes[] = {
        DMM_MODE_AUTO, DMM_MODE_DCV, DMM_MODE_ACV, DMM_MODE_RES, DMM_MODE_DIODE,
        DMM_MODE_CAP, DMM_MODE_AC_HI_CURR, DMM_MODE_DC_HI_CURR,
        DMM_MODE_AC_LO_CURR, DMM_MODE_DC_LO_CURR,
    };
    for (unsigned i = 0; i < sizeof(placeholder_modes); ++i) {
        setup(placeholder_modes[i]);
        dmm_apply_missing_uart_fallback();
        assert(dmm_has_reading() && !dmm_reading_is_real());
        last_usb_valid = 1;
        ui_dmm_send_usb_telemetry();
        assert(!strcmp(last_usb_mode, dmm_mode_name()));
        assert(!last_usb_value[0] && !last_usb_unit[0] && !last_usb_valid);
    }
    setup(DMM_MODE_RES);
    dmm_apply_missing_uart_fallback();
    assert(!strcmp(dmm_value_text(), "OPEN") && !strcmp(dmm_unit_text(), "MOHM"));
    ui_dmm_send_usb_telemetry();
    assert(!last_usb_value[0] && !last_usb_valid);
    make_frame("00L0", 0, 0, 0x24, 0, frame);
    assert(parse_frame(frame));
    ui_dmm_send_usb_telemetry();
    assert(!strcmp(last_usb_mode, "RES") && !strcmp(last_usb_value, "OPEN") &&
           !strcmp(last_usb_unit, "MOHM") && last_usb_valid);

    setup(DMM_MODE_DCV);
    dmm_apply_missing_uart_fallback();
    ui_dmm_send_usb_telemetry();
    assert(!last_usb_value[0] && !last_usb_valid);
    make_frame("1234", 8, 0, 0, 2, frame);
    assert(parse_frame(frame));
    ui_dmm_send_usb_telemetry();
    assert(!strcmp(last_usb_mode, "DCV") && !strcmp(last_usb_value, "123.4") &&
           !strcmp(last_usb_unit, "V") && last_usb_valid);
}

// The scope ranges have the multimeter's problem and the same cure: one
// spelling for the host, which has parsed "500M" since before any of this,
// and one for the eye, which reads "500M" as five hundred megavolts.
// What draw_scope_channel_range() ends up occupying: the whole label at
// scale 2 when it fits, otherwise the number at scale 2 and the unit at
// scale 1 beside it.
static unsigned range_field_width(const char *value, const char *unit) {
    unsigned number = (4u + (unsigned)strlen(value)) * 12u;
    unsigned full = number + (unsigned)strlen(unit) * 12u;

    return full <= SCOPE_RANGE_FIELD_W ? full : number + (unsigned)strlen(unit) * 6u;
}

static void test_scope_ranges_are_readable(void) {
    const uint8_t *blank = font5x7_get(1);
    unsigned count = sizeof(scope_vdivs_short) / sizeof(scope_vdivs_short[0]);

    assert(count == SCOPE_VDIV_COUNT);
    assert(sizeof(scope_vdiv_value) / sizeof(scope_vdiv_value[0]) == count);
    assert(sizeof(scope_vdiv_unit) / sizeof(scope_vdiv_unit[0]) == count);
    assert(sizeof(scope_vdiv_x10_value) / sizeof(scope_vdiv_x10_value[0]) == count);
    assert(sizeof(scope_vdiv_x10_unit) / sizeof(scope_vdiv_x10_unit[0]) == count);

    for (unsigned i = 0; i < count; ++i) {
        const char *parts[] = {
            scope_vdiv_value[i], scope_vdiv_unit[i],
            scope_vdiv_x10_value[i], scope_vdiv_x10_unit[i],
        };
        for (unsigned p = 0; p < 4u; ++p) {
            for (const char *c = parts[p]; *c; ++c) {
                assert(font5x7_get(*c) != blank);
            }
        }
        // The bottom bar gives each channel SCOPE_RANGE_FIELD_W pixels
        // and the timebase starts immediately after, so a range that
        // overflows does not wrap -- it writes over the field beside it.
        // The bar draws the unit at full size when the pair fits and at
        // half size otherwise, so the narrower of the two has to fit.
        assert(range_field_width(scope_vdiv_value[i], scope_vdiv_unit[i]) <=
               SCOPE_RANGE_FIELD_W);
        assert(range_field_width(scope_vdiv_x10_value[i], scope_vdiv_x10_unit[i]) <=
               SCOPE_RANGE_FIELD_W);
    }

    // The version string is shown as written, lower case v and all.
    for (const char *c = FIRMWARE_VERSION_TEXT; *c; ++c) {
        assert(font5x7_get(*c) != blank);
    }
    assert(font5x7_get('v') != font5x7_get('V'));
}

static void test_initial_uart_baud(void) {
    cfg = 0xc43fa40au; // Legacy: 8 MHz / 2 * 48, APB1 / 2.
    assert(dmm_compute_brr() == 10000u); // 96 MHz / 9600, not 192 MHz / 9600.
    dmm_baud_index = 0;
    dmm_detected_brr = dmm_compute_brr();
    assert(dmm_current_brr() == 10000u);
    cfg = 8u | (1u << 16) | (13u << 18) | (1u << 29) | (4u << 8); // 240 MHz, APB1 /2
    assert(dmm_compute_brr() == 12500u);
    cfg |= (1u << 17) | (7u << 11); // HEXT divider enabled; APB2 irrelevant to USART3
    misc3 = 1u << 12; // HEXT /3, APB1 = 40 MHz
    assert(dmm_compute_brr() == 4167u);
    cfg = misc3 = 0;
}

// A reading the meter IC stopped confirming must not stay on screen as if it
// were live: 0.000 V from before the probe touched a live wire is dangerous.
// Main-loop passes of 20 ms, as on the device.
static void advance_ms(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 20u) {
        dmm_tick(20u);
    }
}

static void test_reading_goes_stale_without_frames(void) {
    uint8_t frame[9];

    setup(1);
    make_frame("1234", 2, 0, 0, 2, frame);
    assert(parse_frame(frame) && dmm_has_reading());
    dmm_started = dmm_powered = 1;
    dmm_settle_ms = 0;
    dmm_tick(5000u); // one stalled main-loop pass (screenshot, staging) is not silence
    assert(dmm_has_reading());
    assert(parse_frame(frame) || dmm_has_reading()); // an unchanged frame still confirms it
    advance_ms(DMM_STALE_MS - 20u);
    assert(dmm_has_reading());
    assert(parse_frame(frame) || dmm_has_reading());
    advance_ms(DMM_STALE_MS - 20u);
    assert(dmm_has_reading());
    advance_ms(20u);
    assert(!dmm_has_reading() && !dmm_value_is_numeric());
    assert(dmm_baud_locked); // the UART clock was right; only the reading is old
    assert(parse_frame(frame) && dmm_has_reading());
    dmm_started = dmm_powered = 0;
}

// AVG used to stop following once |delta| < count: 100 x 1.000 V then
// 300 x 1.050 V showed about 1.025 V instead of 1.0375 V.
static void test_average_follows_readings(void) {
    uint8_t low[9], high[9];

    setup(1);
    dmm_stats_reset();
    make_frame("1000", 2, 0, 0, 2, low);
    make_frame("1050", 2, 0, 0, 2, high);
    dmm_powered = 1;
    dmm_settle_ms = 0;
    unsigned changed = 0;
    for (unsigned i = 0; i < 400u; ++i) {
        const uint8_t *frame = i < 100u ? low : high;
        for (unsigned j = 0; j < 9u; ++j) rx_byte(frame[j]);
        dmm_frame_result_t result = dmm_poll();
        assert(result != DMM_FRAME_NONE && dmm_poll() == DMM_FRAME_NONE);
        changed += result == DMM_FRAME_CHANGED;
        uint8_t dirty = dmm_accumulate_reading(result == DMM_FRAME_CHANGED);
        if (i > 0 && i < 100u) assert(!dirty);
    }
    assert(changed == 2u);
    assert(!strcmp(dmm_display_value(), "1.050"));
    assert(dmm_stats.valid && dmm_stats.run.count == 400u);
    assert(dmm_running_mean(&dmm_stats.run) == 1038); // 1.0375 V, rounded half up
    assert(dmm_stats.run.min == 1000 && dmm_stats.run.max == 1050);
}

static void set_reading(const char *value) {
    strcpy(dmm_value, value);
    assert(parse_fixed_units(dmm_value, &dmm_value_fixed));
}

// HOLD freezes what is on screen. In REL that is the difference; holding the
// absolute value under a "REL" tag showed 1.050 where +0.050 had been.
static void test_hold_keeps_relative_value(void) {
    char shown[12];

    setup(1);
    dmm_valid = dmm_numeric_valid = 1;
    strcpy(dmm_unit, "V");
    set_reading("1.000");
    dmm_toggle_relative();
    set_reading("1.050");
    strcpy(shown, dmm_display_value());
    assert(!strcmp(shown, "0.0500"));
    dmm_toggle_hold();
    assert(dmm_hold_active && dmm_rel_active);
    set_reading("2.000");
    assert(!strcmp(dmm_display_value(), shown));
    dmm_toggle_relative(); // the held value belongs to REL, so both end
    assert(!dmm_rel_active && !dmm_hold_active);
    assert(!strcmp(dmm_display_value(), "2.000"));
}

// HOLD freezes MIN/AVG/MAX with the reading instead of wiping them, and they
// carry on afterwards; only a mode or REL change starts them afresh.
static void test_hold_freezes_statistics(void) {
    uint8_t frame[9];

    setup(1);
    dmm_stats_reset();
    make_frame("1000", 2, 0, 0, 2, frame);
    for (unsigned i = 0; i < 5u; ++i) {
        (void)parse_frame(frame);
        dmm_stats_update();
    }
    dmm_toggle_hold();
    assert(dmm_hold_active && dmm_stats.valid && dmm_stats.run.count == 5u);
    make_frame("2000", 2, 0, 0, 2, frame);
    (void)parse_frame(frame);
    dmm_stats_update();
    assert(dmm_stats.run.count == 5u && dmm_stats.run.max == 1000);
    dmm_toggle_hold();
    assert(!dmm_hold_active && dmm_stats.valid && dmm_stats.run.count == 5u);
    dmm_stats_update();
    assert(dmm_stats.run.count == 6u && dmm_stats.run.max == 2000);
}

// AUTO says what the meter detected, named from the unit in the frame.
// Bit 0 of frame[2] distinguishes AC (1) from DC (0) for voltage readings.
static void test_auto_title(void) {
    static const char *const dc_voltage = "DC Voltage";
    static const char *const ac_voltage = "AC Voltage";
    uint8_t frame[9];

    assert(!strcmp(dmm_auto_title("MV", "12.3", 0), dc_voltage));
    assert(!strcmp(dmm_auto_title("V", "230.4", 1), ac_voltage));
    assert(!strcmp(dmm_auto_title("MOHM", "OPEN", 0), "Resistance"));
    assert(!strcmp(dmm_auto_title("UF", "4.70", 0), "Capacitance"));
    assert(!strcmp(dmm_auto_title("MA", "1.23", 0), "Current"));
    assert(!strcmp(dmm_auto_title("DEG", "23", 0), "Temperature"));
    assert(!strcmp(dmm_auto_title("V", "AUTO", 1), "Auto Detect"));
    assert(!strcmp(dmm_auto_title("", "12", 0), "Auto Detect"));

    setup(DMM_MODE_AUTO);
    assert(!strcmp(dmm_card_title(), "Auto Detect"));
    reading(0, "0507", 4, 0, 0, 2, "5.07", "V");
    assert(!dmm_reading_is_ac());
    assert(!strcmp(dmm_card_title(), dc_voltage));
    dmm_stats_reset();
    dmm_stats_update();
    dmm_stats_update();
    assert(dmm_stats.run.count == 2);
    dmm_toggle_hold();
    assert(dmm_hold_active);
    // Same numeric reading with frame[2] bit 0 set must report AC and mark changed.
    make_frame("0507", 4, 0, 0, 2, frame);
    frame[2] |= 0x01u;
    assert(parse_frame(frame) == DMM_FRAME_CHANGED);
    assert(dmm_reading_is_ac());
    assert(!strcmp(dmm_card_title(), dc_voltage));
    dmm_toggle_hold();
    assert(!strcmp(dmm_card_title(), ac_voltage));
    dmm_stats_update();
    assert(dmm_stats.run.count == 1);
    reading(0, "1204", 2, 0x40, 0x20, 0, "1.204", "KOHM");
    assert(!strcmp(dmm_card_title(), "Resistance"));
    make_frame("1204", 2, 0x40, 0x20, 0, frame);
    frame[2] |= 0x01u;
    assert(parse_frame(frame) == DMM_FRAME_REPEAT && !dmm_reading_is_ac());
    reading(1, "0507", 4, 0, 0, 2, "5.07", "V");
    assert(!strcmp(dmm_card_title(), "DC Voltage"));
}

static void test_format_millivolts(void) {
    char text[8];

    format_millivolts(3950u, text);
    assert(!strcmp(text, "3.95 V"));
    format_millivolts(4005u, text);
    assert(!strcmp(text, "4.00 V"));
    format_millivolts(4209u, text);
    assert(!strcmp(text, "4.20 V"));
    format_millivolts(12340u, text);
    assert(!strcmp(text, "12.34 V"));
    format_millivolts(0u, text);
    assert(!strcmp(text, "0.00 V"));
}

static void test_ch1_resets_statistics(void) {
    uint8_t zero[9], high[9];

    setup(1);
    dmm_stats_reset();
    make_frame("0000", 2, 0, 0, 2, zero);
    make_frame("1200", 2, 0, 0, 2, high);

    (void)parse_frame(zero);
    dmm_stats_update();
    (void)parse_frame(high);
    dmm_stats_update();
    assert(dmm_stats.valid && dmm_stats.run.count == 2u);
    assert(dmm_stats.run.min == 0 && dmm_stats.run.max == 1200);

    dmm_reset_statistics();
    assert(dmm_stats.valid && dmm_stats.run.count == 1u);
    assert(dmm_stats.run.min == 1200 && dmm_stats.run.max == 1200);
    assert(dmm_running_mean(&dmm_stats.run) == 1200);

    dmm_toggle_hold();
    dmm_reset_statistics();
    assert(!dmm_stats.valid && dmm_stats.run.count == 0u);

    setup(DMM_MODE_DC_LO_CURR);
    dmm_apply_missing_uart_fallback();
    assert(dmm_value_is_numeric() && !dmm_reading_is_real());
    dmm_reset_statistics();
    assert(!dmm_stats.valid && dmm_stats.run.count == 0u);

    make_frame("0590", 2, 0, 1, 1, high);
    assert(parse_frame(high) == DMM_FRAME_CHANGED);
    dmm_stats_update();
    assert(dmm_stats.valid && dmm_stats.run.count == 1u);
    assert(dmm_stats.run.min == 5900 && dmm_stats.run.max == 5900);
    assert(dmm_running_mean(&dmm_stats.run) == 5900);
}

static void test_low_current_keeps_meter_decimals(void) {
    reading(DMM_MODE_DC_LO_CURR, "0059", 0, 0x10, 0, 1, "59", "UA");
    assert(strcmp(dmm_display_value(), "59") == 0);
    assert(strcmp(dmm_live_display_unit(), "uA") == 0);

    reading(DMM_MODE_DC_LO_CURR, "0590", 2, 0, 1, 1, "0.590", "MA");
    assert(strcmp(dmm_display_value(), "0.590") == 0);
    assert(strcmp(dmm_live_display_unit(), "mA") == 0);

    reading(DMM_MODE_DC_LO_CURR, "0123", 5, 0, 1, 1, "-1.23", "MA");
    assert(strcmp(dmm_display_value(), "-1.23") == 0);

    reading(DMM_MODE_AC_LO_CURR, "0590", 8, 0, 1, 1, "59.0", "MA");
    assert(strcmp(dmm_display_value(), "59.0") == 0);
}

int main(void) {
    test_format_millivolts();
    test_ch1_resets_statistics();
    test_low_current_keeps_meter_decimals();
    test_hold_freezes_statistics();
    test_hold_keeps_relative_value();
    test_average_follows_readings();
    test_reading_goes_stale_without_frames();
    test_initial_uart_baud();
    test_stock_decoding();
    test_auto_title();
    test_display_units_are_si();
    test_temperature_scale_changes_only_with_accepted_reading();
    test_dmm_group_selection();
    test_selected_temperature_scale();
    test_usb_telemetry_waits_for_real_frames();
    test_scope_ranges_are_readable();
    test_all_numeric_digits();
    test_status_and_rejected_frames();
    test_relative_precision();
    test_synthetic_readings();
    test_diode_thresholds();
    test_packet_boundaries();
    assert(strcmp(settings_value_text(SETTINGS_ROW_COUNT - 1u, NULL), EXPECTED_FW_VERSION) == 0);
    puts("DMM decoding, display, REL, continuity and UART framing tests passed");
    return 0;
}
