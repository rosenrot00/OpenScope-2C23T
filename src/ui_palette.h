#ifndef UI_PALETTE_MODULE_H
#define UI_PALETTE_MODULE_H

#include "display.h"

// Colours of the user interface (RGB565). Constants rather than variables, so
// drawing code outside ui.c can share them without unused-variable warnings.
enum {
    // Legacy palette.
    C_BG = RGB565(2, 4, 8),
    C_TOP = RGB565(8, 14, 22),
    C_GRID = RGB565(26, 36, 48),
    C_TEXT = RGB565(250, 252, 255),
    C_MUTED = RGB565(148, 163, 184),
    C_WARN = RGB565(244, 63, 94),
    C_CH1 = RGB565(250, 204, 21),
    C_CH2 = RGB565(0, 242, 254),
    C_DMM = RGB565(52, 211, 153),
    C_SCOPE = RGB565(56, 189, 248),
    C_GEN = RGB565(192, 132, 252),
    // Modern UI palette (multimeter, menu, settings, scope).
    D_BG = RGB565(11, 14, 19),
    D_CARD = RGB565(21, 26, 34),
    D_TRACK = RGB565(38, 45, 58),
    D_TEXT = RGB565(243, 245, 249),
    D_SUB = RGB565(199, 207, 219),
    D_MUTED = RGB565(138, 148, 166),
    // Unavailable labels and values, leading zeros: 4.0:1 on D_CARD, readable
    // yet clearly below D_MUTED (6.0:1). D_TRACK (1.26:1) is for surfaces only.
    D_DISABLED = RGB565(110, 122, 140),
    D_ACCENT = RGB565(90, 200, 250),
    D_ACCENT_TINT = RGB565(31, 58, 73),
    D_AMBER = RGB565(255, 181, 71),
    D_RED = RGB565(255, 92, 108),
    D_RED_TEXT = RGB565(255, 122, 134),
    D_RED_CARD = RGB565(58, 18, 25),
    D_RED_SUB = RGB565(255, 201, 207),
    D_GREEN = RGB565(52, 211, 153),
    D_GREEN_CARD = RGB565(16, 36, 28),
    D_GREEN_TINT = RGB565(27, 68, 52),
    D_GREEN_SUB = RGB565(185, 233, 211),
    D_GEN = RGB565(167, 139, 250),
    D_SCOPE = RGB565(52, 211, 153),
    D_PLOT = RGB565(14, 18, 25),
    D_PLOT_DOT = RGB565(52, 62, 78),
    D_PLOT_AXIS = RGB565(86, 100, 118),
    // Settings accent and the red tint of warnings.
    D_SETTINGS = RGB565(255, 181, 71),
    D_SETTINGS_TINT = RGB565(66, 48, 20),
    D_RED_TINT = RGB565(74, 24, 32),
};

#endif
