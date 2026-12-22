// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// WS2812 NeoPixel status LED driver with smooth transitions
// Provides ArduPilot-style status indication patterns:
// - Solid colors for states
// - Breathing/pulsing for activity
// - Blinking for warnings/errors
// - Smooth color transitions via HSV

#ifndef ROCKETCHIP_WS2812_STATUS_H
#define ROCKETCHIP_WS2812_STATUS_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/pio.h"

// ============================================================================
// Types
// ============================================================================

typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} ws2812_rgb_t;

typedef enum {
    WS2812_MODE_OFF,        // LED off
    WS2812_MODE_SOLID,      // Solid color
    WS2812_MODE_BREATHE,    // Smooth brightness pulsing
    WS2812_MODE_BLINK,      // On/off blinking
    WS2812_MODE_BLINK_FAST, // Fast blinking (error indication)
    WS2812_MODE_RAINBOW,    // Smooth rainbow cycle
    WS2812_MODE_ALTERNATE,  // Two-color alternation (Stage L — beacon overlay)
    WS2812_MODE_DOUBLE_FLASH, // Two short pulses + long pause (Stage L — pre-arm fail)
    WS2812_MODE_PIXELS,       // Per-pixel buffer. ws2812_update does not overwrite it.
} ws2812_mode_t;

// ============================================================================
// Initialization
// ============================================================================

// num_leds 0: no-op false. Above 8 (pixels[] capacity): clamp.
// `pio` is overwritten by pio_claim_free_sm_and_add_program_for_gpio_range
// (SDK picks the block).
bool ws2812_status_init(PIO pio, uint pin, uint8_t num_leds = 1);

void ws2812_status_deinit(void);

// ============================================================================
// Color Setting
// ============================================================================

void ws2812_set_rgb(uint8_t r, uint8_t g, uint8_t b);

void ws2812_set_hsv(float h, float s, float v);

void ws2812_set_hex(uint32_t hex);

void ws2812_off(void);

void ws2812_set_pixel_rgb(uint8_t index, uint8_t r, uint8_t g, uint8_t b);

void ws2812_show(void);

// Lights `lit_pixels` (clamped to 0..numLeds) in uniform `color`, rest off.
// Caller maps link margin and health grade into pixel count and color.
void ws2812_set_signal_bar(uint8_t lit_pixels, ws2812_rgb_t color);

// Smooth KITT/Cylon sweep across the strip at 33 Hz tick cadence.
// elapsed_ms is time since sweep entry; period_ms is one full round-trip.
// kitt_tail=false: symmetric sub-pixel halo; kitt_tail=true: directional phosphor decay tail.
void ws2812_set_sweep_bar(ws2812_rgb_t color, uint32_t elapsed_ms,
                          uint32_t period_ms, bool kitt_tail = false);

// All pixels on `color` when lit, all off when not. Caller toggles.
void ws2812_set_flash_bar(ws2812_rgb_t color, bool lit);

// ============================================================================
// Pattern Modes
// ============================================================================

void ws2812_set_mode(ws2812_mode_t mode, ws2812_rgb_t color);

// 0: keep last period (divide-by-zero guard).
void ws2812_set_breathe_period(uint32_t periodMs);

// 0 on either side: keep last timings.
void ws2812_set_blink_timing(uint32_t onMs, uint32_t offMs);

// Swaps `a` and `b` every halfPeriodMs. No C++ default; 0 remaps in the
// .cpp to kDefaultAlternateHalfMs (250). Full a→b→a period is 2*halfPeriodMs.
void ws2812_set_mode_alternate(ws2812_rgb_t a, ws2812_rgb_t b,
                               uint32_t halfPeriodMs);

void ws2812_set_brightness(uint8_t brightness);

// ============================================================================
// Update (call from task loop)
// ============================================================================

// This handles pattern animations. Call from the main loop.
void ws2812_update(void);

// ============================================================================
// Utility
// ============================================================================

// RGB color
ws2812_rgb_t ws2812_hsv_to_rgb(float h, float s, float v);

// ============================================================================
// Predefined Colors (dimmed for status use)
// ============================================================================

constexpr ws2812_rgb_t kColorOff     = {0x00, 0x00, 0x00};
constexpr ws2812_rgb_t kColorRed     = {0x40, 0x00, 0x00};
constexpr ws2812_rgb_t kColorGreen   = {0x00, 0x40, 0x00};
constexpr ws2812_rgb_t kColorBlue    = {0x00, 0x00, 0x40};
constexpr ws2812_rgb_t kColorYellow  = {0x40, 0x40, 0x00};
constexpr ws2812_rgb_t kColorAmber   = {0x40, 0x18, 0x00};  // MIL-STD-1472 aviation caution amber
constexpr ws2812_rgb_t kColorCyan    = {0x00, 0x40, 0x40};
constexpr ws2812_rgb_t kColorMagenta = {0x40, 0x00, 0x40};
constexpr ws2812_rgb_t kColorOrange  = {0x40, 0x20, 0x00};
constexpr ws2812_rgb_t kColorWhite   = {0x40, 0x40, 0x40};

#endif // ROCKETCHIP_WS2812_STATUS_H
