// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Verifies Fruit Jam board_release_peripheral_reset() drives ESP_CS (GPIO 46)
// output HIGH before releasing shared peripheral RESET (GPIO 22) (R-78).

#include <gtest/gtest.h>

#include "hardware/gpio.h"
#include "host_stub_counters.h"
#include "rocketchip/board_fruit_jam.h"

namespace {

TEST(BoardFruitJamEspCsTest, DrivesEsp32CsHighBeforeReleasingPeripheralReset) {
    host_stub::reset();
    gpio_stub::g_gpio.reset();
    // Simulate RP2350 power-on reset pad state: output latches start low (0).
    gpio_stub::g_gpio.out_high[board::kEsp32CsPin] = false;
    gpio_stub::g_gpio.out_high[board::kPeripheralResetPin] = false;

    board::board_release_peripheral_reset();

    ASSERT_GE(gpio_stub::g_gpio.driven_events.size(), 2U);
    // First driven output event must be ESP_CS (GPIO 46) already latched HIGH
    // (0 ns active-low glitch on the 74AHC1G125 !OE tri-state buffer).
    EXPECT_EQ(gpio_stub::g_gpio.driven_events[0].pin, board::kEsp32CsPin);
    EXPECT_TRUE(gpio_stub::g_gpio.driven_events[0].high);

    // Every ESP_CS event must occur before peripheral RESET (GPIO 22) goes HIGH.
    bool saw_esp_cs_high = false;
    bool saw_reset_high = false;
    for (const auto& ev : gpio_stub::g_gpio.driven_events) {
        if (ev.pin == board::kEsp32CsPin && ev.high) {
            saw_esp_cs_high = true;
        }
        if (ev.pin == board::kPeripheralResetPin && ev.high) {
            EXPECT_TRUE(saw_esp_cs_high);
            saw_reset_high = true;
        }
    }
    EXPECT_TRUE(saw_esp_cs_high);
    EXPECT_TRUE(saw_reset_high);
    EXPECT_TRUE(gpio_stub::g_gpio.dir_out[board::kEsp32CsPin]);
    EXPECT_TRUE(gpio_stub::g_gpio.out_high[board::kEsp32CsPin]);
}

}  // namespace
