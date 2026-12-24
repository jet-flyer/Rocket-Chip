// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Board constants for Adafruit Feather RP2350 HSTX (#6130)
// Onboard: RP2350A, 8 MB flash, 8 MB PSRAM (APS6404L CS GPIO 8),
// STEMMA QT I2C1, WS2812 GPIO 21, LED GPIO 7.
// Expansion (not soldered): RFM95W FeatherWing, UART GPS on GPIO 0/1.
// Store: https://www.adafruit.com/product/6130
// See docs/hardware/BOARD_COMPARISON.md.

#ifndef ROCKETCHIP_BOARD_FEATHER_RP2350_H
#define ROCKETCHIP_BOARD_FEATHER_RP2350_H

#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"

namespace board {

// --- I2C (STEMMA QT / Qwiic) ---
inline constexpr uint8_t kI2cSdaPin       = 2;
inline constexpr uint8_t kI2cSclPin        = 3;
#define BOARD_I2C_INSTANCE i2c1

// --- SPI (radio) ---
inline constexpr uint8_t kSpiMisoPin       = 20;
inline constexpr uint8_t kSpiSckPin        = 22;
inline constexpr uint8_t kSpiMosiPin       = 23;
#define BOARD_SPI_INSTANCE spi0

// --- Radio (expansion / FeatherWing defaults; not onboard LoRa) ---
inline constexpr uint8_t kRadioCsPin       = 10;
inline constexpr uint8_t kRadioRstPin      = 11;
inline constexpr uint8_t kRadioIrqPin      = 6;
// Current path reads the SX1276 IRQ register (DIO0 not required).
inline constexpr bool    kRadioTrustDio0   = false;

// #3231 wing jumpers. FSK plan §7.1 and REV2 D5.
// DIO1 (DCLK) is A0. DIO2 (DATA) is A1. DIO5 stays open.
// Vehicle chip is A2, so E9 applies: use the pad pull-up (plan §7.2).
inline constexpr bool    kRadioDioJumpered = true;
inline constexpr uint8_t kRadioDio1Pin     = 26;
inline constexpr uint8_t kRadioDio2Pin     = 27;

// --- NeoPixel (WS2812) ---
inline constexpr uint     kNeoPixelPin     = 21;
inline constexpr uint8_t  kNeoPixelCount   = 1;
inline constexpr uint8_t  kNeoPixelGpioBase = 0;   // Default PIO gpiobase

// --- Pyro / PIO backup (bench pins on this pack) ---
// GPIO 12 / 13 are HSTX pads D2P / D2N on the back connector only.
// They are not the D12 / D13 header pads (those are GPIO 4 / 7).
inline constexpr uint8_t kPyroDroguePin    = 12;
inline constexpr uint8_t kPyroMainPin      = 13;

// --- Onboard LED ---
inline constexpr uint8_t kLedPin           = 7;
inline constexpr bool    kLedActiveHigh    = true;

inline void board_led_set(bool on) {
    gpio_put(kLedPin, kLedActiveHigh ? on : !on);
}

// --- Shared peripheral RESET ---
// Feather has no shared peripheral RESET line like the Fruit Jam's
// GPIO 22 (ESP32-C6 + DAC). This is a no-op on this board so role-
// agnostic init code can call board::board_release_peripheral_reset()
// unconditionally.
inline void board_release_peripheral_reset() {
    // no-op on Feather
}

// --- PSRAM ---
inline constexpr uint8_t kPsramCsPin       = 8;

// --- UART GPS (expansion / FeatherWing; not an onboard GPS chip) ---
inline constexpr bool    kUartGpsAvailable = true;
inline constexpr uint8_t kUartGpsTxPin     = 0;
inline constexpr uint8_t kUartGpsRxPin     = 1;

// --- Capability flags ---
// Compile-time presence. Call sites branch on these (e.g. kPsramAvailable),
// not on board identity.
inline constexpr bool    kPsramAvailable       = true;   // 8 MB APS6404L
inline constexpr bool    kDvmAvailable         = false;  // HSTX connector present; DVI/DVM not in this firmware
inline constexpr bool    kSdCardAvailable      = false;  // no onboard SD
inline constexpr bool    kI2cStemmaAvailable   = true;   // STEMMA QT on I2C1
#ifdef ROCKETCHIP_DEV_MODE
// STAND-IN (DEV_MODE only): GPIO 12/13 are HSTX back-connector pads, not pyro
// hardware; kept true only on desk builds for bench_sim.py until the dedicated
// pyro-removal / passive-default pass retires stand-in pyro.
inline constexpr bool    kPyroAvailable        = true;
#else
inline constexpr bool    kPyroAvailable        = false;  // no pyro hardware fitted on bare Feather
#endif
inline constexpr bool    kRadioAvailable       = true;   // RFM95W FeatherWing / SPI expansion
inline constexpr bool    kRgbLedAvailable      = false;  // status LED is WS2812
inline constexpr uint8_t kLedRedPin            = 0;      // unused when kRgbLedAvailable is false
inline constexpr uint8_t kLedGreenPin          = 0;
inline constexpr uint8_t kLedBluePin           = 0;
inline constexpr bool    kLedRgbActiveLow      = false;

// ICM-20948 breakout is Z-up; ESKF is NED (Z-down). Sensor feed negates Z
// when this is true so a second mount cannot inherit the convention silently
// (WN-124). Not a full board_rotation matrix.
inline constexpr bool    kImuZUpNed            = true;
// IMU full scale (Council 2026-11-21, plan 3.4): a boost must not clip.
// ICM-20948 accepts 2/4/8/16 g and 250/500/1000/2000 dps (DS-000189).
inline constexpr uint16_t kImuAccelRangeG   = 16U;    // +/- g
inline constexpr uint16_t kImuGyroRangeDps  = 2000U;  // +/- deg/s
// IMU I2C transfer budget (Council 2026-11-21, plan 3.4): a hung IMU or
// AK09916 transfer pays this, not the 50 ms GPS-sized default
// (kI2cMasterDefaultTimeoutUs). icm20948.cpp static_asserts the margin.
inline constexpr uint32_t kImuI2cTimeoutUs  = 2000U;
inline constexpr uint8_t kMcuTempAdcInput      = 4;  // RP2350A die sensor

// --- Board identity ---
inline constexpr const char* kBoardName = "Adafruit Feather RP2350 HSTX";

} // namespace board

#endif // ROCKETCHIP_BOARD_FEATHER_RP2350_H
