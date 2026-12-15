// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Board constants for Adafruit Fruit Jam (#6200)
// Onboard: RP2350B, 16 MB flash, 8 MB PSRAM, STEMMA QT I2C0, HSTX DVI,
// SD slot, ESP32-C6, buttons, I2S DAC. ESP/SD/I2S/buttons are present
// on the SKU but not wired as RocketChip APIs (not implemented).
// Expansion: RFM95W on SPI1 adapter (GPIO 5 shared with Button3 — do
// not use Button3 as GPIO input when radio is present). SPI1 also has
// ESP32-C6 CS GPIO 46; keep CS arbitration if WiFi is ever revived.
// UART GPS is not available (GPIO 0/1 are boot / USB Host).
// Store: https://www.adafruit.com/product/6200
// See docs/hardware/BOARD_COMPARISON.md.

#ifndef ROCKETCHIP_BOARD_FRUIT_JAM_H
#define ROCKETCHIP_BOARD_FRUIT_JAM_H

#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "pico/time.h"

namespace board {

// --- I2C (STEMMA QT / Qwiic) ---
inline constexpr uint8_t kI2cSdaPin       = 20;
inline constexpr uint8_t kI2cSclPin        = 21;
#define BOARD_I2C_INSTANCE i2c0

// --- SPI (radio — shared with ESP32-C6 WiFi, different CS) ---
// Live writer: AO_Radio (kRadioCsPin). ESP CS is GPIO 46 on the SKU
// but not a RocketChip object — no mutex. Hold ESP CS high if that
// coprocessor is powered. Button3 shares kRadioIrqPin.
inline constexpr uint8_t kSpiMisoPin       = 28;
inline constexpr uint8_t kSpiSckPin        = 30;
inline constexpr uint8_t kSpiMosiPin       = 31;
inline constexpr uint8_t kEsp32CsPin       = 46;
#define BOARD_SPI_INSTANCE spi1

// --- Radio (expansion adapter; not onboard LoRa) ---
inline constexpr uint8_t kRadioCsPin       = 10;
inline constexpr uint8_t kRadioRstPin      = 6;
inline constexpr uint8_t kRadioIrqPin      = 5;   // Shared with Button3
inline constexpr bool    kRadioTrustDio0   = false;  // DIO0 not trusted on this pack

// Fruit Jam JP3. FSK plan §7.1 and REV2 D5.
// DIO1 (DCLK) is A1. DIO2 (DATA) is A2. DIO5 stays open.
inline constexpr bool    kRadioDioJumpered = true;
inline constexpr uint8_t kRadioDio1Pin     = 41;
inline constexpr uint8_t kRadioDio2Pin     = 42;

// --- NeoPixel (WS2812) ---
// GPIO 32 requires PIO gpiobase=16 on RP2350B (pins 16-47 range)
inline constexpr uint     kNeoPixelPin     = 32;
inline constexpr uint8_t  kNeoPixelCount   = 5;
inline constexpr uint8_t  kNeoPixelGpioBase = 16;  // Required for GPIO 32+

// --- Onboard LED ---
// Active-low: HIGH = off, LOW = on.
inline constexpr uint8_t kLedPin           = 29;
inline constexpr bool    kLedActiveHigh    = false;

inline void board_led_set(bool on) {
    gpio_put(kLedPin, kLedActiveHigh ? on : !on);
}

// --- Shared peripheral RESET ---
// GPIO 22 is the shared active-low RESET line for both the ESP32-C6
// WiFi coprocessor and the TLV320DAC3100 audio DAC. Must be HIGH before
// any I2C scan or the DAC (0x18) and any onboard I2C devices sharing
// this reset will NACK. See BOARD_COMPARISON.md:117,150.
inline constexpr uint8_t kPeripheralResetPin = 22;

inline void board_release_peripheral_reset() {
    // RP2350 resets GPIO 46 (ESP_CS) with pull-down enabled (PDE=1),
    // asserting !OE on Fruit Jam's 74AHC1G125 MISO tri-state buffer so a
    // powered ESP32-C6 contends with RFM95W on SPI1 MISO (GPIO 28). Drive
    // ESP_CS HIGH before releasing shared DAC/ESP32-C6 RESET (R-78).
    gpio_init(kEsp32CsPin);
    gpio_put(kEsp32CsPin, 1);
    gpio_set_dir(kEsp32CsPin, GPIO_OUT);

    // Release shared DAC/ESP32-C6 RESET (active-low). Must be HIGH
    // before any I2C scan.
    gpio_init(kPeripheralResetPin);
    gpio_set_dir(kPeripheralResetPin, GPIO_OUT);
    gpio_put(kPeripheralResetPin, 1);   // release reset → DAC 0x18 appears
    sleep_ms(50);  // minimal stabilization before I2C devices see bus
}

// --- Pyro / PIO backup (same bench GPIO as Feather until a FJ harness exists) ---
inline constexpr uint8_t kPyroDroguePin    = 12;
inline constexpr uint8_t kPyroMainPin      = 13;

// --- PSRAM ---
// GPIO 47 — RP2350B standard PSRAM CS (from Adafruit schematic).
// RP2350B standard PSRAM CS. psram_init(47) must detect 8MB.
inline constexpr uint8_t kPsramCsPin       = 47;

// --- UART GPS (not available; GPIO 0/1 are boot / USB Host) ---
inline constexpr bool    kUartGpsAvailable = false;
inline constexpr uint8_t kUartGpsTxPin     = 0;   // Unused — guard prevents init
inline constexpr uint8_t kUartGpsRxPin     = 0;   // Unused — guard prevents init

// Peripheral presence — shared code branches on these, not board identity.
inline constexpr bool    kPsramAvailable       = true;   // 8 MB
inline constexpr bool    kDvmAvailable         = true;   // HSTX DVI output
inline constexpr bool    kSdCardAvailable      = true;   // SPI0 SD slot
inline constexpr bool    kI2cStemmaAvailable   = true;   // STEMMA QT on I2C0
inline constexpr bool    kPyroAvailable        = false;  // no pyro harness on this GCS board
inline constexpr bool    kRadioAvailable       = true;   // RFM95W on SPI1 adapter
inline constexpr bool    kRgbLedAvailable      = false;  // status LED is WS2812 (5 pixels)
inline constexpr uint8_t kLedRedPin            = 0;      // unused when kRgbLedAvailable is false
inline constexpr uint8_t kLedGreenPin          = 0;
inline constexpr uint8_t kLedBluePin           = 0;
inline constexpr bool    kLedRgbActiveLow      = false;

// Same ICM-20948 Z-up breakout convention as Feather (WN-124).
inline constexpr bool    kImuZUpNed            = true;
// IMU full scale (Council 2026-11-21, plan 3.4): a boost must not clip.
// ICM-20948 accepts 2/4/8/16 g and 250/500/1000/2000 dps (DS-000189).
inline constexpr uint16_t kImuAccelRangeG   = 16U;    // +/- g
inline constexpr uint16_t kImuGyroRangeDps  = 2000U;  // +/- deg/s
// IMU I2C transfer budget (Council 2026-11-21, plan 3.4): a hung IMU or
// AK09916 transfer pays this, not the 50 ms GPS-sized default
// (kI2cMasterDefaultTimeoutUs). icm20948.cpp static_asserts the margin.
inline constexpr uint32_t kImuI2cTimeoutUs  = 2000U;
inline constexpr uint8_t kMcuTempAdcInput      = 8;  // RP2350B die sensor

// --- Board identity ---
inline constexpr const char* kBoardName = "Adafruit Fruit Jam";

} // namespace board

#endif // ROCKETCHIP_BOARD_FRUIT_JAM_H
