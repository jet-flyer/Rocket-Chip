// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Tiny 2350 logger policy: every rate, threshold and timeout in one place.
// App policy only; pins and flash regions stay in board.h / flash_layout.h.

#ifndef TINY2350_LOGGER_CONFIG_H
#define TINY2350_LOGGER_CONFIG_H

#include <stdint.h>

#include "drivers/icm20948.h"
#include "drivers/icm20948_regs.h"
#include "drivers/baro_dps310.h"
#include "logging/sensor_page_log.h"

namespace logger_cfg {

// --- IMU (Council review): ±16 g / ±2000 dps, DLPFCFG 3, divider 4 ---
// DS-000189 Table 16: gyro DLPFCFG 3 = 51.2 Hz 3 dB (73.3 Hz NBW).
// DS-000189 Table 18: accel DLPFCFG 3 = 50.4 Hz 3 dB (68.8 Hz NBW).
// ODR = 1125 / (1 + 4) = 225 Hz for both (Tables 16/18).
inline constexpr icm20948_config_t kImuConfig = {
    ICM20948_ACCEL_FS_16G,
    ICM20948_GYRO_FS_2000DPS,
    true, 3U,
    true, 3U,
    4U,
    4U,
};
inline constexpr uint32_t kImuPeriodUs = icm20948_regs::sample_period_us(kImuConfig.gyro_smplrt_div);
inline constexpr uint32_t kImuOdrMilliHz = icm20948_regs::odr_mhz(kImuConfig.gyro_smplrt_div);
static_assert(kImuConfig.gyro_smplrt_div == kImuConfig.accel_smplrt_div,
              "One data-ready stream: gyro and accel must share the ODR");
// DS-000189 Table 2/3 sensitivities at the chosen FS (±16 g, ±2000 dps).
inline constexpr uint32_t kAccelLsbPerG = 2048U;

// INT pin is not wired on the Tiny (board pack), so INT_STATUS_1 is polled
// at 1 kHz: >= 2x the 225 Hz ODR (4.4 polls per sample).
inline constexpr uint32_t kImuPollUs = 1000U;
static_assert(2U * kImuPollUs <= kImuPeriodUs, "Data-ready poll must be >= 2x ODR");
// Gap = a data-ready interval over 1.5 periods (6.7 ms). Typical detection
// jitter is one poll (1 ms) + a page program (W25Q-class tPP typ 0.4 ms) +
// bus time, under the 0.5-period (2.2 ms) margin; one missed sample shows
// as ~2 periods. A worst-case tPP (3 ms) can count a false gap.
inline constexpr uint32_t kGapThresholdUs = kImuPeriodUs + kImuPeriodUs / 2U;

// No data-ready for 20 periods (89 ms, far past any page-program stall)
// means the IMU stopped updating while still ACKing: handled as a fault.
inline constexpr uint32_t kImuStaleUs = 20U * kImuPeriodUs;

// --- Baro: the driver's DPS310 pressure measurement rate ---
inline constexpr uint16_t kBaroRateHz = kBaroDps310PresMeasRate;
inline constexpr uint32_t kBaroPeriodUs = 1000000U / kBaroRateHz;

// --- Flight trigger (Council review): |a| > 3 g for > 100 ms ---
// |a| includes gravity, so 3 g is ~2 g net, near the flight director's
// 20 m/s^2 launch guard (mission_profile_data.h); 100 ms is twice its 50 ms
// sustain, so a knock, drop or hand shake (impulses of a few ms) cannot
// start a log while a real boost (sustained thrust) still trips it early.
inline constexpr uint32_t kTriggerAccelG = 3U;
inline constexpr uint32_t kTriggerHoldUs = 100U * 1000U;
inline constexpr uint32_t kTriggerThresholdCounts = kTriggerAccelG * kAccelLsbPerG;
// Ten missed samples restart the hold rather than bridging a dropout.
inline constexpr uint32_t kTriggerMaxGapUs = 10U * kImuPeriodUs;

// --- Pre-trigger history (Council review): ~1.5 s of IMU + baro ---
inline constexpr uint32_t kPreTriggerMs = 1500U;
inline constexpr uint32_t kStatusPeriodMs = 1000U;
inline constexpr uint32_t kRecordsPerSecond =
    (kImuOdrMilliHz + 999U) / 1000U + kBaroRateHz + 1000U / kStatusPeriodMs;
inline constexpr uint32_t kPreTriggerRecords = (kRecordsPerSecond * kPreTriggerMs + 999U) / 1000U;
// Ring = history + one more second of write backlog at the trigger flush.
inline constexpr uint32_t kRingSlots = kPreTriggerRecords + kRecordsPerSecond;
inline constexpr uint32_t kRingSlotBytes = rc::spl::kMaxRecordBytes;

// --- Watchdog ---
// Longest legitimate block: DPS310 init (40 ms reset + 50 x 10 ms coef
// polls = 540 ms, baro_dps310.cpp) and one 4 KB sector erase (W25Q-class
// tSE max 400 ms). The loop feeds between those steps, so 1 s has margin.
inline constexpr uint32_t kWatchdogMs = 1000U;

// --- I2C fault recovery ---
// A failing sensor is re-initialised at most this often, so a dead or
// unplugged part costs one bounded stall per period, not one per poll.
inline constexpr uint32_t kSensorRetryMs = 500U;
// Unarmed boot (e.g. IMU unplugged) retries arming this often.
inline constexpr uint32_t kArmRetryMs = 2000U;

} // namespace logger_cfg

#endif // TINY2350_LOGGER_CONFIG_H
